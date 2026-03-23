#include "pixy2_uart.h"

#include "app_config.h"
#include "platform.h"
#include "common_math.h"

#include <string.h>

#define PIXXY2_RX_BUFFER_SIZE  256u

typedef enum
{
  PIXY2_TX_NONE = 0,
  PIXY2_TX_CCC_BLOCKS,
  PIXY2_TX_LINE_VECTOR,
  PIXY2_TX_VERSION,
  PIXY2_TX_RESOLUTION
} pixy2_tx_kind_t;

/* UART packet RX state machine */
typedef enum
{
  RX_SYNC_0 = 0,
  RX_SYNC_1,
  RX_TYPE,
  RX_LEN,
  RX_CSUM_LO,
  RX_CSUM_HI,
  RX_PAYLOAD
} pixy2_rx_state_t;

static pixy2_state_t g_pixy;
static bool g_newCccFlag;
static bool g_newLineFlag;

static pixy2_tx_kind_t g_txKind;
static uint8_t g_expectedRespType;
static uint32_t g_txStartMs;
static uint32_t g_txTimeoutMs;

static pixy2_rx_state_t g_rxState;
static uint16_t g_rxPayloadLen;
static uint16_t g_rxPayloadIndex;
static uint16_t g_rxChecksumSerial;
static uint8_t g_rxPacketType;
static uint8_t g_rxPayload[PIXXY2_RX_BUFFER_SIZE];

static void pixy2_rx_reset(void)
{
  g_rxState = RX_SYNC_0;
  g_rxPayloadLen = 0u;
  g_rxPayloadIndex = 0u;
  g_rxChecksumSerial = 0u;
  g_rxPacketType = 0u;
}

static uint16_t pixy2_checksum_payload(const uint8_t *payload, uint16_t len)
{
  uint32_t sum = 0u;
  for (uint16_t i = 0u; i < len; i++)
  {
    sum += (uint32_t)payload[i];
  }
  return (uint16_t)sum;
}

static void pixy2_sendRequest(uint8_t reqType, const uint8_t *payload, uint8_t payloadLen)
{
  uint8_t hdr[4];
  hdr[0] = PIXY2_SYNC_REQ_LO;
  hdr[1] = PIXY2_SYNC_REQ_HI;
  hdr[2] = reqType;
  hdr[3] = payloadLen;
  Platform_UartPixy_Send(hdr, sizeof(hdr));
  if (payloadLen > 0u && payload != NULL)
  {
    Platform_UartPixy_Send(payload, payloadLen);
  }
}

static void pixy2_handleCompletedPacket(void)
{
  /* Only act on the response type we’re waiting for. */
  if (g_txKind == PIXY2_TX_NONE)
  {
    return;
  }

  /* Timeout-safe: if RX got a packet but the response type doesn’t match, ignore it. */
  if (g_rxPacketType != g_expectedRespType)
  {
    if (g_rxPacketType == PIXY2_TYPE_RESPONSE_ERROR && g_rxPayloadLen >= 1u)
    {
      int8_t err = (int8_t)g_rxPayload[0];
      (void)err;
    }
    g_txKind = PIXY2_TX_NONE;
    return;
  }

  if (g_txKind == PIXY2_TX_CCC_BLOCKS)
  {
    /* CCC blocks are 14 bytes each (Pixy2CCC.h Block struct). */
    const uint16_t blockSize = 14u;
    uint16_t n = g_rxPayloadLen / blockSize;
    if (n > 4u) n = 4u;

    g_pixy.ccc_numBlocks = 0u;
    for (uint16_t i = 0u; i < n; i++)
    {
      const uint8_t *b = &g_rxPayload[i * blockSize];

      pixy2_ccc_block_t blk;
      blk.m_signature = (uint16_t)(b[0] | (uint16_t)(b[1] << 8));
      blk.m_x         = (uint16_t)(b[2] | (uint16_t)(b[3] << 8));
      blk.m_y         = (uint16_t)(b[4] | (uint16_t)(b[5] << 8));
      blk.m_width     = (uint16_t)(b[6] | (uint16_t)(b[7] << 8));
      blk.m_height    = (uint16_t)(b[8] | (uint16_t)(b[9] << 8));
      blk.m_angle     = (int16_t)(b[10] | (uint16_t)(b[11] << 8));
      blk.m_index     = b[12];
      blk.m_age       = b[13];

      g_pixy.ccc_blocks[i] = blk;
    }
    g_pixy.ccc_numBlocks = n;
    g_pixy.ccc_frameStampMs = Platform_GetTickMs();
    g_newCccFlag = true;
  }
  else if (g_txKind == PIXY2_TX_LINE_VECTOR)
  {
    /* Line response is a sequence of feature sections:
     *  ftype (1), fsize (1), fdata (fsize bytes)
     * We request features=LINE_VECTOR so we expect ftype=1.
     */
    g_pixy.line_hasVector = 0u;

    uint16_t offset = 0u;
    while ((offset + 2u) <= g_rxPayloadLen)
    {
      uint8_t ftype = g_rxPayload[offset];
      uint8_t fsize = g_rxPayload[offset + 1u];
      offset += 2u;

      if ((offset + fsize) > g_rxPayloadLen) break;

      if (ftype == LINE_VECTOR && fsize >= 6u)
      {
        const uint8_t *v = &g_rxPayload[offset];
        g_pixy.line_vector.m_x0 = v[0];
        g_pixy.line_vector.m_y0 = v[1];
        g_pixy.line_vector.m_x1 = v[2];
        g_pixy.line_vector.m_y1 = v[3];
        g_pixy.line_vector.m_index = v[4];
        g_pixy.line_vector.m_flags = v[5];
        g_pixy.line_hasVector = 1u;
        break;
      }

      offset += fsize;
    }

    g_pixy.line_frameStampMs = Platform_GetTickMs();
    g_newLineFlag = true;
  }
  else if (g_txKind == PIXY2_TX_RESOLUTION)
  {
    /* frameWidth (u16) + frameHeight (u16) */
    if (g_rxPayloadLen >= 4u)
    {
      g_pixy.resolution.frameWidth = (uint16_t)(g_rxPayload[0] | (g_rxPayload[1] << 8));
      g_pixy.resolution.frameHeight = (uint16_t)(g_rxPayload[2] | (g_rxPayload[3] << 8));
    }
  }
  else
  {
    /* VERSION: ignored for this project */
  }

  g_txKind = PIXY2_TX_NONE;
}

void Pixy2_Init(void)
{
  memset(&g_pixy, 0, sizeof(g_pixy));
  g_newCccFlag = false;
  g_newLineFlag = false;

  g_txKind = PIXY2_TX_NONE;
  g_expectedRespType = 0u;
  g_txTimeoutMs = 5000u;

  pixy2_rx_reset();

  /* Attempt to sync with Pixy2. If it fails, we still run with defaults. */
  {
    uint32_t t0 = Platform_GetTickMs();

    /* Request version (ping) */
    uint8_t dummy[1] = {0u};
    (void)dummy;
    uint8_t noPayloadLen = 0u;
    pixy2_sendRequest(PIXY2_TYPE_REQUEST_VERSION, NULL, noPayloadLen);

    g_txKind = PIXY2_TX_VERSION;
    g_expectedRespType = PIXY2_TYPE_RESPONSE_VERSION;
    g_txStartMs = t0;

    while ((Platform_GetTickMs() - t0) < g_txTimeoutMs)
    {
      Pixy2_TryPollUart();
      if (g_txKind == PIXY2_TX_NONE) break;
    }

    /* Request resolution */
    t0 = Platform_GetTickMs();
    uint8_t resPayload[1] = {0u};
    pixy2_sendRequest(PIXY2_TYPE_REQUEST_RESOLUTION, resPayload, 1u);

    g_txKind = PIXY2_TX_RESOLUTION;
    g_expectedRespType = PIXY2_TYPE_RESPONSE_RESOLUTION;
    g_txStartMs = t0;

    while ((Platform_GetTickMs() - t0) < g_txTimeoutMs)
    {
      Pixy2_TryPollUart();
      if (g_txKind == PIXY2_TX_NONE) break;
    }
  }

  /* Fallback defaults for CCC if resolution wasn’t received. */
  if (g_pixy.resolution.frameWidth == 0u) g_pixy.resolution.frameWidth = 316u;
  if (g_pixy.resolution.frameHeight == 0u) g_pixy.resolution.frameHeight = 208u;
}

void Pixy2_TryPollUart(void)
{
  uint8_t b = 0u;
  while (Platform_UartPixy_TryReadByte(&b))
  {
    if (g_rxState == RX_SYNC_0)
    {
      if (b == PIXY2_SYNC_RESP_LO)
      {
        g_rxState = RX_SYNC_1;
      }
      continue;
    }

    if (g_rxState == RX_SYNC_1)
    {
      if (b == PIXY2_SYNC_RESP_HI)
      {
        g_rxState = RX_TYPE;
      }
      else
      {
        g_rxState = RX_SYNC_0;
      }
      continue;
    }

    if (g_rxState == RX_TYPE)
    {
      g_rxPacketType = b;
      g_rxState = RX_LEN;
      continue;
    }

    if (g_rxState == RX_LEN)
    {
      g_rxPayloadLen = (uint16_t)b;
      if (g_rxPayloadLen > PIXXY2_RX_BUFFER_SIZE)
      {
        pixy2_rx_reset();
        continue;
      }
      g_rxPayloadIndex = 0u;
      g_rxState = RX_CSUM_LO;
      continue;
    }

    if (g_rxState == RX_CSUM_LO)
    {
      g_rxChecksumSerial = b;
      g_rxState = RX_CSUM_HI;
      continue;
    }

    if (g_rxState == RX_CSUM_HI)
    {
      g_rxChecksumSerial |= (uint16_t)((uint16_t)b << 8);
      if (g_rxPayloadLen == 0u)
      {
        if (g_rxChecksumSerial == 0u)
        {
          g_rxPayloadIndex = 0u;
          pixy2_handleCompletedPacket();
        }
        pixy2_rx_reset();
      }
      else
      {
        g_rxState = RX_PAYLOAD;
      }
      continue;
    }

    if (g_rxState == RX_PAYLOAD)
    {
      g_rxPayload[g_rxPayloadIndex++] = b;
      if (g_rxPayloadIndex >= g_rxPayloadLen)
      {
        uint16_t csCalc = pixy2_checksum_payload(g_rxPayload, g_rxPayloadLen);
        if (csCalc == g_rxChecksumSerial)
        {
          pixy2_handleCompletedPacket();
        }
        pixy2_rx_reset();
      }
      continue;
    }
  }

  /* Transaction timeout handling */
  if (g_txKind != PIXY2_TX_NONE)
  {
    uint32_t now = Platform_GetTickMs();
    if ((now - g_txStartMs) > g_txTimeoutMs)
    {
      g_txKind = PIXY2_TX_NONE;
    }
  }
}

void Pixy2_RequestCccBlocks(uint8_t sigmap, uint8_t maxBlocks)
{
  if (g_txKind != PIXY2_TX_NONE) return;

  uint8_t payload[2];
  payload[0] = sigmap;
  payload[1] = maxBlocks;

  pixy2_sendRequest(CCC_REQUEST_BLOCKS, payload, 2u);

  g_txKind = PIXY2_TX_CCC_BLOCKS;
  g_expectedRespType = CCC_RESPONSE_BLOCKS;
  g_txStartMs = Platform_GetTickMs();
  g_txTimeoutMs = PIXY2_UART_RX_TIMEOUT_MS;
}

void Pixy2_RequestLineVector(void)
{
  if (g_txKind != PIXY2_TX_NONE) return;

  uint8_t payload[2];
  payload[0] = LINE_GET_MAIN_FEATURES;
  payload[1] = LINE_VECTOR;

  pixy2_sendRequest(LINE_REQUEST_GET_FEATURES, payload, 2u);

  g_txKind = PIXY2_TX_LINE_VECTOR;
  g_expectedRespType = LINE_RESPONSE_GET_FEATURES;
  g_txStartMs = Platform_GetTickMs();
  g_txTimeoutMs = PIXY2_UART_RX_TIMEOUT_MS;
}

bool Pixy2_TakeNewCcc(pixy2_state_t *out)
{
  if (!g_newCccFlag) return false;
  if (out != NULL) *out = g_pixy;
  g_newCccFlag = false;
  return true;
}

bool Pixy2_TakeNewLineVector(pixy2_state_t *out)
{
  if (!g_newLineFlag) return false;
  if (out != NULL) *out = g_pixy;
  g_newLineFlag = false;
  return true;
}

pixy2_state_t *Pixy2_GetState(void)
{
  return &g_pixy;
}

