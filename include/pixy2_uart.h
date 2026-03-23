#ifndef PIXXY2_UART_H
#define PIXXY2_UART_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* Pixy2 v2 serial protocol request/response IDs (subset) */
#define PIXY2_SYNC_REQ_LO               0xAEu
#define PIXY2_SYNC_REQ_HI               0xC1u
#define PIXY2_SYNC_RESP_LO              0xAFu
#define PIXY2_SYNC_RESP_HI              0xC1u

#define PIXY2_TYPE_REQUEST_VERSION     0x0Eu
#define PIXY2_TYPE_RESPONSE_VERSION    0x0Fu
#define PIXY2_TYPE_REQUEST_RESOLUTION  0x0Cu
#define PIXY2_TYPE_RESPONSE_RESOLUTION 0x0Du

#define PIXY2_TYPE_RESPONSE_ERROR      0x03u
#define PIXY2_TYPE_RESPONSE_RESULT     0x01u

/* Line tracking */
#define LINE_REQUEST_GET_FEATURES      0x30u
#define LINE_RESPONSE_GET_FEATURES     0x31u
#define LINE_GET_MAIN_FEATURES        0x00u
#define LINE_VECTOR                    0x01u

/* CCC (color connected components) */
#define CCC_REQUEST_BLOCKS            0x20u
#define CCC_RESPONSE_BLOCKS           0x21u

typedef struct
{
  uint16_t m_signature;
  uint16_t m_x;
  uint16_t m_y;
  uint16_t m_width;
  uint16_t m_height;
  int16_t  m_angle;
  uint8_t  m_index;
  uint8_t  m_age;
} pixy2_ccc_block_t;

typedef struct
{
  uint8_t m_x0;
  uint8_t m_y0;
  uint8_t m_x1;
  uint8_t m_y1;
  uint8_t m_index;
  uint8_t m_flags;
} pixy2_line_vector_t;

typedef struct
{
  uint16_t frameWidth;
  uint16_t frameHeight;
} pixy2_resolution_t;

typedef struct
{
  /* CCC state */
  pixy2_ccc_block_t ccc_blocks[4];
  uint8_t            ccc_numBlocks;
  uint32_t           ccc_frameStampMs;

  /* Line state */
  pixy2_line_vector_t line_vector;
  uint8_t              line_hasVector;
  uint32_t             line_frameStampMs;

  /* Resolution reported by Pixy2 */
  pixy2_resolution_t resolution;
} pixy2_state_t;

void Pixy2_Init(void);

/* Must be called frequently (every CONTROL_PERIOD_MS tick). */
void Pixy2_TryPollUart(void);

/* Non-blocking start of a single request transaction. */
void Pixy2_RequestCccBlocks(uint8_t sigmap, uint8_t maxBlocks);
void Pixy2_RequestLineVector(void);

/* Query completion flags (latch on success; cleared after read). */
bool Pixy2_TakeNewCcc(pixy2_state_t *out);
bool Pixy2_TakeNewLineVector(pixy2_state_t *out);

pixy2_state_t *Pixy2_GetState(void);

#endif /* PIXXY2_UART_H */

