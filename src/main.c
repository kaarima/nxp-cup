#include "app.h"
#include "app_config.h"
#include "platform.h"

int main(void)
{
  Platform_Init();
  App_Init();

  uint32_t tPrev = Platform_GetTickMs();

  while (1)
  {
    uint32_t now = Platform_GetTickMs();
    if ((now - tPrev) >= CONTROL_PERIOD_MS)
    {
      /* Catch-up in case of missed ticks */
      uint32_t steps = (now - tPrev) / CONTROL_PERIOD_MS;
      if (steps == 0u) steps = 1u;
      tPrev += steps * CONTROL_PERIOD_MS;

      App_Tick();
    }
  }
}

