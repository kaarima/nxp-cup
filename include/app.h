#ifndef APP_H
#define APP_H

#include <stdint.h>

void App_Init(void);

/* Called from main loop at CONTROL_PERIOD_MS cadence. */
void App_Tick(void);

#endif /* APP_H */

