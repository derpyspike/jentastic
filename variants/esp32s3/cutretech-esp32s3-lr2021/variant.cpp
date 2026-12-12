#include "variant.h"
#include <Arduino.h>

#ifdef CUTRETECH_NO_I2C
// -noi2c env: D6/D7 (GPIO43/44) are not used. The ROM leaves GPIO43 routed to
// UART0 TX, driven high; make both plain inputs without pulls so a fault on
// those pads draws no current. No LOG_* here: this runs before consoleInit().
void earlyInitVariant()
{
    pinMode(43, INPUT);
    pinMode(44, INPUT);
}
#endif
