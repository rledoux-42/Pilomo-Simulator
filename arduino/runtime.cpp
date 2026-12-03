#include "Arduino.h"
#include "Wire.h"
// Valeurs par defaut d'une Arduino Nano : Timer0 prediviseur 64, Timer1 64, Timer2 64.
volatile uint8_t TCCR0A = 0x03, TCCR0B = 0x03, TCCR1A = 0x01, TCCR1B = 0x03, TCCR2A = 0x01, TCCR2B = 0x04;
SimSerialPort Serial(0);
SimWire Wire;
const SimApi *pilomo_api = 0;
PILOMO_EXPORT void pilomo_init(const SimApi *api) { pilomo_api = api; }
PILOMO_EXPORT int pilomo_reg(int n) {
  switch (n) { case 0: return TCCR0B; case 1: return TCCR1B; case 2: return TCCR2B; }
  return 0;
}
