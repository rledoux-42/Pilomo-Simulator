// Servomoteur simule (l'angle est affiche dans la fenetre du simulateur).
#pragma once
#include "Arduino.h"
class Servo {
  int pin = -1; int angle = 90;
public:
  int attach(int p) { pin = p; sim_servo_write(pin, angle); return 1; }
  int attach(int p, int, int) { return attach(p); }
  void detach() { pin = -1; }
  bool attached() { return pin >= 0; }
  void write(int a) { angle = constrain(a, 0, 180); if (pin >= 0) sim_servo_write(pin, angle); }
  void writeMicroseconds(int us) { write((int)map(us, 544, 2400, 0, 180)); }
  int read() { return angle; }
};
