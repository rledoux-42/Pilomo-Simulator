// SoftwareSerial simule : c'est la liaison du module Bluetooth HC-05 (canal 1 du simulateur).
#pragma once
#include "Arduino.h"
class SoftwareSerial : public SimSerialPort {
public:
  SoftwareSerial(int /*rx*/, int /*tx*/) : SimSerialPort(1) {}
};
