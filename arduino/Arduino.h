// Faux Arduino.h pour le simulateur Pilomo.
// Il remplace la vraie bibliotheque Arduino quand ton programme tourne sur le PC.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include "binary.h"   // B00000001, B11111000... (genere par le simulateur)

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define LED_BUILTIN 13
#define A0 14
#define A1 15
#define A2 16
#define A3 17
#define A4 18
#define A5 19
#define A6 20
#define A7 21
#define DEC 10
#define HEX 16
#define OCT 8
#define BIN 2
#ifndef PI
#define PI 3.1415926535897932384626433832795
#endif
#define F(x) (x)

typedef bool boolean;
typedef uint8_t byte;
typedef unsigned int word;

// Table des fonctions du simulateur (remplie au chargement du programme)
extern "C" {
struct SimApi {
  void (*pin_mode)(int pin, int mode);
  void (*digital_write)(int pin, int val);
  int (*digital_read)(int pin);
  int (*analog_read)(int pin);
  void (*analog_write)(int pin, int val);
  unsigned long long (*millis)(void);
  unsigned long long (*micros)(void);
  void (*delay_us)(double us);
  void (*serial_write)(int chan, const char *buf, int len);
  int (*serial_available)(int chan);
  int (*serial_read)(int chan);
  void (*lcd_cmd)(int cmd, int a, int b);
  void (*servo_write)(int pin, int angle);
  void (*serial_begin)(int chan, long baud);
};
}
extern const SimApi *pilomo_api;
#if defined(_WIN32)
#define PILOMO_EXPORT extern "C" __declspec(dllexport)
#else
#define PILOMO_EXPORT extern "C" __attribute__((visibility("default")))
#endif
// Avant le demarrage du programme (constructeurs des variables globales), ces appels ne font rien.
inline void sim_pin_mode(int pin, int mode) { if (pilomo_api) pilomo_api->pin_mode(pin, mode); }
inline void sim_digital_write(int pin, int val) { if (pilomo_api) pilomo_api->digital_write(pin, val); }
inline int sim_digital_read(int pin) { return pilomo_api ? pilomo_api->digital_read(pin) : 0; }
inline int sim_analog_read(int pin) { return pilomo_api ? pilomo_api->analog_read(pin) : 0; }
inline void sim_analog_write(int pin, int val) { if (pilomo_api) pilomo_api->analog_write(pin, val); }
inline unsigned long sim_millis(void) { return pilomo_api ? (unsigned long)pilomo_api->millis() : 0; }
inline unsigned long sim_micros(void) { return pilomo_api ? (unsigned long)pilomo_api->micros() : 0; }
inline void sim_delay_us(double us) { if (pilomo_api) pilomo_api->delay_us(us); }
inline void sim_serial_write(int chan, const char *buf, int len) { if (pilomo_api) pilomo_api->serial_write(chan, buf, len); }
inline void sim_serial_begin(int chan, long baud) { if (pilomo_api) pilomo_api->serial_begin(chan, baud); }
inline int sim_serial_available(int chan) { return pilomo_api ? pilomo_api->serial_available(chan) : 0; }
inline int sim_serial_read(int chan) { return pilomo_api ? pilomo_api->serial_read(chan) : 0; }
inline void sim_lcd_cmd(int cmd, int a, int b) { if (pilomo_api) pilomo_api->lcd_cmd(cmd, a, b); }
inline void sim_servo_write(int pin, int angle) { if (pilomo_api) pilomo_api->servo_write(pin, angle); }

// Registres des timers (seuls les bits de prediviseur sont simules)
extern volatile uint8_t TCCR0A, TCCR0B, TCCR1A, TCCR1B, TCCR2A, TCCR2B;

inline void pinMode(int pin, int mode) { sim_pin_mode(pin, mode); }
inline void digitalWrite(int pin, int val) { sim_digital_write(pin, val); }
inline int digitalRead(int pin) { return sim_digital_read(pin); }
inline int analogRead(int pin) { return sim_analog_read(pin); }
inline void analogWrite(int pin, int val) { sim_analog_write(pin, val); }
inline unsigned long millis() { return sim_millis(); }
inline unsigned long micros() { return sim_micros(); }
inline void delay(unsigned long ms) { sim_delay_us((double)ms * 1000.0); }
inline void delayMicroseconds(unsigned int us) { sim_delay_us((double)us); }

inline long map(long x, long in_min, long in_max, long out_min, long out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}
inline void randomSeed(unsigned long s) { srand((unsigned)s); }
inline long random(long howbig) { return howbig <= 0 ? 0 : rand() % howbig; }
inline long random(long lo, long hi) { return hi <= lo ? lo : lo + rand() % (hi - lo); }

#ifndef min
#define min(a, b) ((a) < (b) ? (a) : (b))
#endif
#ifndef max
#define max(a, b) ((a) > (b) ? (a) : (b))
#endif
#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))
#define sq(x) ((x) * (x))
#define bitRead(value, bit) (((value) >> (bit)) & 0x01)
#define bitSet(value, bit) ((value) |= (1UL << (bit)))
#define bitClear(value, bit) ((value) &= ~(1UL << (bit)))
#define bit(b) (1UL << (b))

// ---- Print : base commune de Serial, SoftwareSerial et de l'afficheur LCD ----
class Print {
public:
  virtual ~Print() {}
  virtual size_t write(const char *buf, size_t len) = 0;
  size_t write(uint8_t c) { char ch = (char)c; return write(&ch, 1); }
  size_t print(const char *s) { return write(s, strlen(s)); }
  size_t print(char c) { return write(&c, 1); }
  size_t print(unsigned char v, int base = DEC) { return printNum((unsigned long)v, base); }
  size_t print(int v, int base = DEC) { return print((long)v, base); }
  size_t print(unsigned int v, int base = DEC) { return printNum((unsigned long)v, base); }
  size_t print(long v, int base = DEC) {
    if (base == DEC && v < 0) { size_t n = print('-'); return n + printNum((unsigned long)(-v), DEC); }
    return printNum((unsigned long)v, base);
  }
  size_t print(unsigned long v, int base = DEC) { return printNum(v, base); }
  size_t print(double v, int digits = 2) {
    char b[48]; snprintf(b, sizeof b, "%.*f", digits, v); return print(b);
  }
  size_t println() { return write("\r\n", 2); }
  template <typename T> size_t println(T v) { size_t n = print(v); return n + println(); }
  template <typename T> size_t println(T v, int fmt) { size_t n = print(v, fmt); return n + println(); }

private:
  size_t printNum(unsigned long v, int base) {
    char b[8 * sizeof(long) + 1]; char *p = &b[sizeof(b) - 1]; *p = 0;
    if (base < 2) base = 10;
    do { unsigned long d = v % base; v /= base; *--p = (char)(d < 10 ? '0' + d : 'A' + d - 10); } while (v);
    return print(p);
  }
};

class SimSerialPort : public Print {
  int chan;
public:
  using Print::write;
  explicit SimSerialPort(int c) : chan(c) {}
  void begin(long baud) { sim_serial_begin(chan, baud); }
  void end() {}
  void flush() {}
  void listen() {}
  operator bool() { return true; }
  size_t write(const char *buf, size_t len) override { sim_serial_write(chan, buf, (int)len); return len; }
  int available() { return sim_serial_available(chan); }
  int read() { return sim_serial_read(chan); }
};
extern SimSerialPort Serial;

void setup();
void loop();
