// Afficheur LCD I2C simule (affiche dans la fenetre du simulateur).
#pragma once
#include "Arduino.h"
class LiquidCrystal_I2C : public Print {
  int cols_, rows_;
public:
  using Print::write;
  LiquidCrystal_I2C(int /*addr*/, int cols, int rows) : cols_(cols), rows_(rows) {}
  void init() { sim_lcd_cmd(0, cols_, rows_); sim_lcd_cmd(1, 0, 0); }
  void begin() { init(); }
  void begin(int, int) { init(); }
  void clear() { sim_lcd_cmd(1, 0, 0); }
  void home() { sim_lcd_cmd(2, 0, 0); }
  void setCursor(int col, int row) { sim_lcd_cmd(2, col, row); }
  void backlight() { sim_lcd_cmd(3, 1, 0); }
  void noBacklight() { sim_lcd_cmd(3, 0, 0); }
  void display() {}
  void noDisplay() {}
  void cursor() {}
  void noCursor() {}
  void blink() {}
  void noBlink() {}
  size_t write(const char *buf, size_t len) override {
    for (size_t i = 0; i < len; i++) sim_lcd_cmd(4, (unsigned char)buf[i], 0);
    return len;
  }
};
