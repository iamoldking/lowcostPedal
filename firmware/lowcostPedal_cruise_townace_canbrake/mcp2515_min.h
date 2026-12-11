// mcp2515_min.h - small MCP2515 driver for lowcostPedal_v01
// - 8 MHz crystal, 500 kbps, standard 11-bit IDs only
// - polling (the /INT pin is not connected on this board)
// - no millis()/delay() inside, so it still works after board_init_pwm_tick()
//
// NOTE: same file in lowcostPedal_fw/ and lowcostPedal_bringup/.
#pragma once
#include <Arduino.h>

struct CanFrame {
  uint16_t id;
  uint8_t  dlc;
  uint8_t  data[8];
};

class Mcp2515Min {
 public:
  enum Mode : uint8_t {
    MODE_NORMAL      = 0x00,
    MODE_LOOPBACK    = 0x40,   // self test, nothing goes to the bus
    MODE_LISTEN_ONLY = 0x60,   // receive only, never ACK / never send
    MODE_CONFIG      = 0x80,
  };
  static const uint16_t ACCEPT_ALL = 0xFFFF;

  explicit Mcp2515Min(uint8_t cs_pin) : cs_(cs_pin) {}

  // Reset chip, set 500 kbps, set filter, enter mode.
  // accept_id = one 11-bit ID to receive, or ACCEPT_ALL.
  // Returns false if the chip does not answer (SPI / crystal problem).
  bool begin(uint16_t accept_id, Mode mode);
  // Same, but receive only the IDs in rxf[0..5] (exact 11-bit match): rxf[0], rxf[1] = RXF0, RXF1 for
  // RX buffer 0 (rolls over to buffer 1 when full), rxf[2..5] = RXF2..RXF5 for RX buffer 1.
  // Repeat an ID to fill unused slots. / 硬體濾波：只收這 6 格裡的 ID
  // Own name, not a begin() overload: begin(0, mode) must stay unambiguous (review 3f).
  bool beginFilters(const uint16_t rxf[6], Mode mode);
  bool setMode(Mode mode);
  bool send(const CanFrame &f);       // false = TX buffer busy (or bus problem)
  bool read(CanFrame &f);             // false = nothing received; extended and remote frames are skipped

  uint8_t readReg(uint8_t addr);
  void    writeReg(uint8_t addr, uint8_t val);
  void    bitModify(uint8_t addr, uint8_t mask, uint8_t val);

  uint8_t eflg() { return readReg(0x2D); }   // error flags
  uint8_t tec()  { return readReg(0x1C); }   // TX error counter
  uint8_t rec()  { return readReg(0x1D); }   // RX error counter

  // bit timing actually written (for checks)
  static const uint8_t CNF1_VAL = 0x40;  // SJW 2Tq, BRP 0 -> Tq 250 ns
  static const uint8_t CNF2_VAL = 0x91;  // BTLMODE, PS1 3Tq, PRSEG 2Tq
  static const uint8_t CNF3_VAL = 0x01;  // PS2 2Tq  => 8Tq = 2 us = 500 kbps, sample 75 %

 private:
  uint8_t cs_;
  void select();
  void deselect();
  uint8_t readStatus();
  void writeFilter(uint8_t sidh_addr, uint16_t id);
};
