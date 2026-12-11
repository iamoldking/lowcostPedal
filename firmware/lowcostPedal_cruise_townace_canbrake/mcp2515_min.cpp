// mcp2515_min.cpp - see mcp2515_min.h
#include "mcp2515_min.h"
#include <SPI.h>

// SPI instructions
#define INS_RESET       0xC0
#define INS_READ        0x03
#define INS_WRITE       0x02
#define INS_BITMOD      0x05
#define INS_READ_STATUS 0xA0
#define INS_LOAD_TX0    0x40
#define INS_RTS_TX0     0x81
#define INS_READ_RX0    0x90
#define INS_READ_RX1    0x94

// registers
#define REG_CANSTAT  0x0E
#define REG_CANCTRL  0x0F
#define REG_CNF3     0x28
#define REG_CNF2     0x29
#define REG_CNF1     0x2A
#define REG_CANINTE  0x2B
#define REG_CANINTF  0x2C
#define REG_RXB0CTRL 0x60
#define REG_RXB1CTRL 0x70
#define REG_RXM0SIDH 0x20
#define REG_RXM1SIDH 0x24

static const SPISettings kSpi(8000000, MSBFIRST, SPI_MODE0);  // MCP2515 max 10 MHz

void Mcp2515Min::select() {
  SPI.beginTransaction(kSpi);
  digitalWrite(cs_, LOW);
}

void Mcp2515Min::deselect() {
  digitalWrite(cs_, HIGH);
  SPI.endTransaction();
}

uint8_t Mcp2515Min::readReg(uint8_t addr) {
  select();
  SPI.transfer(INS_READ);
  SPI.transfer(addr);
  uint8_t v = SPI.transfer(0);
  deselect();
  return v;
}

void Mcp2515Min::writeReg(uint8_t addr, uint8_t val) {
  select();
  SPI.transfer(INS_WRITE);
  SPI.transfer(addr);
  SPI.transfer(val);
  deselect();
}

void Mcp2515Min::bitModify(uint8_t addr, uint8_t mask, uint8_t val) {
  select();
  SPI.transfer(INS_BITMOD);
  SPI.transfer(addr);
  SPI.transfer(mask);
  SPI.transfer(val);
  deselect();
}

uint8_t Mcp2515Min::readStatus() {
  select();
  SPI.transfer(INS_READ_STATUS);
  uint8_t v = SPI.transfer(0);
  deselect();
  return v;
}

void Mcp2515Min::writeFilter(uint8_t sidh_addr, uint16_t id) {
  select();
  SPI.transfer(INS_WRITE);
  SPI.transfer(sidh_addr);
  SPI.transfer((uint8_t)(id >> 3));          // SIDH
  SPI.transfer((uint8_t)((id & 0x07) << 5)); // SIDL, EXIDE = 0 (standard)
  SPI.transfer(0);                           // EID8
  SPI.transfer(0);                           // EID0
  deselect();
}

bool Mcp2515Min::setMode(Mode mode) {
  writeReg(REG_CANCTRL, mode);               // CLKOUT off, one-shot off
  for (uint16_t i = 0; i < 1000; i++) {      // bounded wait, no millis()
    if ((readReg(REG_CANSTAT) & 0xE0) == mode) return true;
    delayMicroseconds(20);
  }
  return false;
}

bool Mcp2515Min::begin(uint16_t accept_id, Mode mode) {
  if (accept_id == ACCEPT_ALL) return beginFilters(nullptr, mode);
  const uint16_t id = accept_id & 0x7FF;
  const uint16_t rxf[6] = {id, id, id, id, id, id};
  return beginFilters(rxf, mode);
}

// rxf == nullptr: receive every ID / 不濾波
bool Mcp2515Min::beginFilters(const uint16_t rxf[6], Mode mode) {
  pinMode(cs_, OUTPUT);
  digitalWrite(cs_, HIGH);
  SPI.begin();

  select();
  SPI.transfer(INS_RESET);
  deselect();
  delayMicroseconds(200);                    // oscillator start-up

  // after reset the chip must be in config mode
  bool in_config = false;
  for (uint16_t i = 0; i < 500; i++) {
    if ((readReg(REG_CANSTAT) & 0xE0) == MODE_CONFIG) { in_config = true; break; }
    delayMicroseconds(20);
  }
  if (!in_config) return false;

  writeReg(REG_CNF1, CNF1_VAL);
  writeReg(REG_CNF2, CNF2_VAL);
  writeReg(REG_CNF3, CNF3_VAL);
  if (readReg(REG_CNF1) != CNF1_VAL || readReg(REG_CNF2) != CNF2_VAL ||
      readReg(REG_CNF3) != CNF3_VAL) {
    return false;                            // SPI wiring problem
  }

  writeReg(REG_CANINTE, 0x00);               // polling
  writeReg(REG_CANINTF, 0x00);

  if (!rxf) {
    writeReg(REG_RXB0CTRL, 0x64);            // RXM=11 receive any, BUKT rollover
    writeReg(REG_RXB1CTRL, 0x60);
  } else {
    writeFilter(REG_RXM0SIDH, 0x7FF);        // masks: all 11 bits must match
    writeFilter(REG_RXM1SIDH, 0x7FF);
    static const uint8_t kFilters[6] = {0x00, 0x04, 0x08, 0x10, 0x14, 0x18};   // RXF0..RXF5 SIDH
    for (uint8_t i = 0; i < 6; i++) writeFilter(kFilters[i], rxf[i] & 0x7FF);
    writeReg(REG_RXB0CTRL, 0x04);            // use filters, BUKT rollover
    writeReg(REG_RXB1CTRL, 0x00);
  }
  return setMode(mode);
}

bool Mcp2515Min::send(const CanFrame &f) {
  if (readStatus() & 0x04) return false;     // TXB0CTRL.TXREQ still set
  uint8_t dlc = f.dlc > 8 ? 8 : f.dlc;
  select();
  SPI.transfer(INS_LOAD_TX0);
  SPI.transfer((uint8_t)(f.id >> 3));
  SPI.transfer((uint8_t)((f.id & 0x07) << 5));
  SPI.transfer(0);
  SPI.transfer(0);
  SPI.transfer(dlc);
  for (uint8_t i = 0; i < dlc; i++) SPI.transfer(f.data[i]);
  deselect();
  select();
  SPI.transfer(INS_RTS_TX0);
  deselect();
  return true;
}

// Only standard DATA frames are returned. An extended frame or a standard remote frame (SIDL.SRR,
// review 3f: no payload, must not refresh the speed / gear / handbrake time stamps) is read out
// of its buffer and skipped, and the other buffer is tried, so a skipped frame does not end the
// caller's read loop early. / 只回傳標準資料框；延伸框、遠端要求框讀出後略過
bool Mcp2515Min::read(CanFrame &f) {
  for (uint8_t tries = 0; tries < 2; tries++) {
    uint8_t st = readStatus();
    uint8_t ins;
    if (st & 0x01)      ins = INS_READ_RX0;
    else if (st & 0x02) ins = INS_READ_RX1;
    else return false;

    select();
    SPI.transfer(ins);                         // CS high at the end clears RXnIF
    uint8_t sidh = SPI.transfer(0);
    uint8_t sidl = SPI.transfer(0);
    SPI.transfer(0);                           // EID8
    SPI.transfer(0);                           // EID0
    uint8_t dlc = SPI.transfer(0) & 0x0F;
    if (dlc > 8) dlc = 8;
    for (uint8_t i = 0; i < 8; i++) f.data[i] = SPI.transfer(0);
    deselect();

    if (sidl & 0x08) continue;                 // extended frame (IDE): skip
    if (sidl & 0x10) continue;                 // standard remote frame (SRR): skip
    f.id  = ((uint16_t)sidh << 3) | (sidl >> 5);
    f.dlc = dlc;
    return true;
  }
  return false;
}
