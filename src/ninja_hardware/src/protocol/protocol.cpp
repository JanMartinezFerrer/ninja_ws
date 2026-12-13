#include "protocol.h"
#include <string.h>

// crc-16/ccitt-false: "123456789" -> 0x29B1
uint16_t crc16(const uint8_t *data, uint8_t len) {
  uint16_t crc = 0xFFFF;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i] << 8;
    for (uint8_t b = 0; b < 8; b++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}

uint8_t encode_frame(uint8_t type, uint8_t seq, const void *payload, uint8_t len, uint8_t *out) {
  uint8_t frame[64];
  if (len > sizeof(frame) - 4) return 0;
  frame[0] = type;
  frame[1] = seq;
  memcpy(frame + 2, payload, len);
  uint16_t crc = crc16(frame, len + 2);
  frame[len + 2] = crc & 0xFF;
  frame[len + 3] = crc >> 8;
  len += 4;

  // cobs: each 0x00 becomes the distance to the next zero
  uint8_t code_pos = 0, n = 1;
  for (uint8_t i = 0; i < len; i++) {
    if (frame[i] == 0) {
      out[code_pos] = n - code_pos;
      code_pos = n++;
    } else {
      out[n++] = frame[i];
    }
  }
  out[code_pos] = n - code_pos;
  out[n++] = 0x00;
  return n;
}

bool decode_frame(const uint8_t *buf, uint8_t buf_len, uint8_t &type, uint8_t &seq,
                  uint8_t *payload, uint8_t &len) {
  // undo cobs
  uint8_t frame[64];
  uint8_t n = 0, i = 0;
  if (buf_len > sizeof(frame)) return false;
  while (i < buf_len) {
    uint8_t code = buf[i++];
    if (i + code - 1 > buf_len) return false;
    for (uint8_t k = 1; k < code; k++) frame[n++] = buf[i++];
    if (code < 0xFF && i < buf_len) frame[n++] = 0;
  }

  if (n < 4 || crc16(frame, n - 2) != (frame[n - 2] | frame[n - 1] << 8)) return false;
  type = frame[0];
  seq = frame[1];
  len = n - 4;
  memcpy(payload, frame + 2, len);
  return true;
}

#ifdef TEENSYDUINO
#include <Arduino.h>
#include "config.h"

volatile uint16_t rx_bad = 0;
volatile uint32_t rx_bytes = 0;

static uint8_t tx_seq = 0;
static uint8_t rx_buf[64];
static uint8_t rx_len = 0;

void send_msg(uint8_t type, const void *payload, uint8_t len) {
  uint8_t out[70];
  uint8_t n = encode_frame(type, tx_seq++, payload, len, out);
  BASE_PORT.write(out, n);
}

bool read_msg(uint8_t &type, uint8_t *payload, uint8_t &len) {
#ifdef LPUART_STAT_OR
  // overrun (more than the 4 byte fifo arrived with interrupts off, e.g. noise at power up): the imxrt
  // uart stores nothing more until the flag is cleared, and the teensy core never clears it -> deaf forever.
  // BASE_PORT is Serial1 = LPUART6
  if (LPUART6_STAT & LPUART_STAT_OR) {
    LPUART6_STAT |= LPUART_STAT_OR;   // write 1 to clear
    rx_bad = rx_bad + 1;
  }
#endif
  while (BASE_PORT.available()) {
    uint8_t b = BASE_PORT.read();
    rx_bytes = rx_bytes + 1;
    if (b != 0) {
      if (rx_len < sizeof(rx_buf)) rx_buf[rx_len++] = b;
      continue;
    }
    if (rx_len == 0) continue;   // lone 0x00

    uint8_t seq;
    bool ok = decode_frame(rx_buf, rx_len, type, seq, payload, len);
    rx_len = 0;
    if (!ok) {
      rx_bad = rx_bad + 1;
      continue;
    }
    return true;
  }
  return false;
}
#endif
