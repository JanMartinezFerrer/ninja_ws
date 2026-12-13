// esp master (atoms3r on the pc usb): usb <-> esp-now, frames forwarded untouched.
// the screen, once per second: IMU and ENCODERS in Hz (red when nothing arrives) and link debug:
//   pc>rb   frames/s sent to the robot, and how many the radio did not ack
//   T rx    bytes/s the teensy uart got (from its STATUS) and dropped frames. red: the pc sends but
//           nothing reaches the teensy (uart cable)
//   last ctrl, EN = motors enabled, WD = watchdog stopped them
#include <Arduino.h>
#include <M5Unified.h>
#include "espnow_link.h"
#include "link_config.h"
#include "protocol.h"

static uint32_t last_draw_ms = 0;
static uint32_t last_imu = 0, last_enc = 0, last_tx = 0, last_rx_bytes = 0, last_uptime = 0;
static uint32_t status_seen_ms = 0;   // when a new STATUS last arrived

// one line: label in green (arriving) or red (nothing), rate below
static void draw_rate(int y, const char *label, uint32_t hz) {
  M5.Display.setTextSize(2);
  M5.Display.setTextColor(hz ? TFT_GREEN : TFT_RED, TFT_BLACK);
  M5.Display.setCursor(4, y);
  M5.Display.printf("%-8s", label);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(4, y + 18);
  M5.Display.printf("%3lu Hz ", (unsigned long)hz);
}

static void draw() {
  uint32_t imu = link_rx_count(MSG_IMU), enc = link_rx_count(MSG_ENC), tx = link_send_count();
  uint32_t dt = millis() - last_draw_ms;
  uint32_t imu_hz = (imu - last_imu) * 1000 / dt, enc_hz = (enc - last_enc) * 1000 / dt;
  uint32_t tx_hz = (tx - last_tx) * 1000 / dt;
  last_imu = imu;
  last_enc = enc;
  last_tx = tx;
  draw_rate(16, "IMU", imu_hz);
  draw_rate(54, "ENCODERS", enc_hz);

  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(4, 94);
  M5.Display.printf("pc>rb %3lu/s fail %lu    ", (unsigned long)tx_hz, (unsigned long)link_send_fails());

  StatusMsg st;
  bool fresh = link_last_status(st) && st.uptime_ms != last_uptime;   // STATUS comes at 1 Hz
  if (!fresh) {
    if (millis() - status_seen_ms < 2500) return;   // between two STATUS: keep the last lines
    M5.Display.setCursor(4, 104);
    M5.Display.setTextColor(TFT_RED, TFT_BLACK);
    M5.Display.print("T no STATUS             ");
    M5.Display.setCursor(4, 114);
    M5.Display.print("                        ");
    return;
  }
  status_seen_ms = millis();
  if (st.uptime_ms < last_uptime) last_rx_bytes = last_uptime = 0;   // the teensy rebooted
  uint32_t rx_bps = (st.rx_bytes - last_rx_bytes) * 1000 / max(st.uptime_ms - last_uptime, (uint32_t)1);
  last_rx_bytes = st.rx_bytes;
  last_uptime = st.uptime_ms;
  M5.Display.setCursor(4, 104);
  M5.Display.setTextColor(tx_hz && !rx_bps ? TFT_RED : TFT_WHITE, TFT_BLACK);
  M5.Display.printf("T rx %4lu B/s bad %u    ", (unsigned long)rx_bps, st.rx_bad);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(4, 114);
  M5.Display.printf("ctrl %u %s %s fw%u     ", st.last_ctrl, st.state & 1 ? "EN" : "--",
                    st.state & 2 ? "WD" : "--", st.fw_version);
}

void setup() {
  auto cfg = M5.config();
  cfg.serial_baudrate = 0;     // Serial is the binary link with the pc: M5Unified must not touch it
  cfg.internal_imu = false;
  cfg.internal_mic = false;
  cfg.internal_spk = false;
  M5.begin(cfg);
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextWrap(false);   // the trailing spaces that erase old text must not wrap
  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(4, 4);
  M5.Display.print("NINJA link");

  Serial.begin(115200);   // usb cdc, the baud rate is ignored
  Serial.setTxTimeoutMs(0);   // port open but nobody reading: drop, do not stall the loop (and the screen)
  link_begin(MAC_ROBOT, ESPNOW_CHANNEL);
  last_draw_ms = millis();
}

void loop() {
  link_from_stream(Serial);   // pc -> robot
  link_to_stream(Serial);     // robot -> pc
  if (millis() - last_draw_ms >= 1000) {   // ~5 ms of spi: once per second
    draw();
    last_draw_ms = millis();
  }
  delay(1);
}
