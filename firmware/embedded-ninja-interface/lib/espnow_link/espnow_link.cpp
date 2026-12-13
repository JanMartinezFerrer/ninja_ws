#include "espnow_link.h"
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>

// frames are < 32 B. anything longer without a 0x00 is garbage and is dropped
static constexpr uint8_t MAX_FRAME = 64;

struct Packet {
  uint8_t len;
  uint8_t data[MAX_FRAME];
};

static uint8_t peer[6];
static QueueHandle_t rx_queue;            // the recv callback runs in the wifi task: hand over to loop()
static volatile uint32_t send_fails = 0;
static uint32_t send_count = 0;            // only touched in loop()
static uint32_t rx_count[256];            // per frame type, only touched in loop()
static StatusMsg last_status;             // only touched in loop()
static bool have_status = false;

static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (memcmp(info->src_addr, peer, 6) != 0 || len <= 0 || len > MAX_FRAME) return;   // only our peer
  Packet p;
  p.len = len;
  memcpy(p.data, data, len);
  xQueueSend(rx_queue, &p, 0);            // queue full: drop, the protocol survives lost frames
}

static void on_sent(const esp_now_send_info_t *, esp_now_send_status_t status) {
  if (status != ESP_NOW_SEND_SUCCESS) send_fails = send_fails + 1;
}

void link_begin(const uint8_t peer_mac[6], uint8_t channel) {
  memcpy(peer, peer_mac, 6);
  rx_queue = xQueueCreate(32, sizeof(Packet));

  WiFi.mode(WIFI_STA);                    // esp-now needs the radio, not an access point
  WiFi.disconnect();
  esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
  esp_now_init();
  esp_now_register_recv_cb(on_recv);
  esp_now_register_send_cb(on_sent);

  esp_now_peer_info_t info = {};
  memcpy(info.peer_addr, peer, 6);
  info.channel = channel;
  info.ifidx = WIFI_IF_STA;
  info.encrypt = false;
  esp_now_add_peer(&info);
}

void link_send(const uint8_t *frame, uint8_t len) {
  esp_now_send(peer, frame, len);
  send_count++;
}

static uint8_t buf[MAX_FRAME];
static uint8_t buf_len = 0;

void link_from_stream(Stream &in) {
  while (in.available()) {
    uint8_t b = in.read();
    if (buf_len < MAX_FRAME) buf[buf_len] = b;
    if (buf_len <= MAX_FRAME) buf_len++;   // saturates at MAX_FRAME + 1 = overflowed, never wraps
    if (b != 0) continue;
    if (buf_len > 1 && buf_len <= MAX_FRAME) link_send(buf, buf_len);   // lone 0x00 or overflow: drop
    buf_len = 0;
  }
}

void link_to_stream(Stream &out) {
  Packet p;
  while (xQueueReceive(rx_queue, &p, 0) == pdTRUE) {
    out.write(p.data, p.len);
    if (p.len < 2) continue;
    uint8_t type = p.data[1];             // type is never 0, so it is the first byte after the cobs code
    rx_count[type]++;
    if (type == MSG_STATUS) {
      uint8_t t, seq, len, payload[MAX_FRAME];
      if (decode_frame(p.data, p.len - 1, t, seq, payload, len) && len == sizeof(StatusMsg)) {
        memcpy(&last_status, payload, sizeof(last_status));
        have_status = true;
      }
    }
  }
}

bool link_last_status(StatusMsg &m) {
  m = last_status;
  return have_status;
}

uint32_t link_rx_count(uint8_t type) {
  return rx_count[type];
}

uint32_t link_send_count() { return send_count; }
uint32_t link_send_fails() {
  return send_fails;
}
