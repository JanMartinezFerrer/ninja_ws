#pragma once
#include <stdint.h>

// protocol v3: type + seq + payload + crc-16, cobs encoded, 0x00 terminated
// path: pc <-usb-> esp master <-esp-now-> esp robot <-uart-> teensy. the esps forward whole frames
// untouched, only the robot esp creates its own IMU frames (with its own seq)
// wheels: F, RL, RR

#define MSG_ENC     0x01   // teensy -> pc, 100 Hz
#define MSG_STATUS  0x02   // teensy -> pc
#define MSG_IMU     0x03   // robot esp -> pc, 100 Hz
#define MSG_CMD_VEL 0x10   // pc -> teensy
#define MSG_CTRL    0x11   // pc -> teensy

#define CTRL_ENABLE  1
#define CTRL_DISABLE 2
#define CTRL_STATUS  3
#define CTRL_RESET_ENCODERS 4

struct EncMsg {
  uint32_t ts_us;       // teensy micros()
  int32_t  cnt[3];      // microsteps sent, positive = positive wheel turn
};

// also link debug: shown on the master screen
struct __attribute__((packed)) StatusMsg {
  uint8_t  fw_version;
  uint8_t  state;       // bit0 enabled, bit1 watchdog
  uint8_t  last_ctrl;
  uint16_t rx_bad;      // frames dropped (cobs, crc, length) + uart overruns
  uint32_t rx_bytes;    // bytes the teensy uart got since boot: not growing while the pc sends = uart cable
  uint32_t uptime_ms;
};

struct CmdVelMsg {
  int32_t vel[3];       // wheel mrad/s
};

struct __attribute__((packed)) CtrlMsg {
  uint8_t  cmd;
  uint32_t arg;
};

// raw imu on the robot esp (no orientation filter: the ekf fuses it), imu axes, SI units
struct __attribute__((packed)) ImuMsg {
  uint32_t ts_us;       // robot esp micros()
  float    gyro[3];     // rad/s, bias removed
  float    acc[3];      // m/s², offset removed, includes gravity
};

static_assert(sizeof(EncMsg) == 16 && sizeof(StatusMsg) == 13 && sizeof(CmdVelMsg) == 12 &&
              sizeof(CtrlMsg) == 5 && sizeof(ImuMsg) == 28, "frame sizes");

// arduino-free part: also usable by the ros 2 hardware_interface and the esps
uint16_t crc16(const uint8_t *data, uint8_t len);
// ready-to-send frame (cobs + 0x00). out needs len + 6 bytes. returns bytes written
uint8_t encode_frame(uint8_t type, uint8_t seq, const void *payload, uint8_t len, uint8_t *out);
// buf: received bytes without the 0x00. false if cobs, length or crc fail
bool decode_frame(const uint8_t *buf, uint8_t buf_len, uint8_t &type, uint8_t &seq,
                  uint8_t *payload, uint8_t &len);

// teensy part (BASE_PORT and freertos)
#ifdef TEENSYDUINO
// written only by the task that calls read_msg, read by anyone (32 bit reads are atomic)
extern volatile uint16_t rx_bad;
extern volatile uint32_t rx_bytes;

void send_msg(uint8_t type, const void *payload, uint8_t len);
// reads whatever is in BASE_PORT; true when a valid frame is in type/payload
bool read_msg(uint8_t &type, uint8_t *payload, uint8_t &len);
#endif
