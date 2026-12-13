#include "ninja_hardware/ninja_hardware.hpp"
#include "pluginlib/class_list_macros.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <thread>

#include <cerrno>
#include <sys/ioctl.h>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace ninja_hardware
{

using CallbackReturn = hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace
{
constexpr double RAD_PER_COUNT = 2.0 * M_PI / 1600.0;  // 1600 cuentas por vuelta de rueda
constexpr double WHEEL_VMAX = 35.0;                     // rad/s, la teensy satura aquí
constexpr uint8_t ST_ENABLED = 1;                       // bit 0 de StatusMsg::state
constexpr size_t MAX_FRAME = 64;                        // mas de 64 bytes sin 0x00 = basura
constexpr double CTRL_TIMEOUT_S = 2.0;
constexpr auto SILENCE_CHECK = std::chrono::seconds(1);   // sense bytes: mirar si el usb segueix viu
constexpr auto REOPEN_PERIOD = std::chrono::milliseconds(500);
constexpr auto ENABLE_RETRY = std::chrono::seconds(1);
}  // namespace

// imu en repos: gyro 0, acc nomes la gravetat. ros2_control inicialitza les interfaces a NaN i, si no
// arriba cap IMU, el broadcaster publicaria NaN i l'ekf es queda en NaN per sempre
void NinjaHardware::imu_at_rest()
{
  set_state(imu_ + "/angular_velocity.x", 0.0);
  set_state(imu_ + "/angular_velocity.y", 0.0);
  set_state(imu_ + "/angular_velocity.z", 0.0);
  set_state(imu_ + "/linear_acceleration.x", 0.0);
  set_state(imu_ + "/linear_acceleration.y", 0.0);
  set_state(imu_ + "/linear_acceleration.z", 9.81);
}

NinjaHardware::~NinjaHardware()
{
  stop_reader();
}

hardware_interface::CallbackReturn NinjaHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) !=
      hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  auto param = [this](const std::string & name, const std::string & def) {
    auto it = info_.hardware_parameters.find(name);
    return it != info_.hardware_parameters.end() ? it->second : def;
  };
  //nomes començar definim parametres del hw del urdf
  serial_port_ = param("serial_port", "/dev/esp_master");
  // llegim dels parametres versió de firmware i timeout del encoder, etc
  fw_version_ = std::stoi(param("fw_version", "1"));
  enc_timeout_ms_ = std::stoi(param("enc_timeout_ms", "100"));
  max_wheel_accel_ = std::stod(param("max_wheel_accel", "10.0"));

  if (info_.joints.size() != 3) {
    RCLCPP_ERROR(get_logger(), "NinjaHardware requires exactly 3 joints (F, RL, RR).");
    return hardware_interface::CallbackReturn::ERROR;
  }
  for (const auto & j : info_.joints) joints_.push_back(j.name);

  if (info_.sensors.size() != 1) {
    RCLCPP_ERROR(get_logger(), "NinjaHardware requires exactly 1 sensor (the imu).");
    return hardware_interface::CallbackReturn::ERROR;
  }
  imu_ = info_.sensors[0].name;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn NinjaHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 1. obrir el port (usb cdc: el baudrate s'ignora)
  if (!open_port()) {
    RCLCPP_ERROR(get_logger(), "Cannot open %s.", serial_port_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  // 2. fil lector
  running_ = true;
  reader_ = std::thread(&NinjaHardware::reader_loop, this);

  // 3. demanar STATUS i comprovar la versio de firmware
  StatusMsg st{};
  if (!ctrl_and_wait(CTRL_STATUS, [&](const StatusMsg & s) { st = s; return true; })) {
    RCLCPP_ERROR(get_logger(), "No STATUS from the teensy in 2 s.");
    stop_reader();
    close_port();
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (st.fw_version != fw_version_) {
    RCLCPP_ERROR(get_logger(), "Teensy fw_version %u, expected %d.", st.fw_version, fw_version_);
    stop_reader();
    close_port();
    return hardware_interface::CallbackReturn::ERROR;
  }
  RCLCPP_INFO(get_logger(), "Teensy fw %u, rx_bad %u, uptime %u ms.",
    st.fw_version, st.rx_bad, st.uptime_ms);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn NinjaHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 4. el primer ENC es l'origen de posicio (no es reinicien els comptadors)
  have_prev_ = false;
  link_down_ = false;
  last_enable_ = Clock::now();
  for (int i = 0; i < 3; i++) {
    pos_[i] = vel_[i] = cmd_out_[i] = 0.0;
    set_state(joints_[i] + "/position", 0.0);
    set_state(joints_[i] + "/velocity", 0.0);
    set_command(joints_[i] + "/velocity", 0.0);
  }
  // la imu no te orientacio: fixa (0, 0, 0, 1), el broadcaster la marca invalida (covariancia -1)
  set_state(imu_ + "/orientation.x", 0.0);
  set_state(imu_ + "/orientation.y", 0.0);
  set_state(imu_ + "/orientation.z", 0.0);
  set_state(imu_ + "/orientation.w", 1.0);
  imu_at_rest();

  // 5. habilitar motors i esperar la confirmacio
  if (!ctrl_and_wait(CTRL_ENABLE, [](const StatusMsg & s) {
      return s.last_ctrl == CTRL_ENABLE && (s.state & ST_ENABLED);
    }))
  {
    RCLCPP_ERROR(get_logger(), "Motors not enabled (no STATUS with last_ctrl=1 and bit 0).");
    return hardware_interface::CallbackReturn::ERROR;
  }
  RCLCPP_INFO(get_logger(), "Motors enabled.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn NinjaHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  CmdVelMsg zero{};
  CtrlMsg disable{CTRL_DISABLE, 0};
  send(MSG_CMD_VEL, &zero, sizeof(zero));
  send(MSG_CTRL, &disable, sizeof(disable));
  RCLCPP_INFO(get_logger(), "Motors disabled.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

// read() o write() han tornat ERROR: parar els motors i alliberar el port per poder tornar a configurar
hardware_interface::CallbackReturn NinjaHardware::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  CmdVelMsg zero{};
  CtrlMsg disable{CTRL_DISABLE, 0};
  send(MSG_CMD_VEL, &zero, sizeof(zero));
  send(MSG_CTRL, &disable, sizeof(disable));
  stop_reader();
  close_port();
  {
    std::lock_guard<std::mutex> lk(rx_mtx_);
    enc_ever_ = imu_ever_ = false;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn NinjaHardware::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  stop_reader();
  close_port();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type NinjaHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // copiar l'ultim que ha guardat el fil
  EncMsg enc;
  ImuMsg imu;
  Clock::time_point enc_t, imu_t;
  bool enc_ever, imu_ever;
  {
    std::lock_guard<std::mutex> lk(rx_mtx_);
    enc = enc_;
    imu = imu_msg_;
    enc_t = enc_time_;
    imu_t = imu_time_;
    enc_ever = enc_ever_;
    imu_ever = imu_ever_;
  }
  const auto now = Clock::now();

  // enllaç caigut: enc_timeout_ms sense cap ENC. No tornem ERROR (ros2_control pararia els
  // controladors per sempre): la teensy ja ha parat les rodes pel watchdog, aqui posem velocitats
  // a 0, la posicio es queda i esperem. El fil lector reobre el port si el usb s'ha desconnectat
  if (!enc_ever || now - enc_t > std::chrono::milliseconds(enc_timeout_ms_)) {
    if (!link_down_) {
      RCLCPP_WARN(get_logger(), "No ENC for more than %d ms: link down, waiting to reconnect.",
        enc_timeout_ms_);
      link_down_ = true;
    }
    for (int i = 0; i < 3; i++) {
      vel_[i] = 0.0;
      set_state(joints_[i] + "/velocity", 0.0);
    }
    // sense dades noves la imu en repos (si no, l'ekf integraria l'ultima acceleracio)
    imu_at_rest();
    return return_type::OK;
  }
  if (link_down_) {
    RCLCPP_INFO(get_logger(), "Link back.");
    link_down_ = false;
    have_prev_ = false;   // nou origen: si la teensy s'ha reiniciat els comptadors tornen a 0
  }

  // posicio i velocitat amb els temps de la teensy, mai el rellotge del pc
  if (!have_prev_) {
    prev_enc_ = enc;
    have_prev_ = true;
  } else if (static_cast<uint32_t>(enc.ts_us - prev_enc_.ts_us) > 1000000u) {
    // el temps de la teensy ha saltat (enrere o mes d'1 s): s'ha reiniciat i els comptadors son
    // a 0. Nou origen, la posicio acumulada es queda
    RCLCPP_WARN(get_logger(), "Teensy clock jumped (reset?): new encoder origin.");
    prev_enc_ = enc;
  } else if (enc.ts_us != prev_enc_.ts_us) {
    const double dt = static_cast<uint32_t>(enc.ts_us - prev_enc_.ts_us) * 1e-6;
    for (int i = 0; i < 3; i++) {
      // resta en uint32 i cast a int32: correcta encara que el comptador doni la volta
      const int32_t dcnt = static_cast<int32_t>(
        static_cast<uint32_t>(enc.cnt[i]) - static_cast<uint32_t>(prev_enc_.cnt[i]));
      pos_[i] += dcnt * RAD_PER_COUNT;
      vel_[i] = dcnt * RAD_PER_COUNT / dt;
    }
    prev_enc_ = enc;
  }
  for (int i = 0; i < 3; i++) {
    set_state(joints_[i] + "/position", pos_[i]);
    set_state(joints_[i] + "/velocity", vel_[i]);
  }

  // imu: la base funciona sense, nomes avisar
  if (!imu_ever || now - imu_t > std::chrono::milliseconds(100)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No IMU for more than 100 ms.");
    imu_at_rest();
  } else {
    set_state(imu_ + "/angular_velocity.x", static_cast<double>(imu.gyro[0]));
    set_state(imu_ + "/angular_velocity.y", static_cast<double>(imu.gyro[1]));
    set_state(imu_ + "/angular_velocity.z", static_cast<double>(imu.gyro[2]));
    set_state(imu_ + "/linear_acceleration.x", static_cast<double>(imu.acc[0]));
    set_state(imu_ + "/linear_acceleration.y", static_cast<double>(imu.acc[1]));
    set_state(imu_ + "/linear_acceleration.z", static_cast<double>(imu.acc[2]));
  }
  return return_type::OK;
}

hardware_interface::return_type NinjaHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  // la teensy aplica la consigna tal qual: limitem l'acceleracio aqui o els motors perden passos.
  // les 3 rodes s'escalen amb el mateix factor: si no, la proporcio entre rodes canvia durant la
  // rampa i el robot gira (amb vy la F va al doble que RL i RR)
  // enllaç caigut: consigna 0 i la rampa tornara a comencar des de 0 quan torni
  if (link_down_) {
    CmdVelMsg zero{};
    for (int i = 0; i < 3; i++) cmd_out_[i] = 0.0;
    send(MSG_CMD_VEL, &zero, sizeof(zero));
    return return_type::OK;
  }

  // la teensy arrenca amb els motors deshabilitats: si s'ha reiniciat, tornar-los a habilitar
  bool enabled;
  {
    std::lock_guard<std::mutex> lk(rx_mtx_);
    enabled = status_.state & ST_ENABLED;
  }
  const auto now = Clock::now();
  if (!enabled && now - last_enable_ > ENABLE_RETRY) {
    RCLCPP_WARN(get_logger(), "Motors disabled on the teensy (reset?): enabling again.");
    CtrlMsg enable{CTRL_ENABLE, 0};
    send(MSG_CTRL, &enable, sizeof(enable));
    last_enable_ = now;
  }

  const double max_dv = max_wheel_accel_ * period.seconds();
  double target[3];
  double scale = 1.0;
  for (int i = 0; i < 3; i++) {
    double w = get_command(joints_[i] + "/velocity");
    if (!std::isfinite(w)) w = 0.0;   // NaN s'envia com 0
    target[i] = std::clamp(w, -WHEEL_VMAX, WHEEL_VMAX);
    const double dv = std::fabs(target[i] - cmd_out_[i]);
    if (dv > max_dv) scale = std::min(scale, max_dv / dv);
  }
  CmdVelMsg msg{};
  for (int i = 0; i < 3; i++) {
    cmd_out_[i] += (target[i] - cmd_out_[i]) * scale;
    msg.vel[i] = static_cast<int32_t>(std::lround(cmd_out_[i] * 1000.0));   // mrad/s
  }
  if (!send(MSG_CMD_VEL, &msg, sizeof(msg))) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Write failed: port not available.");
  }
  return return_type::OK;
}

bool NinjaHardware::send(uint8_t type, const void * payload, uint8_t len)
{
  uint8_t out[MAX_FRAME + 6];
  std::lock_guard<std::mutex> lk(tx_mtx_);
  if (!port_.IsOpen()) return false;
  const uint8_t n = encode_frame(type, tx_seq_++, payload, len, out);
  try {
    port_.Write(LibSerial::DataBuffer(out, out + n));
  } catch (const std::exception &) {
    return false;
  }
  return true;
}

// tx_mtx_ protegeix el port: write() pot enviar mentre el fil lector el reobre
bool NinjaHardware::open_port()
{
  std::lock_guard<std::mutex> lk(tx_mtx_);
  try {
    if (port_.IsOpen()) port_.Close();
    port_.Open(serial_port_);
    port_.SetBaudRate(LibSerial::BaudRate::BAUD_460800);
    port_.SetCharacterSize(LibSerial::CharacterSize::CHAR_SIZE_8);
    port_.SetParity(LibSerial::Parity::PARITY_NONE);
    port_.SetStopBits(LibSerial::StopBits::STOP_BITS_1);
    port_.SetFlowControl(LibSerial::FlowControl::FLOW_CONTROL_NONE);
    port_.FlushIOBuffers();
    port_.WriteByte(static_cast<unsigned char>(0));   // 0x00 sol per resincronitzar
  } catch (const std::exception &) {
    try {
      if (port_.IsOpen()) port_.Close();
    } catch (const std::exception &) {
    }
    return false;
  }
  return true;
}

void NinjaHardware::close_port()
{
  std::lock_guard<std::mutex> lk(tx_mtx_);
  try {
    if (port_.IsOpen()) port_.Close();
  } catch (const std::exception &) {
  }
}

// un usb desconnectat no sempre dona error al llegir (read torna 0), pero l'ioctl torna EIO
bool NinjaHardware::port_alive()
{
  std::lock_guard<std::mutex> lk(tx_mtx_);
  if (!port_.IsOpen()) return false;
  int lines;
  return ioctl(port_.GetFileDescriptor(), TIOCMGET, &lines) == 0 || errno != EIO;
}

bool NinjaHardware::ctrl_and_wait(
  uint8_t cmd, const std::function<bool(const StatusMsg &)> & ok)
{
  uint32_t seen;
  {
    std::lock_guard<std::mutex> lk(rx_mtx_);
    seen = status_count_;
  }
  // es reenvia cada 200 ms: la resposta es pot perdre (radio, o es la primera trama despres
  // d'obrir el port i el fil lector la descarta). Les CTRL 1, 2 i 3 es poden repetir sense problema
  CtrlMsg msg{cmd, 0};
  auto next_send = Clock::now();
  const auto deadline = Clock::now() + std::chrono::duration<double>(CTRL_TIMEOUT_S);
  while (Clock::now() < deadline) {
    if (Clock::now() >= next_send) {
      send(MSG_CTRL, &msg, sizeof(msg));
      next_send += std::chrono::milliseconds(200);
    }
    {
      std::lock_guard<std::mutex> lk(rx_mtx_);
      if (status_count_ != seen) {
        seen = status_count_;
        if (ok(status_)) return true;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return false;
}

void NinjaHardware::reader_loop()
{
  std::vector<uint8_t> buf;
  bool garbage = true;   // descartar tot fins al primer 0x00
  bool open = true;      // configure ja l'ha obert
  auto last_rx = Clock::now();

  while (running_) {
    // port tancat (usb desconnectat): reintentar cada 500 ms, /dev/esp_master torna amb el hotplug
    if (!open) {
      if (!open_port()) {
        std::this_thread::sleep_for(REOPEN_PERIOD);
        continue;
      }
      RCLCPP_INFO(get_logger(), "%s reopened.", serial_port_.c_str());
      open = true;
      garbage = true;
      buf.clear();
      last_rx = Clock::now();
    }

    unsigned char b;
    try {
      port_.ReadByte(b, 100);   // ms
    } catch (const LibSerial::ReadTimeout &) {
      // silenci: o falla la radio (el port esta be, esperem) o s'ha desconnectat el usb
      if (Clock::now() - last_rx > SILENCE_CHECK && !port_alive()) {
        RCLCPP_WARN(get_logger(), "%s disconnected, reopening.", serial_port_.c_str());
        close_port();
        open = false;
      }
      continue;
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "Serial read: %s. Reopening %s.", e.what(), serial_port_.c_str());
      close_port();
      open = false;
      continue;
    }
    last_rx = Clock::now();

    if (b != 0) {
      if (buf.size() < MAX_FRAME) buf.push_back(b);
      else garbage = true;
      continue;
    }
    // 0x00: fi de trama
    if (garbage || buf.empty()) {
      garbage = false;
      buf.clear();
      continue;
    }

    uint8_t type, seq, len, payload[MAX_FRAME];
    const bool ok = decode_frame(buf.data(), static_cast<uint8_t>(buf.size()), type, seq, payload, len);
    buf.clear();
    if (!ok) continue;   // crc o cobs malament: es descarta

    // tipus conegut amb longitud correcta; la resta s'ignora
    std::lock_guard<std::mutex> lk(rx_mtx_);
    if (type == MSG_ENC && len == sizeof(EncMsg)) {
      std::memcpy(&enc_, payload, len);
      enc_time_ = Clock::now();
      enc_ever_ = true;
    } else if (type == MSG_IMU && len == sizeof(ImuMsg)) {
      std::memcpy(&imu_msg_, payload, len);
      imu_time_ = Clock::now();
      imu_ever_ = true;
    } else if (type == MSG_STATUS && len == sizeof(StatusMsg)) {
      std::memcpy(&status_, payload, len);
      status_count_++;
    }
  }
}

void NinjaHardware::stop_reader()
{
  running_ = false;
  if (reader_.joinable()) reader_.join();
}
}  // namespace ninja_hardware

PLUGINLIB_EXPORT_CLASS(
  ninja_hardware::NinjaHardware,
  hardware_interface::SystemInterface)
