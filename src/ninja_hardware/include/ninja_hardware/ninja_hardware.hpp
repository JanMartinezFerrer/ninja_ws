#ifndef NINJA_HARDWARE__NINJA_HARDWARE_HPP_
#define NINJA_HARDWARE__NINJA_HARDWARE_HPP_

#include <atomic>
#include <chrono>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <libserial/SerialPort.h>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "protocol.h"

namespace ninja_hardware
{
// PROTOCOL.md seccio 5. joints en l'ordre del urdf: F, RL, RR. sensor: la imu
class NinjaHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(NinjaHardware)

  ~NinjaHardware() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  using Clock = std::chrono::steady_clock;

  void reader_loop();   // fil que llegeix el port i guarda l'ultim ENC, IMU i STATUS
  void stop_reader();
  void imu_at_rest();   // gyro 0, acc (0, 0, 9.81): mai NaN cap a l'ekf
  bool open_port();      // obre i configura el port (tanca abans si cal)
  void close_port();
  bool port_alive();     // false si el usb s'ha desconnectat (fd penjat)
  bool send(uint8_t type, const void * payload, uint8_t len);   // false si no s'ha pogut enviar
  // envia CTRL cmd i espera un STATUS que compleixi ok
  bool ctrl_and_wait(uint8_t cmd, const std::function<bool(const StatusMsg &)> & ok);

  // parametres del urdf
  std::string serial_port_;
  int fw_version_ = 1;
  int enc_timeout_ms_ = 100;
  double max_wheel_accel_ = 10.0;   // rad/s², la teensy no fa rampa
  std::vector<std::string> joints_;
  std::string imu_;

  LibSerial::SerialPort port_;
  std::mutex tx_mtx_;
  uint8_t tx_seq_ = 0;

  // escrit pel fil lector
  std::thread reader_;
  std::atomic<bool> running_{false};
  std::mutex rx_mtx_;
  EncMsg enc_{};
  ImuMsg imu_msg_{};
  StatusMsg status_{};
  Clock::time_point enc_time_{}, imu_time_{};
  bool enc_ever_ = false, imu_ever_ = false;
  uint32_t status_count_ = 0;

  // odometria a partir dels passos
  EncMsg prev_enc_{};
  bool have_prev_ = false;
  double pos_[3] = {0, 0, 0};
  double vel_[3] = {0, 0, 0};
  double cmd_out_[3] = {0, 0, 0};   // ultima consigna enviada, per limitar l'acceleracio

  // reconnexio: mai tornem ERROR per l'enllaç, esperem que torni
  bool link_down_ = false;
  Clock::time_point last_enable_{};
};
}  // namespace ninja_hardware

#endif  // NINJA_HARDWARE__NINJA_HARDWARE_HPP_
