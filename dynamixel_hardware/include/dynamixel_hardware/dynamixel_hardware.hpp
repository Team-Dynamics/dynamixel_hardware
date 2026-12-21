// Copyright 2020 Yutaka Kondo <yutaka.kondo@youtalk.jp>
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef DYNAMIXEL_HARDWARE__DYNAMIXEL_HARDWARE_HPP_
#define DYNAMIXEL_HARDWARE__DYNAMIXEL_HARDWARE_HPP_

#include <dynamixel_workbench_toolbox/dynamixel_workbench.h>
#include <string.h>

#include <hardware_interface/handle.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <chrono>
#include <map>
#include <rclcpp_lifecycle/state.hpp>
#include <vector>

#include "dynamixel_hardware/bus_silence_watchdog.hpp"
#include "dynamixel_hardware/visiblity_control.h"
#include "rclcpp/macros.hpp"

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace dynamixel_hardware
{
struct JointValue
{
  double position{0.0};
  double velocity{0.0};
  double effort{0.0};
  double torque{0.0};
  double temperature{0.0};
};

struct Joint
{
  JointValue state{};
  JointValue command{};
  JointValue prev_command{};
};

enum class ControlMode {
  Position,
  Velocity,
  Torque,
  Currrent,
  ExtendedPosition,
  MultiTurn,
  CurrentBasedPosition,
  PWM,
};

struct SyncReadGroup
{
  uint8_t index;
  uint16_t pos_address;
  uint16_t pos_length;
  uint16_t vel_address;
  uint16_t vel_length;
  uint16_t cur_address;
  uint16_t cur_length;  uint16_t temp_address;
  uint16_t temp_length;  std::vector<uint8_t> joint_ids;
  std::vector<uint> joint_indices;
  // Register block the sync read covers (also used for single-motor reads)
  uint16_t start_address{0};
  uint16_t read_length{0};
  // Read-loss statistics for the current report window
  uint64_t reads{0};
  uint64_t lost{0};
  uint32_t lost_run{0};
  uint32_t longest_lost_run{0};
  uint32_t bus_silent{0};
  std::map<uint8_t, uint32_t> silent_ids;
  std::chrono::steady_clock::time_point last_probe{};
};

struct SyncReadGroupTemp
{
  uint8_t index;
  uint16_t temp_address;
  uint16_t temp_length;
  std::vector<uint8_t> joint_ids;
  std::vector<uint> joint_indices;
};

struct SyncWriteGroup
{
  uint8_t pos_index;
  uint8_t vel_index;
  uint16_t pos_address;
  uint16_t pos_length;
  uint16_t vel_address;
  uint16_t vel_length;
  std::vector<uint8_t> joint_ids;
  std::vector<uint> joint_indices;
};

class DynamixelHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(DynamixelHardware)

  DYNAMIXEL_HARDWARE_PUBLIC
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;

  DYNAMIXEL_HARDWARE_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  DYNAMIXEL_HARDWARE_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  DYNAMIXEL_HARDWARE_PUBLIC
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  DYNAMIXEL_HARDWARE_PUBLIC
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  DYNAMIXEL_HARDWARE_PUBLIC
  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  DYNAMIXEL_HARDWARE_PUBLIC
  return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  return_type disable_invert_drive();
  return_type enable_torque(const bool enabled);

  return_type set_control_mode(const ControlMode & mode, const bool force_set = false);

  return_type reset_command();

  CallbackReturn set_joint_positions();
  CallbackReturn set_joint_velocities();
  CallbackReturn set_joint_params();

  void apply_raw_state(
    uint joint_index, uint8_t id, int32_t position, int32_t velocity, int32_t current,
    int32_t temperature);
  bool read_motors_singly(SyncReadGroup & group);
  return_type check_bus_silence();
  void report_read_losses();

  DynamixelWorkbench dynamixel_workbench_;
  std::map<const char * const, const ControlItem *> control_items_;
  std::vector<Joint> joints_;
  std::vector<uint8_t> joint_ids_;
  std::vector<uint8_t> mimic_joint_ids_;
  std::vector<double> mimic_joint_multiplier_;
  std::vector<double> joint_gearing_;
  std::vector<double> joint_torque_constant_;
  std::vector<std::string> position_mode_;
  std::vector<int32_t> joint_goal_current_;
  std::vector<uint16_t> joint_model_numbers_;

  std::vector<SyncReadGroup> sync_read_groups_;
  std::vector<SyncWriteGroup> sync_write_groups_;
  rclcpp::Time last_temperature_read_time_{0, 0, RCL_ROS_TIME};
  std::chrono::steady_clock::time_point last_loss_report_{std::chrono::steady_clock::now()};
  // Whole bus silent for longer than the hardware parameter bus_silent_timeout -> read() ERROR
  BusSilenceWatchdog bus_watchdog_;

  bool torque_enabled_{false};
  ControlMode control_mode_{ControlMode::Position};
  bool mode_changed_{false};
  bool use_dummy_{false};
};
}  // namespace dynamixel_hardware

#endif  // DYNAMIXEL_HARDWARE__DYNAMIXEL_HARDWARE_HPP_
