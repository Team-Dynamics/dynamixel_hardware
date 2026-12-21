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

#include "dynamixel_hardware/dynamixel_hardware.hpp"

#include <algorithm>
#include <array>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace dynamixel_hardware
{
constexpr const char * kDynamixelHardware = "DynamixelHardware";
constexpr uint8_t kGoalPositionIndex = 0;
constexpr uint8_t kGoalVelocityIndex = 1;
constexpr uint8_t kPresentPositionVelocityCurrentIndex = 0;
constexpr const char * kGoalPositionItem = "Goal_Position";
constexpr const char * kGoalVelocityItem = "Goal_Velocity";
constexpr const char * kMovingSpeedItem = "Moving_Speed";
constexpr const char * kPresentPositionItem = "Present_Position";
constexpr const char * kPresentVelocityItem = "Present_Velocity";
constexpr const char * kPresentSpeedItem = "Present_Speed";
constexpr const char * kPresentCurrentItem = "Present_Current";
constexpr const char * kPresentLoadItem = "Present_Load";
constexpr const char * kPresentTemperatureItem = "Present_Temperature";
constexpr uint16_t kModelNumberXH430W350 = 1000;
constexpr uint16_t kModelNumberXH540W270 = 1100;
constexpr uint16_t kModelNumberPROH42020S300R = 51200;
constexpr uint16_t kModelNumberPROH42020S300RA = 51201;
constexpr uint16_t kModelNumberXH540V270 = 1140;
constexpr uint16_t kModelNumberPROH54100S500RA = 53769;
constexpr uint16_t kModelNumberPROH54200S500RA = 54025;

double get_torque_constant_nm_per_ampere(uint16_t model_number)
{
  switch (model_number) {
    case kModelNumberXH540W270:
      return 2.020;
    case kModelNumberXH430W350:
      return 2.615;
    // ROBOTIS e-manual: X series stall torque / stall current, PRO series continuous torque /
    // continuous current (no stall values given), as for the H42 below.
    case kModelNumberXH540V270:
      return 3.833;  // 9.2 Nm / 2.4 A at 24 V
    case kModelNumberPROH42020S300R:
    case kModelNumberPROH42020S300RA:
      return 3.400;  // 5.1 Nm / 1.5 A
    case kModelNumberPROH54100S500RA:
      return 4.600;  // 25.3 Nm / 5.5 A
    case kModelNumberPROH54200S500RA:
      return 4.806;  // 44.7 Nm / 9.3 A
    default:
      return 0.0;
  }
}

constexpr const char * const kExtraJointParameters[] = {
  "Profile_Velocity", "Profile_Acceleration", "Position_P_Gain", "Position_I_Gain",
  "Position_D_Gain",  "Velocity_P_Gain",      "Velocity_I_Gain", "Return_Delay_Time", "Drive_Mode"
};

CallbackReturn DynamixelHardware::on_init(const hardware_interface::HardwareInfo & info)
{
  RCLCPP_DEBUG(rclcpp::get_logger(kDynamixelHardware), "configure");
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  joints_.resize(info_.joints.size(), Joint());
  joint_ids_.resize(info_.joints.size(), 0);
  mimic_joint_ids_.resize(info_.joints.size(), 0);
  mimic_joint_multiplier_.resize(info_.joints.size(), 0.0);
  joint_gearing_.resize(info.joints.size(), 0.0);
  joint_torque_constant_.resize(info.joints.size(), 0.0);
  position_mode_.resize(info.joints.size(), "");
  joint_goal_current_.resize(info.joints.size(), 0.0);
  joint_model_numbers_.resize(info_.joints.size(), 0);

  for (uint i = 0; i < info_.joints.size(); i++) {
    joint_ids_[i] = std::stoi(info_.joints[i].parameters.at("id"));
    joints_[i].state.position = std::numeric_limits<double>::quiet_NaN();
    joints_[i].state.velocity = std::numeric_limits<double>::quiet_NaN();
    joints_[i].state.effort = std::numeric_limits<double>::quiet_NaN();
    joints_[i].state.torque = std::numeric_limits<double>::quiet_NaN();
    joints_[i].command.position = std::numeric_limits<double>::quiet_NaN();
    joints_[i].command.velocity = std::numeric_limits<double>::quiet_NaN();
    joints_[i].command.effort = std::numeric_limits<double>::quiet_NaN();
    joints_[i].command.torque = std::numeric_limits<double>::quiet_NaN();
    joints_[i].prev_command.position = joints_[i].command.position;
    joints_[i].prev_command.velocity = joints_[i].command.velocity;
    joints_[i].prev_command.effort = joints_[i].command.effort;
    joints_[i].prev_command.torque = joints_[i].command.torque;

    auto it = info_.joints[i].parameters.find("mimic");
    if (it != info_.joints[i].parameters.end()) {
      mimic_joint_ids_[i] = std::stoi(info_.joints[i].parameters.at("mimic"));
      mimic_joint_multiplier_[i] = std::stod(info_.joints[i].parameters.at("multiplier"));
      RCLCPP_INFO_STREAM(
        rclcpp::get_logger(kDynamixelHardware),
        "Joint " << info_.joints[i].name << " is a mimic of joint " << mimic_joint_ids_[i]
                 << " with multiplier " << mimic_joint_multiplier_[i]);
    } else {
      // set to itself to indicate that it is not a mimic joint
      mimic_joint_ids_[i] = joint_ids_[i];
    }

    it = info_.joints[i].parameters.find("gearing");

    if (it != info_.joints[i].parameters.end()) {
      joint_gearing_[i] = std::stod(info_.joints[i].parameters.at("gearing"));
      RCLCPP_INFO(
        rclcpp::get_logger(kDynamixelHardware), "Motor %d gearing: %f", i + 1, joint_gearing_[i]);
    } else {
      joint_gearing_[i] = 1.0;
      RCLCPP_INFO(
        rclcpp::get_logger(kDynamixelHardware), "Motor %d gearing: %f DEFAULT VALUE", i + 1,
        joint_gearing_[i]);
    }

    it = info_.joints[i].parameters.find("position_mode");

    if (it != info_.joints[i].parameters.end()) {
      std::string value = info_.joints[i].parameters.at("position_mode");

      position_mode_[i] = value;

      RCLCPP_INFO(
        rclcpp::get_logger(kDynamixelHardware), "Motor %d position mode: %s", i + 1,
        position_mode_[i].c_str());
    } else {
      position_mode_[i] = false;
      RCLCPP_INFO(
        rclcpp::get_logger(kDynamixelHardware),
        "Motor %d use_extended_position_mode: %s DEFAULT VALUE", i + 1, position_mode_[i].c_str());
    }

    it = info_.joints[i].parameters.find("goal_current");

    if (it != info_.joints[i].parameters.end()) {
      joint_goal_current_[i] = std::stod(info_.joints[i].parameters.at("goal_current"));
      RCLCPP_INFO(
        rclcpp::get_logger(kDynamixelHardware), "Motor %d goal_current: %d", i + 1,
        joint_goal_current_[i]);
    } else {
      joint_goal_current_[i] = 1.0;  //set to 1 mA
      RCLCPP_INFO(
        rclcpp::get_logger(kDynamixelHardware), "Motor %d goal_current: %d DEFAULT VALUE", i + 1,
        joint_goal_current_[i]);
    }
  }
  auto timeout_it = info_.hardware_parameters.find("bus_silent_timeout");
  if (timeout_it != info_.hardware_parameters.end()) {
    bus_watchdog_.set_timeout(BusSilenceWatchdog::Seconds(std::stod(timeout_it->second)));
  }
  if (bus_watchdog_.enabled()) {
    RCLCPP_INFO(
      rclcpp::get_logger(kDynamixelHardware), "bus_silent_timeout: %.1f s",
      bus_watchdog_.timeout().count());
  } else {
    RCLCPP_WARN(
      rclcpp::get_logger(kDynamixelHardware),
      "bus_silent_timeout <= 0: a silent bus (arm power off) is not reported as an error");
  }

  if (
    info_.hardware_parameters.find("use_dummy") != info_.hardware_parameters.end() &&
    info_.hardware_parameters.at("use_dummy") == "true") {
    use_dummy_ = true;
    RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "dummy mode");
    return CallbackReturn::SUCCESS;
  }

  auto usb_port = info_.hardware_parameters.at("usb_port");
  auto baud_rate = std::stoi(info_.hardware_parameters.at("baud_rate"));
  const char * log = nullptr;

  RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "usb_port: %s", usb_port.c_str());
  RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "baud_rate: %d", baud_rate);

  if (!dynamixel_workbench_.init(usb_port.c_str(), baud_rate, &log)) {
    RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
    return CallbackReturn::ERROR;
  }

  for (uint i = 0; i < info_.joints.size(); ++i) {
    uint16_t model_number = 0;
    if (!dynamixel_workbench_.ping(joint_ids_[i], &model_number, &log)) {
      RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
      return CallbackReturn::ERROR;
    }
    joint_model_numbers_[i] = model_number;
    joint_torque_constant_[i] = get_torque_constant_nm_per_ampere(model_number);
    if (joint_torque_constant_[i] <= 0.0) {
      RCLCPP_WARN(
        rclcpp::get_logger(kDynamixelHardware),
        "Motor %d model %u has no configured torque constant; torque state will remain 0.0",
        i + 1, model_number);
    } else {
      RCLCPP_INFO(
        rclcpp::get_logger(kDynamixelHardware),
        "Motor %d model %u torque constant: %.3f Nm/A", i + 1, model_number,
        joint_torque_constant_[i]);
    }
  }

  enable_torque(false);
  set_control_mode(ControlMode::Position, true);
  set_joint_params();
  enable_torque(true);

  // #const ControlItem * goal_position =
  // #  dynamixel_workbench_.getItemInfo(joint_ids_[0], kGoalPositionItem);
  // if (goal_position == nullptr) {
  //   return CallbackReturn::ERROR;
  // }

  // const ControlItem * goal_velocity =
  //   dynamixel_workbench_.getItemInfo(joint_ids_[0], kGoalVelocityItem);
  // if (goal_velocity == nullptr) {
  //   goal_velocity = dynamixel_workbench_.getItemInfo(joint_ids_[0], kMovingSpeedItem);
  // }
  // if (goal_velocity == nullptr) {
  //   return CallbackReturn::ERROR;
  // }

  // const ControlItem * present_position =
  //   dynamixel_workbench_.getItemInfo(joint_ids_[0], kPresentPositionItem);
  // if (present_position == nullptr) {
  //   return CallbackReturn::ERROR;
  // }

  // const ControlItem * present_velocity =
  //   dynamixel_workbench_.getItemInfo(joint_ids_[0], kPresentVelocityItem);
  // if (present_velocity == nullptr) {
  //   present_velocity = dynamixel_workbench_.getItemInfo(joint_ids_[0], kPresentSpeedItem);
  // }
  // if (present_velocity == nullptr) {
  //   return CallbackReturn::ERROR;
  // }

  // const ControlItem * present_current =
  //   dynamixel_workbench_.getItemInfo(joint_ids_[0], kPresentCurrentItem);
  // if (present_current == nullptr) {
  //   present_current = dynamixel_workbench_.getItemInfo(joint_ids_[0], kPresentLoadItem);
  // }
  // if (present_current == nullptr) {
  //   return CallbackReturn::ERROR;
  // }

  // control_items_[kGoalPositionItem] = goal_position;
  // control_items_[kGoalVelocityItem] = goal_velocity;
  // control_items_[kPresentPositionItem] = present_position;
  // control_items_[kPresentVelocityItem] = present_velocity;
  // control_items_[kPresentCurrentItem] = present_current;

  for (uint i = 0; i < info_.joints.size(); ++i) {
    const ControlItem * joint_goal_position =
      dynamixel_workbench_.getItemInfo(joint_ids_[i], kGoalPositionItem);
    if (joint_goal_position == nullptr) {
      return CallbackReturn::ERROR;
    }

    const ControlItem * joint_goal_velocity =
      dynamixel_workbench_.getItemInfo(joint_ids_[i], kGoalVelocityItem);
    if (joint_goal_velocity == nullptr) {
      joint_goal_velocity = dynamixel_workbench_.getItemInfo(joint_ids_[i], kMovingSpeedItem);
    }
    if (joint_goal_velocity == nullptr) {
      return CallbackReturn::ERROR;
    }

    const ControlItem * joint_present_position =
      dynamixel_workbench_.getItemInfo(joint_ids_[i], kPresentPositionItem);
    if (joint_present_position == nullptr) {
      return CallbackReturn::ERROR;
    }

    const ControlItem * joint_present_velocity =
      dynamixel_workbench_.getItemInfo(joint_ids_[i], kPresentVelocityItem);
    if (joint_present_velocity == nullptr) {
      joint_present_velocity = dynamixel_workbench_.getItemInfo(joint_ids_[i], kPresentSpeedItem);
    }
    if (joint_present_velocity == nullptr) {
      return CallbackReturn::ERROR;
    }

    const ControlItem * joint_present_current =
      dynamixel_workbench_.getItemInfo(joint_ids_[i], kPresentCurrentItem);
    if (joint_present_current == nullptr) {
      joint_present_current = dynamixel_workbench_.getItemInfo(joint_ids_[i], kPresentLoadItem);
    }
    if (joint_present_current == nullptr) {
      return CallbackReturn::ERROR;
    }

    const ControlItem * joint_present_temperature =
      dynamixel_workbench_.getItemInfo(joint_ids_[i], kPresentTemperatureItem);
    if (joint_present_temperature == nullptr) {
      return CallbackReturn::ERROR;
    }

    // Assign to SyncWriteGroup
    bool found_write_group = false;
    for (auto & group : sync_write_groups_) {
      if (group.pos_address == joint_goal_position->address &&
          group.pos_length == joint_goal_position->data_length &&
          group.vel_address == joint_goal_velocity->address &&
          group.vel_length == joint_goal_velocity->data_length) {
        group.joint_ids.push_back(joint_ids_[i]);
        group.joint_indices.push_back(i);
        found_write_group = true;
        break;
      }
    }
    if (!found_write_group) {
      SyncWriteGroup new_group;
      new_group.pos_address = joint_goal_position->address;
      new_group.pos_length = joint_goal_position->data_length;
      new_group.vel_address = joint_goal_velocity->address;
      new_group.vel_length = joint_goal_velocity->data_length;
      new_group.joint_ids.push_back(joint_ids_[i]);
      new_group.joint_indices.push_back(i);
      
      if (!dynamixel_workbench_.addSyncWriteHandler(
            new_group.pos_address, new_group.pos_length, &log)) {
        RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
        return CallbackReturn::ERROR;
      }
      new_group.pos_index = sync_write_groups_.size() * 2; // dynamixel sdk groups index 

      if (!dynamixel_workbench_.addSyncWriteHandler(
            new_group.vel_address, new_group.vel_length, &log)) {
        RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
        return CallbackReturn::ERROR;
      }
      new_group.vel_index = sync_write_groups_.size() * 2 + 1;
      
      sync_write_groups_.push_back(new_group);
    }

    // Assign to SyncReadGroup
    bool found_read_group = false;
    for (auto & group : sync_read_groups_) {
      if (group.pos_address == joint_present_position->address &&
          group.pos_length == joint_present_position->data_length &&
          group.vel_address == joint_present_velocity->address &&
          group.vel_length == joint_present_velocity->data_length &&
          group.cur_address == joint_present_current->address &&
          group.cur_length == joint_present_current->data_length &&
          group.temp_address == joint_present_temperature->address &&
          group.temp_length == joint_present_temperature->data_length) {
        group.joint_ids.push_back(joint_ids_[i]);
        group.joint_indices.push_back(i);
        found_read_group = true;
        break;
      }
    }
    if (!found_read_group) {
      SyncReadGroup new_group;
      new_group.pos_address = joint_present_position->address;
      new_group.pos_length = joint_present_position->data_length;
      new_group.vel_address = joint_present_velocity->address;
      new_group.vel_length = joint_present_velocity->data_length;
      new_group.cur_address = joint_present_current->address;
      new_group.cur_length = joint_present_current->data_length;
      new_group.temp_address = joint_present_temperature->address;
      new_group.temp_length = joint_present_temperature->data_length;
      new_group.joint_ids.push_back(joint_ids_[i]);
      new_group.joint_indices.push_back(i);

      uint16_t start_address = std::min(
        {new_group.pos_address, new_group.cur_address, new_group.vel_address, new_group.temp_address});
      uint16_t end_address = std::max(
        {(uint16_t)(new_group.pos_address + new_group.pos_length),
         (uint16_t)(new_group.cur_address + new_group.cur_length),
         (uint16_t)(new_group.vel_address + new_group.vel_length),
         (uint16_t)(new_group.temp_address + new_group.temp_length)});
      uint16_t read_length = end_address - start_address;

      if (!dynamixel_workbench_.addSyncReadHandler(start_address, read_length, &log)) {
        RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
        return CallbackReturn::ERROR;
      }
      new_group.index = sync_read_groups_.size();
      new_group.start_address = start_address;
      new_group.read_length = read_length;

      sync_read_groups_.push_back(new_group);
    }
  }

  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> DynamixelHardware::export_state_interfaces()
{
  RCLCPP_DEBUG(rclcpp::get_logger(kDynamixelHardware), "export_state_interfaces");
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (uint i = 0; i < info_.joints.size(); i++) {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &joints_[i].state.position));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &joints_[i].state.velocity));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &joints_[i].state.effort));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, "torque", &joints_[i].state.torque));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, "temperature", &joints_[i].state.temperature));
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> DynamixelHardware::export_command_interfaces()
{
  RCLCPP_DEBUG(rclcpp::get_logger(kDynamixelHardware), "export_command_interfaces");
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (uint i = 0; i < info_.joints.size(); i++) {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &joints_[i].command.position));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &joints_[i].command.velocity));
  }

  return command_interfaces;
}

CallbackReturn DynamixelHardware::on_activate(const rclcpp_lifecycle::State & /* previous_state */)
{
  RCLCPP_DEBUG(rclcpp::get_logger(kDynamixelHardware), "start");
  for (uint i = 0; i < joints_.size(); i++) {
    if (use_dummy_ && std::isnan(joints_[i].state.position)) {
      joints_[i].state.position = 0.0;
      joints_[i].state.velocity = 0.0;
      joints_[i].state.effort = 0.0;
      joints_[i].state.torque = 0.0;
    }
  }
  bus_watchdog_.reset(std::chrono::steady_clock::now());
  read(rclcpp::Time{}, rclcpp::Duration(0, 0));
  reset_command();
  write(rclcpp::Time{}, rclcpp::Duration(0, 0));

  return CallbackReturn::SUCCESS;
}

CallbackReturn DynamixelHardware::on_deactivate(
  const rclcpp_lifecycle::State & /* previous_state */)
{
  RCLCPP_DEBUG(rclcpp::get_logger(kDynamixelHardware), "stop");
  return CallbackReturn::SUCCESS;
}

return_type DynamixelHardware::read(
  const rclcpp::Time & /* time */, const rclcpp::Duration & /* period */)
{
  if (use_dummy_) {
    return return_type::OK;
  }

  const char * log = nullptr;
  static int read_counter = 0;
  read_counter++;
  static rclcpp::Clock steady_clock(RCL_STEADY_TIME);

  for (auto & group : sync_read_groups_) {
    std::vector<int32_t> positions(group.joint_ids.size(), 0);
    std::vector<int32_t> velocities(group.joint_ids.size(), 0);
    std::vector<int32_t> currents(group.joint_ids.size(), 0);
    std::vector<int32_t> temperatures(group.joint_ids.size(), 0);

    group.reads++;
    if (!dynamixel_workbench_.syncRead(
          group.index, group.joint_ids.data(), group.joint_ids.size(), &log)) {
      group.lost++;
      group.lost_run++;
      group.longest_lost_run = std::max(group.longest_lost_run, group.lost_run);
      if (bus_watchdog_.tripped()) {
        // Already reported as "bus silent"; keep trying the sync read quietly to notice recovery.
        continue;
      }
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger(kDynamixelHardware), steady_clock, 1000, "syncRead: %s", log);
      // Find out which motor is silent and keep the others' state fresh.
      if (read_motors_singly(group)) {
        bus_watchdog_.answered(std::chrono::steady_clock::now());
      }
      continue;
    }
    group.lost_run = 0;
    bus_watchdog_.answered(std::chrono::steady_clock::now());

    bool read_success = true;

    if (!dynamixel_workbench_.getSyncReadData(
          group.index, group.joint_ids.data(), group.joint_ids.size(),
          group.cur_address, group.cur_length, currents.data(), &log)) {
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger(kDynamixelHardware), steady_clock, 1000, "Current: %s", log);
      read_success = false;
    }

    if (!dynamixel_workbench_.getSyncReadData(
          group.index, group.joint_ids.data(), group.joint_ids.size(),
          group.temp_address, group.temp_length, temperatures.data(), &log)) {
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger(kDynamixelHardware), steady_clock, 1000, "Temperature: %s", log);
      read_success = false;
    }

    if (!dynamixel_workbench_.getSyncReadData(
          group.index, group.joint_ids.data(), group.joint_ids.size(),
          group.vel_address, group.vel_length, velocities.data(), &log)) {
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger(kDynamixelHardware), steady_clock, 1000, "Velocity: %s", log);
      read_success = false;
    }

    if (!dynamixel_workbench_.getSyncReadData(
          group.index, group.joint_ids.data(), group.joint_ids.size(),
          group.pos_address, group.pos_length, positions.data(), &log)) {
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger(kDynamixelHardware), steady_clock, 1000, "Position: %s", log);
      read_success = false;
    }

    if (read_success) {
      for (uint i = 0; i < group.joint_ids.size(); i++) {
        apply_raw_state(
          group.joint_indices[i], group.joint_ids[i], positions[i], velocities[i], currents[i],
          temperatures[i]);
      }
    }
  }

  if (!bus_watchdog_.tripped()) {
    report_read_losses();
  }
  return check_bus_silence();
}

// No motor of any group answered (sync read or single read) for bus_silent_timeout:
// the arm's power supply is off or the bus cable is unplugged. Returning ERROR makes
// ros2_control take the hardware out of service (on_error -> UNCONFIGURED), so read()
// and write() are no longer called. Nothing is written to the motors here.
// One ERROR line, then at most one per minute if read() keeps being called.
return_type DynamixelHardware::check_bus_silence()
{
  const auto status = bus_watchdog_.check(std::chrono::steady_clock::now());
  if (!status.silent) {
    return return_type::OK;
  }
  if (status.log) {
    RCLCPP_ERROR(
      rclcpp::get_logger(kDynamixelHardware),
      "Dynamixel bus silent for %.0f s: arm power off or bus cable unplugged. "
      "No motor answers; read() returns ERROR and ros2_control takes the arm hardware out of service.",
      status.silent_for);
  }
  return return_type::ERROR;
}

void DynamixelHardware::apply_raw_state(
  uint index, uint8_t id, int32_t position, int32_t velocity, int32_t current, int32_t temperature)
{
  joints_[index].state.position =
    dynamixel_workbench_.convertValue2Radian(id, position) / joint_gearing_[index];
  joints_[index].state.velocity = dynamixel_workbench_.convertValue2Velocity(id, velocity);
  joints_[index].state.effort = dynamixel_workbench_.convertValue2Current(current);
  joints_[index].state.torque = joints_[index].state.effort * joint_torque_constant_[index] / 1000.0;
  joints_[index].state.temperature = static_cast<double>(temperature);
}

// After a failed sync read: read each motor of the group on its own (one read instruction,
// the same registers), record which ID stays silent and use the answers of the others.
// Only READS go over the bus here; nothing is written to the motors.
// Rate-limited, and stops after two silent motors in a row (then the whole bus is silent,
// not a single motor), because every silent motor costs one packet timeout in the loop.
bool DynamixelHardware::read_motors_singly(SyncReadGroup & group)
{
  constexpr auto kProbeInterval = std::chrono::milliseconds(500);
  const auto now = std::chrono::steady_clock::now();
  if (now - group.last_probe < kProbeInterval || group.read_length <= 4) {
    return false;
  }
  group.last_probe = now;

  // readRegister() returns one byte per element for blocks longer than 4 bytes.
  std::vector<uint32_t> bytes(group.read_length, 0);
  auto field = [&](uint16_t address, uint16_t length) -> int32_t {
    const uint16_t offset = address - group.start_address;
    uint32_t value = 0;
    for (uint16_t b = 0; b < length; b++) {
      value |= (bytes[offset + b] & 0xFF) << (8 * b);
    }
    return static_cast<int32_t>(value);  // same raw value getSyncReadData() gives
  };

  const char * log = nullptr;
  uint32_t silent_in_a_row = 0;
  bool any_answered = false;
  for (uint i = 0; i < group.joint_ids.size(); i++) {
    const uint8_t id = group.joint_ids[i];
    if (!dynamixel_workbench_.readRegister(
          id, group.start_address, group.read_length, bytes.data(), &log)) {
      group.silent_ids[id]++;
      if (++silent_in_a_row >= 2) {
        group.bus_silent++;
        return any_answered;
      }
      continue;
    }
    silent_in_a_row = 0;
    any_answered = true;
    apply_raw_state(
      group.joint_indices[i], id, field(group.pos_address, group.pos_length),
      field(group.vel_address, group.vel_length), field(group.cur_address, group.cur_length),
      field(group.temp_address, group.temp_length));
  }
  return any_answered;
}

// Every 10 s, for each group that lost reads: how many, the longest run of lost cycles,
// and which motors stayed silent when read singly.
void DynamixelHardware::report_read_losses()
{
  constexpr auto kReportInterval = std::chrono::seconds(10);
  const auto now = std::chrono::steady_clock::now();
  if (now - last_loss_report_ < kReportInterval) {
    return;
  }
  last_loss_report_ = now;

  for (auto & group : sync_read_groups_) {
    if (group.lost > 0) {
      std::string ids;
      for (auto id : group.joint_ids) {
        ids += (ids.empty() ? "" : ",") + std::to_string(id);
      }
      std::string silent;
      for (const auto & [id, count] : group.silent_ids) {
        silent += " id" + std::to_string(id) + "x" + std::to_string(count);
      }
      RCLCPP_WARN(
        rclcpp::get_logger(kDynamixelHardware),
        "Read losses, motors %s: %lu of %lu reads lost (%.1f %%) in the last 10 s, longest run %u "
        "reads; silent when read singly:%s; whole bus silent x%u",
        ids.c_str(), static_cast<unsigned long>(group.lost), static_cast<unsigned long>(group.reads),
        100.0 * group.lost / std::max<uint64_t>(group.reads, 1), group.longest_lost_run,
        silent.empty() ? " none" : silent.c_str(), group.bus_silent);
    }
    group.reads = 0;
    group.lost = 0;
    group.longest_lost_run = group.lost_run;
    group.bus_silent = 0;
    group.silent_ids.clear();
  }
}

return_type DynamixelHardware::write(
  const rclcpp::Time & /* time */, const rclcpp::Duration & /* period */)
{
  //printout all joint positions
  // std::ostringstream oss;
  // for (size_t i = 0; i < joints_.size(); ++i) {
  //   if (i > 0) oss << ", ";
  //   oss << "joint" << (i + 1) << ": " << joints_[i].command.position;
  // }
  // std::string result = oss.str();

  // RCLCPP_ERROR_STREAM(rclcpp::get_logger(kDynamixelHardware), result);

  //ceck if command is nan then replace with previous command
  for (size_t i = 0; i < joints_.size(); ++i) {
    if (std::isnan(joints_[i].command.position)) {
      // RCLCPP_INFO(
      //   rclcpp::get_logger(kDynamixelHardware),
      //   "=========== DEBUG POSTOZERO AVOID motor: %ld command: %f to prevcommand: %f ===========",
      //  i + 1, joints_[i].command.position, joints_[i].prev_command.position);

      joints_[i].command.position = joints_[i].prev_command.position;
    }
  }

  if (use_dummy_) {
    for (auto & joint : joints_) {
      joint.prev_command.position = joint.command.position;
      joint.state.position = joint.command.position;
    }
    return return_type::OK;
  }

  // Velocity control
  if (std::any_of(joints_.cbegin(), joints_.cend(), [](auto j) {
        return j.command.velocity != j.prev_command.velocity;
      })) {
    set_control_mode(ControlMode::Velocity);
    if (mode_changed_) {
      set_joint_params();
    }
    set_joint_velocities();
    return return_type::OK;
  }

  for (uint8_t i = 0; i < joints_.size(); i++) {
    if (mimic_joint_ids_[i] != joint_ids_[i]) {
      // get index of mimic joint
      auto it = std::find_if(joint_ids_.begin(), joint_ids_.end(), [&](uint8_t id) {
        return id == mimic_joint_ids_[i];
      });

      auto index = std::distance(joint_ids_.begin(), it);

      joints_[i].command.position = joints_[index].command.position * mimic_joint_multiplier_[i];
    }
  }

  // Position control
  if (std::any_of(joints_.cbegin(), joints_.cend(), [](auto j) {
        //RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "====== DEBUG: command.position: %f, prev_command.position: %f ======", j.command.position, j.prev_command.position);
        return j.command.position != j.prev_command.position;
      })) {
    //RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "====== DEBUG: 396 Position Control Mode ======");

    set_control_mode(ControlMode::Position);
    if (mode_changed_) {
      set_joint_params();
    }
    set_joint_positions();
    return return_type::OK;
  }

  // Effort control
  if (std::any_of(
        joints_.cbegin(), joints_.cend(), [](auto j) { return j.command.effort != 0.0; })) {
    RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "Effort control is not implemented");
    return return_type::ERROR;
  }

  // If all command values are unchanged, then remain in existing control mode and set
  // corresponding command values
  switch (control_mode_) {
    case ControlMode::Velocity:
      set_joint_velocities();
      return return_type::OK;
      break;
    case ControlMode::Position:
      set_joint_positions();
      return return_type::OK;
      break;
    default:  // effort, etc
      RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "Control mode not implemented");
      return return_type::ERROR;
      break;
  }
}

return_type DynamixelHardware::disable_invert_drive()
{
  const char * log = nullptr;

  for (uint i = 0; i < info_.joints.size(); ++i) {
    if (!dynamixel_workbench_.itemWrite(joint_ids_[i], "Drive_Mode", 0, &log)) {
      RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
      return return_type::ERROR;
    }
  }

  return return_type::OK;
}

return_type DynamixelHardware::enable_torque(const bool enabled)
{
  const char * log = nullptr;

  if (enabled && !torque_enabled_) {
    for (uint i = 0; i < info_.joints.size(); ++i) {
      if (!dynamixel_workbench_.torqueOn(joint_ids_[i], &log)) {
        RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
        return return_type::ERROR;
      }
    }
    reset_command();
    RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "Torque enabled");
  } else if (!enabled && torque_enabled_) {
    for (uint i = 0; i < info_.joints.size(); ++i) {
      if (!dynamixel_workbench_.torqueOff(joint_ids_[i], &log)) {
        RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
        return return_type::ERROR;
      }
    }
    RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "Torque disabled");
  }

  torque_enabled_ = enabled;
  return return_type::OK;
}

return_type DynamixelHardware::set_control_mode(const ControlMode & mode, const bool force_set)
{
  const char * log = nullptr;
  mode_changed_ = false;

  if (mode == ControlMode::Velocity && (force_set || control_mode_ != ControlMode::Velocity)) {
    RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "velocity control1");
    bool torque_enabled = torque_enabled_;
    if (torque_enabled) {
      enable_torque(false);
    }

    for (uint i = 0; i < joint_ids_.size(); ++i) {
      if (!dynamixel_workbench_.setVelocityControlMode(joint_ids_[i], &log)) {
        RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
        return return_type::ERROR;
      }
    }
    RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "Velocity control");
    if (control_mode_ != ControlMode::Velocity) {
      mode_changed_ = true;
      control_mode_ = ControlMode::Velocity;
    }

    if (torque_enabled) {
      enable_torque(true);
    }
    return return_type::OK;
  }

  //set mode for each motor individually based on param
  if (mode == ControlMode::Position && (force_set || control_mode_ != ControlMode::Position)) {
    bool torque_enabled = torque_enabled_;
    if (torque_enabled) {
      enable_torque(false);
    }
    for (uint i = 0; i < joint_ids_.size(); ++i) {
      if (position_mode_[i] == "position") {
        RCLCPP_INFO(
          rclcpp::get_logger(kDynamixelHardware), "Motor %d  set Position Control mode", i + 1);

        RCLCPP_INFO(
          rclcpp::get_logger(kDynamixelHardware), "=========== DEBUG 519 SET POSMODE ===========");

        if (!dynamixel_workbench_.setPositionControlMode(joint_ids_[i], &log)) {
          RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
          return return_type::ERROR;
        }
      } else if (position_mode_[i] == "extendedPosition") {
        RCLCPP_INFO(
          rclcpp::get_logger(kDynamixelHardware), "Motor %d  set ExtendedPosition Control mode",
          i + 1);
        if (!dynamixel_workbench_.setExtendedPositionControlMode(joint_ids_[i], &log)) {
          RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
          RCLCPP_INFO(
            rclcpp::get_logger(kDynamixelHardware),
            "Motor %d  FAILED to set ExtendedPosition Control mode", i + 1);
          return return_type::ERROR;
        }
      } else if (position_mode_[i] == "currentBasedPosition") {
        RCLCPP_INFO(
          rclcpp::get_logger(kDynamixelHardware),
          "Motor %d set CurrentBasedPosition Control mode", i + 1);

        // Dynamische Prüfung: Ist es ein Pro-Motor (Modellnummern der P-Serie sind i.d.R. > 5000)
        uint16_t model_number = 0;
        dynamixel_workbench_.ping(joint_ids_[i], &model_number, &log);
        
        // Bei Pro/P-Serie (PH42) ist der Modus 4, bei X/MX-Serie ist es 5
        int32_t operating_mode_value = (model_number >= 2000) ? 4 : 5; 

        if (!dynamixel_workbench_.writeRegister(joint_ids_[i], "Operating_Mode", operating_mode_value, &log)) {
          RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
          return return_type::ERROR;
        }

        RCLCPP_INFO(
          rclcpp::get_logger(kDynamixelHardware),
          "===== Motor %d set goalCurrent %d ======", i + 1, static_cast<int>(joint_goal_current_[i]));

        if (!dynamixel_workbench_.writeRegister(
              joint_ids_[i], "Goal_Current", static_cast<int32_t>(joint_goal_current_[i]),
              &log)) {
          RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
          return return_type::ERROR;
        }
      } else {
        RCLCPP_INFO(
          rclcpp::get_logger(kDynamixelHardware), "- failed to set Mode control mode silent fail");
      }
    }
    RCLCPP_INFO(
      rclcpp::get_logger(kDynamixelHardware), "set control mode ExtendedPosition control");
    if (control_mode_ != ControlMode::Position) {
      mode_changed_ = true;
      //RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "====== DEBUG: mode changed ======");
      control_mode_ = ControlMode::Position;
    }

    if (torque_enabled) {
      enable_torque(true);
    }
    return return_type::OK;
  }

  if (control_mode_ != ControlMode::Velocity && control_mode_ != ControlMode::Position) {
    RCLCPP_FATAL(
      rclcpp::get_logger(kDynamixelHardware), "Only position/velocity control are implemented");
    return return_type::ERROR;
  }

  return return_type::OK;
}

return_type DynamixelHardware::reset_command()
{
  for (uint i = 0; i < joints_.size(); i++) {
    joints_[i].command.position = joints_[i].state.position;
    joints_[i].command.velocity = 0.0;
    joints_[i].command.effort = 0.0;
    joints_[i].prev_command.position = joints_[i].command.position;
    joints_[i].prev_command.velocity = joints_[i].command.velocity;
    joints_[i].prev_command.effort = joints_[i].command.effort;
  }

  return return_type::OK;
}

CallbackReturn DynamixelHardware::set_joint_positions()
{
  const char * log = nullptr;
  static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
  
  for (auto & group : sync_write_groups_) {
    std::vector<int32_t> commands(group.joint_ids.size(), 0);
    for (uint i = 0; i < group.joint_ids.size(); i++) {
      uint index = group.joint_indices[i];
      joints_[index].prev_command.position = joints_[index].command.position;
      commands[i] = dynamixel_workbench_.convertRadian2Value(
        group.joint_ids[i], static_cast<float>(joints_[index].command.position * joint_gearing_[index]));
    }
    if (!dynamixel_workbench_.syncWrite(
          group.pos_index, group.joint_ids.data(), group.joint_ids.size(), commands.data(), 1, &log)) {
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger(kDynamixelHardware), steady_clock, 1000, "set_joint_positions: %s", log);
    }
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn DynamixelHardware::set_joint_velocities()
{
  const char * log = nullptr;
  static rclcpp::Clock steady_clock(RCL_STEADY_TIME);

  for (auto & group : sync_write_groups_) {
    std::vector<int32_t> commands(group.joint_ids.size(), 0);
    for (uint i = 0; i < group.joint_ids.size(); i++) {
      uint index = group.joint_indices[i];
      joints_[index].prev_command.velocity = joints_[index].command.velocity;
      commands[i] = dynamixel_workbench_.convertVelocity2Value(
        group.joint_ids[i], static_cast<float>(joints_[index].command.velocity));
    }
    if (!dynamixel_workbench_.syncWrite(
          group.vel_index, group.joint_ids.data(), group.joint_ids.size(), commands.data(), 1, &log)) {
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger(kDynamixelHardware), steady_clock, 1000, "set_joint_velocities: %s", log);
    }
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn DynamixelHardware::set_joint_params()
{
  const char * log = nullptr;
  for (uint i = 0; i < info_.joints.size(); ++i) {
    // Hardcode Return_Delay_Time to 0 for RS485 100Hz+ sync read stability. Overrides default 250 (500us)
    if (!dynamixel_workbench_.itemWrite(joint_ids_[i], "Return_Delay_Time", 0, &log)) {
      RCLCPP_WARN(rclcpp::get_logger(kDynamixelHardware), "Failed to set Return_Delay_Time: %s", log);
    }
    
    for (auto paramName : kExtraJointParameters) {
      if (info_.joints[i].parameters.find(paramName) != info_.joints[i].parameters.end()) {
        auto value = std::stoi(info_.joints[i].parameters.at(paramName));
        if (!dynamixel_workbench_.itemWrite(joint_ids_[i], paramName, value, &log)) {
          RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
          return CallbackReturn::ERROR;
        }
        RCLCPP_INFO(
          rclcpp::get_logger(kDynamixelHardware), "%s set to %d for joint %d", paramName, value, i);
      }
    }
  }
  return CallbackReturn::SUCCESS;
}

}  // namespace dynamixel_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(dynamixel_hardware::DynamixelHardware, hardware_interface::SystemInterface)
