// Copyright 2024 ROBOTIS CO., LTD.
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
//
// Authors: Hye-Jong KIM, Sungho Woo, Woojin Wie

#include "dynamixel_hardware_interface/dynamixel_hardware_interface.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <csignal>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>
#include <string>
#include <map>
#include <unordered_map>
#include <iomanip>
#include <sstream>
#include <stdexcept>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "dynamixel_hardware_interface/stored_current_limit.hpp"
#include "rclcpp/rclcpp.hpp"

namespace dynamixel_hardware_interface
{

namespace
{

constexpr std::size_t kHealthSchemaVersion = 0;
constexpr std::size_t kHealthDriverInstanceId = 1;
constexpr std::size_t kHealthReadFailureCount = 2;
constexpr std::size_t kHealthWriteFailureCount = 3;
constexpr std::size_t kHealthConsecutiveReadFailures = 4;
constexpr std::size_t kHealthConsecutiveWriteFailures = 5;
constexpr std::size_t kHealthCurrentReadError = 6;
constexpr std::size_t kHealthCurrentWriteError = 7;
constexpr std::size_t kHealthLastCommError = 8;
constexpr std::size_t kHealthLastFailureStampNs = 9;
constexpr std::size_t kHealthFailSafeTriggered = 10;
constexpr std::size_t kHealthTorqueAllEnabled = 11;
constexpr std::size_t kHealthHardwareErrorMask = 12;
constexpr std::size_t kHealthTorqueAllDisabled = 13;
constexpr std::size_t kHealthTorqueEnableInhibited = 14;
constexpr std::size_t kHealthHardwareErrorExpectedCount = 15;
constexpr std::size_t kHealthHardwareErrorMonitoredCount = 16;
constexpr std::size_t kHealthHardwareErrorMonitoringComplete = 17;
constexpr std::size_t kHealthInputVoltageExpectedCount = 18;
constexpr std::size_t kHealthInputVoltageMonitoredCount = 19;
constexpr std::size_t kHealthInputVoltageMonitoringComplete = 20;
constexpr std::size_t kHealthInputVoltageMinV = 21;
constexpr std::size_t kHealthInputVoltageMinId = 22;
constexpr std::size_t kHealthValueCount = 23;
constexpr std::chrono::milliseconds kHealthPublishPeriod{50};

bool ParseBooleanHardwareParameter(const std::string & text, bool & value)
{
  const auto first = text.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return false;
  }
  const auto last = text.find_last_not_of(" \t\r\n");
  std::string normalized = text.substr(first, last - first + 1);
  std::transform(
    normalized.begin(), normalized.end(), normalized.begin(),
    [](unsigned char character) {return static_cast<char>(std::tolower(character));});
  if (normalized == "true" || normalized == "1") {
    value = true;
    return true;
  }
  if (normalized == "false" || normalized == "0") {
    value = false;
    return true;
  }
  return false;
}

}  // namespace

DynamixelHardware::DynamixelHardware()
: rclcpp::Node("dynamixel_hardware_interface"),
  logger_(rclcpp::get_logger("dynamixel_hardware_interface"))
{
  dxl_status_ = DXL_OK;
  dxl_torque_status_ = TORQUE_DISABLED;
  err_timeout_ms_ = 500;
  is_read_in_error_ = false;
  is_write_in_error_ = false;
  read_error_duration_ = rclcpp::Duration(0, 0);
  write_error_duration_ = rclcpp::Duration(0, 0);
}

DynamixelHardware::~DynamixelHardware()
{
  stop();

  if (rclcpp::ok()) {
    RCLCPP_INFO(logger_, "Shutting down ROS2 node...");
  }
}

hardware_interface::CallbackReturn DynamixelHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    RCLCPP_ERROR_STREAM(logger_, "Failed to initialize DynamixelHardware");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.hardware_parameters.find("number_of_joints") == info_.hardware_parameters.end()) {
    RCLCPP_ERROR_STREAM(
      logger_,
      "Required parameter 'number_of_joints' not found in hardware parameters");
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (info_.hardware_parameters.find("number_of_transmissions") ==
    info_.hardware_parameters.end())
  {
    RCLCPP_ERROR_STREAM(
      logger_,
      "Required parameter 'number_of_transmissions' not found in hardware parameters");
    return hardware_interface::CallbackReturn::ERROR;
  }

  num_of_joints_ = static_cast<size_t>(stoi(info_.hardware_parameters["number_of_joints"]));
  gravity_current_budget_ = info_.hardware_parameters.count("gravity_current_budget") &&
    info_.hardware_parameters.at("gravity_current_budget") == "true";
  num_of_transmissions_ =
    static_cast<size_t>(stoi(info_.hardware_parameters["number_of_transmissions"]));

  if (!SetMatrix()) {
    RCLCPP_ERROR_STREAM(logger_, "Failed to set transmission matrices");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.hardware_parameters.find("port_name") == info_.hardware_parameters.end()) {
    RCLCPP_ERROR_STREAM(logger_, "Required parameter 'port_name' not found in hardware parameters");
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (info_.hardware_parameters.find("baud_rate") == info_.hardware_parameters.end()) {
    RCLCPP_ERROR_STREAM(logger_, "Required parameter 'baud_rate' not found in hardware parameters");
    return hardware_interface::CallbackReturn::ERROR;
  }

  port_name_ = info_.hardware_parameters["port_name"];
  baud_rate_ = info_.hardware_parameters["baud_rate"];
  if (info_.hardware_parameters.find("error_timeout_ms") != info_.hardware_parameters.end()) {
    try {
      err_timeout_ms_ = stod(info_.hardware_parameters["error_timeout_ms"]);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        logger_, "Failed to parse error_timeout_ms parameter: %s, using default value",
        e.what());
    }
  } else {
    RCLCPP_INFO(logger_, "error_timeout_ms parameter not found, using default value of 500ms");
  }

  // Ceiling for the additive HW_IF_POSITION_OFFSET channel. Deliberately read
  // here and clamped in write(): a runaway operator command must be bounded at
  // the last point before the bus, not only by whichever node produced it.
  if (info_.hardware_parameters.find("max_position_offset") !=
    info_.hardware_parameters.end())
  {
    try {
      const double requested = stod(info_.hardware_parameters["max_position_offset"]);
      if (!std::isfinite(requested) || requested < 0.0) {
        RCLCPP_ERROR(
          logger_, "max_position_offset must be finite and non-negative; using %.3f rad",
          max_position_offset_);
      } else {
        max_position_offset_ = requested;
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        logger_, "Failed to parse max_position_offset parameter: %s, using default value",
        e.what());
    }
  }
  RCLCPP_INFO(
    logger_, "Manual position-offset channel limited to +/-%.3f rad", max_position_offset_);

  const auto read_timeout_parameter = info_.hardware_parameters.find("read_packet_timeout_ms");
  if (read_timeout_parameter != info_.hardware_parameters.end()) {
    if (!ParseReadPacketTimeoutMs(read_timeout_parameter->second, read_packet_timeout_ms_)) {
      RCLCPP_ERROR(
        logger_,
        "Invalid read_packet_timeout_ms '%s': expected a finite value in [%.1f, %.1f] ms",
        read_timeout_parameter->second.c_str(), kMinimumReadPacketTimeoutMs,
        kMaximumReadPacketTimeoutMs);
      return hardware_interface::CallbackReturn::ERROR;
    }
  } else {
    RCLCPP_INFO(
      logger_, "read_packet_timeout_ms parameter not found, using default value of %.1fms",
      kDefaultReadPacketTimeoutMs);
  }
  RCLCPP_INFO(
    logger_, "Dynamixel read-packet timeout: %.1fms", read_packet_timeout_ms_);

  ReadTransportMode read_transport_mode = ReadTransportMode::MULTI_SYNC;
  const auto read_transport_parameter = info_.hardware_parameters.find("read_transport_mode");
  if (read_transport_parameter != info_.hardware_parameters.end()) {
    if (!ParseReadTransportMode(read_transport_parameter->second, read_transport_mode)) {
      RCLCPP_ERROR(
        logger_,
        "Invalid read_transport_mode '%s': expected 'multi_sync' or "
        "'sequential_single_sync'; refusing hardware initialization",
        read_transport_parameter->second.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  RCLCPP_INFO(
    logger_, "Dynamixel read transport: %s", ReadTransportModeName(read_transport_mode));

  if (info_.hardware_parameters.find("consecutive_failure_shutdown_threshold") !=
    info_.hardware_parameters.end())
  {
    try {
      consecutive_failure_shutdown_threshold_ =
        std::stoi(info_.hardware_parameters["consecutive_failure_shutdown_threshold"]);
      if (consecutive_failure_shutdown_threshold_ <= 0) {
        throw std::invalid_argument("value must be greater than zero");
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        logger_,
        "Invalid consecutive_failure_shutdown_threshold: %s; using default value 10",
        e.what());
      consecutive_failure_shutdown_threshold_ = 10;
    }
  } else {
    RCLCPP_INFO(
      logger_,
      "consecutive_failure_shutdown_threshold not found, using default value 10");
  }
  RCLCPP_INFO(
    logger_, "Dynamixel communication fail-safe threshold: %d consecutive failures",
    consecutive_failure_shutdown_threshold_);

  if (info_.hardware_parameters.find("auto_enable_torque_on_start") !=
    info_.hardware_parameters.end())
  {
    auto_enable_torque_on_start_ =
      info_.hardware_parameters.at("auto_enable_torque_on_start") == "true";
  }

  const auto startup_delay = info_.hardware_parameters.find("startup_torque_enable_delay_ms");
  if (startup_delay != info_.hardware_parameters.end()) {
    startup_torque_enable_delay_ms_ = std::stoi(startup_delay->second);
  }

  if (info_.hardware_parameters.find("restrict_critical_write_service") !=
    info_.hardware_parameters.end())
  {
    restrict_critical_write_service_ =
      info_.hardware_parameters.at("restrict_critical_write_service") == "true";
  }

  if (gravity_current_budget_) {restrict_critical_write_service_ = true;}

  if (info_.hardware_parameters.find("torque_off_diagnostic_mode") !=
    info_.hardware_parameters.end())
  {
    const std::string & diagnostic_value =
      info_.hardware_parameters.at("torque_off_diagnostic_mode");
    if (!ParseBooleanHardwareParameter(diagnostic_value, torque_off_diagnostic_mode_)) {
      RCLCPP_ERROR(
        logger_,
        "Invalid torque_off_diagnostic_mode '%s'; refusing hardware initialization",
        diagnostic_value.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  if (torque_off_diagnostic_mode_) {
    // These assignments intentionally override any contradictory profile
    // values.  The diagnostic invariant is a driver property, not a launch
    // convention that another ROS client can undo later.
    auto_enable_torque_on_start_ = false;
    restrict_critical_write_service_ = true;
    RCLCPP_WARN(
      logger_,
      "TORQUE-OFF DIAGNOSTIC MODE: automatic torque enable and all register-write/reboot "
      "services are inhibited");
  }

  RCLCPP_INFO(
    logger_, "Automatic torque enable on hardware start: %s",
    auto_enable_torque_on_start_ ? "true" : "false");

  // Add new parameter for torque initialization
  bool disable_torque_at_init = false;
  if (info_.hardware_parameters.find("disable_torque_at_init") != info_.hardware_parameters.end()) {
    disable_torque_at_init = info_.hardware_parameters.at("disable_torque_at_init") == "true";
    if (disable_torque_at_init) {
      RCLCPP_INFO(
        logger_,
        "Torque will be disabled during initialization if it is enabled at initialization.");
    }
  } else {
    RCLCPP_INFO(
      logger_,
      "If there is a torque enabled Dynamixel, the program will be terminated. Set "
      "'disable_torque_at_init' parameter to 'true' to disable torque at initialization.");
  }
  if (torque_off_diagnostic_mode_) {
    disable_torque_at_init = true;
    RCLCPP_WARN(
      logger_,
      "Torque-off diagnostic invariant armed: initialization will force Torque Enable=0");
  }

  RCLCPP_INFO_STREAM(
    logger_,
    "port_name " << port_name_.c_str() << " / baudrate " << baud_rate_.c_str());

  if (info_.hardware_parameters.find("dynamixel_model_folder") == info_.hardware_parameters.end()) {
    RCLCPP_ERROR_STREAM(
      logger_,
      "Required parameter 'dynamixel_model_folder' not found in hardware parameters");
    return hardware_interface::CallbackReturn::ERROR;
  }
  std::string dxl_model_folder = info_.hardware_parameters["dynamixel_model_folder"];
  dxl_comm_ = std::unique_ptr<Dynamixel>(
    new Dynamixel(
      (ament_index_cpp::get_package_share_directory("dynamixel_hardware_interface") +
      dxl_model_folder).c_str()));
  dxl_comm_->SetReadTransportMode(read_transport_mode);

  RCLCPP_INFO_STREAM(logger_, "$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$");
  RCLCPP_INFO_STREAM(logger_, "$$$$$ Init Dxl Comm Port");

  if (info_.hardware_parameters.find("use_revolute_to_prismatic_gripper") !=
    info_.hardware_parameters.end())
  {
    use_revolute_to_prismatic_ =
      std::stoi(info_.hardware_parameters.at("use_revolute_to_prismatic_gripper")) != 0;
  }

  if (use_revolute_to_prismatic_) {
    RCLCPP_INFO(logger_, "Revolute to Prismatic gripper conversion enabled.");
    initRevoluteToPrismaticParam();
  }

  if (info_.hardware_parameters.find("use_fast_read_protocol") !=
    info_.hardware_parameters.end())
  {
    const bool use_fast =
      std::stoi(info_.hardware_parameters.at("use_fast_read_protocol")) != 0;
    dxl_comm_->SetUseFastReadProtocol(use_fast);
    RCLCPP_INFO(
      logger_, "use_fast_read_protocol = %s%s", use_fast ? "true" : "false",
      use_fast ? "" : " (plain SyncRead from start)");
  }
  for (const hardware_interface::ComponentInfo & gpio : info_.gpios) {
    if (gpio.parameters.find("ID") == gpio.parameters.end()) {
      RCLCPP_ERROR_STREAM(logger_, "ID is not found in gpio parameters");
      exit(-1);
    }
    if (gpio.parameters.find("type") == gpio.parameters.end()) {
      RCLCPP_ERROR_STREAM(logger_, "type is not found in gpio parameters");
      exit(-1);
    }

    uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
    uint8_t comm_id = (gpio.parameters.find("comm_id") != gpio.parameters.end()) ?
      static_cast<uint8_t>(stoi(gpio.parameters.at("comm_id"))) : id;
    const std::string & type = gpio.parameters.at("type");

    if (type == "dxl") {
      dxl_comm_id_id_.emplace_back(comm_id, id);
    } else if (type == "sensor") {
      sensor_comm_id_id_.emplace_back(comm_id, id);
    } else if (type == "controller") {
      controller_comm_id_id_.emplace_back(comm_id, id);
    } else if (type == "virtual_dxl") {
      dxl_comm_->ReadDxlModelFile(
        comm_id, id,
        static_cast<uint16_t>(stoi(gpio.parameters.at("model_num"))));
      virtual_dxl_comm_id_id_.emplace_back(comm_id, id);
    } else if (type == "virtual_sensor") {
      dxl_comm_->ReadDxlModelFile(
        comm_id, id,
        static_cast<uint16_t>(stoi(gpio.parameters.at("model_num"))));
    } else {
      RCLCPP_ERROR_STREAM(logger_, "Invalid DXL / Sensor type");
      exit(-1);
    }
  }

  if (dxl_comm_->SetupPort(port_name_, baud_rate_) != DxlError::OK) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  std::vector<uint8_t> reboot_dxl;
  for (const hardware_interface::ComponentInfo & gpio : info_.gpios) {
    if (gpio.parameters.find("Reboot") != gpio.parameters.end() &&
      std::stoi(gpio.parameters.at("Reboot")) != 0)
    {
      reboot_dxl.push_back(static_cast<uint8_t>(stoi(gpio.parameters.at("ID"))));
    }
  }
  for (uint8_t id : reboot_dxl) {
    for (int attempt = 0; attempt < 5; ++attempt) {
      if (dxl_comm_->Reboot(id) == DxlError::OK) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(250));
    }
  }

  torque_enabled_comm_id_id_.clear();
  bus_watchdog_configs_.clear();
  for (const hardware_interface::ComponentInfo & gpio : info_.gpios) {
    uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
    uint8_t comm_id = (gpio.parameters.find("comm_id") != gpio.parameters.end()) ?
      static_cast<uint8_t>(stoi(gpio.parameters.at("comm_id"))) : id;
    const std::string & type = gpio.parameters.at("type");

    bool requires_ping = (type == "controller" || type == "dxl" || type == "sensor");
    if (requires_ping) {
      bool success = false;
      for (int attempt = 0; attempt < consecutive_failure_shutdown_threshold_; ++attempt) {
        if (dxl_comm_->InitDxlComm(comm_id, id) == DxlError::OK) {
          success = true;
          break;
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));
      }
      if (!success) {
        RCLCPP_ERROR_STREAM(
          logger_,
          "[comm_id:" << static_cast<int>(comm_id) <<
            "][ID:" << static_cast<int>(id) <<
            "] Cannot connect communication port! :(");
        return hardware_interface::CallbackReturn::ERROR;
      }
    }

    if (type == "dxl" || type == "virtual_dxl") {
      std::vector<std::pair<uint8_t, uint8_t>> single_pair = {{comm_id, id}};
      if (dxl_comm_->InitTorqueStates(single_pair, disable_torque_at_init) != DxlError::OK) {
        RCLCPP_ERROR_STREAM(
          logger_,
          "[comm_id:" << static_cast<int>(comm_id) <<
            "][ID:" << static_cast<int>(id) << "] Error: InitTorqueStates");
        return hardware_interface::CallbackReturn::ERROR;
      }
    }

    if (!InitItem(gpio)) {
      RCLCPP_ERROR_STREAM(
        logger_,
        "[comm_id:" << static_cast<int>(comm_id) <<
          "][ID:" << static_cast<int>(id) << "] Error: InitItem");
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  if (gravity_current_budget_ && gravity_current_limits_.size() != 6) {
    RCLCPP_ERROR(logger_, "Gravity budget requires all six verified arm motors");
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (!InitDxlReadItems()) {
    RCLCPP_ERROR_STREAM(logger_, "Error: InitDxlReadItems");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (!InitDxlWriteItems()) {
    RCLCPP_ERROR_STREAM(logger_, "Error: InitDxlWriteItems");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (num_of_transmissions_ != hdl_trans_commands_.size() ||
    num_of_transmissions_ != hdl_trans_states_.size())
  {
    RCLCPP_ERROR_STREAM(
      logger_, "Error: number of transmission " << num_of_transmissions_ << ", " <<
        hdl_trans_commands_.size() << ", " << hdl_trans_states_.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  dxl_status_ = DXL_OK;

  hdl_joint_states_.clear();
  for (const hardware_interface::ComponentInfo & joint : info_.joints) {
    HandlerVarType temp_state;
    temp_state.name = joint.name;

    for (auto it : joint.state_interfaces) {
      if (hardware_interface::HW_IF_POSITION != it.name &&
        hardware_interface::HW_IF_VELOCITY != it.name &&
        hardware_interface::HW_IF_ACCELERATION != it.name &&
        hardware_interface::HW_IF_EFFORT != it.name &&
        HW_IF_HARDWARE_STATE != it.name &&
        HW_IF_TORQUE_ENABLE != it.name)
      {
        RCLCPP_ERROR_STREAM(
          logger_, "Error: invalid joint state interface " << it.name);
        return hardware_interface::CallbackReturn::ERROR;
      }
      temp_state.interface_name_vec.push_back(it.name);
      temp_state.value_ptr_vec.push_back(std::make_shared<double>(0.0));
    }
    hdl_joint_states_.push_back(temp_state);
  }

  hdl_joint_commands_.clear();
  for (const hardware_interface::ComponentInfo & joint : info_.joints) {
    HandlerVarType temp_cmd;
    temp_cmd.name = joint.name;

    for (auto it : joint.command_interfaces) {
      if (hardware_interface::HW_IF_POSITION != it.name &&
        hardware_interface::HW_IF_VELOCITY != it.name &&
        hardware_interface::HW_IF_ACCELERATION != it.name &&
        hardware_interface::HW_IF_EFFORT != it.name &&
        HW_IF_POSITION_OFFSET != it.name)
      {
        RCLCPP_ERROR_STREAM(
          logger_, "Error: invalid joint command interface " << it.name);
        return hardware_interface::CallbackReturn::ERROR;
      }
      temp_cmd.interface_name_vec.push_back(it.name);
      temp_cmd.value_ptr_vec.push_back(std::make_shared<double>(0.0));
    }
    hdl_joint_commands_.push_back(temp_cmd);
  }

  if (num_of_joints_ != hdl_joint_commands_.size() ||
    num_of_joints_ != hdl_joint_states_.size())
  {
    RCLCPP_ERROR_STREAM(
      logger_, "Error: number of joints " << num_of_joints_ << ", " <<
        hdl_joint_commands_.size() << ", " << hdl_joint_commands_.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  hdl_sensor_states_.clear();
  for (const hardware_interface::ComponentInfo & sensor : info_.sensors) {
    HandlerVarType temp_state;
    temp_state.name = sensor.name;

    for (auto it : sensor.state_interfaces) {
      temp_state.interface_name_vec.push_back(it.name);
      temp_state.value_ptr_vec.push_back(std::make_shared<double>(0.0));
    }
    hdl_sensor_states_.push_back(temp_state);
  }

  std::string str_dxl_state_pub_name = "dynamixel_hardware_interface/dxl_state";
  if (info_.hardware_parameters.find("dynamixel_state_pub_msg_name") !=
    info_.hardware_parameters.end())
  {
    str_dxl_state_pub_name = info_.hardware_parameters["dynamixel_state_pub_msg_name"];
  }
  dxl_state_pub_ = this->create_publisher<DynamixelStateMsg>(
    str_dxl_state_pub_name, rclcpp::SystemDefaultsQoS());
  dxl_state_pub_uni_ptr_ = std::make_unique<StatePublisher>(dxl_state_pub_);

  size_t num_of_pub_data = hdl_trans_states_.size();
  dxl_state_pub_uni_ptr_->lock();
  dxl_state_pub_uni_ptr_->msg_.id.resize(num_of_pub_data);
  dxl_state_pub_uni_ptr_->msg_.dxl_hw_state.resize(num_of_pub_data);
  dxl_state_pub_uni_ptr_->msg_.torque_state.resize(num_of_pub_data);
  dxl_state_pub_uni_ptr_->unlock();

  std::string bus_health_topic = "dynamixel_hardware_interface/health";
  if (info_.hardware_parameters.find("dynamixel_health_topic") !=
    info_.hardware_parameters.end())
  {
    bus_health_topic = info_.hardware_parameters["dynamixel_health_topic"];
  }
  if (info_.hardware_parameters.find("dynamixel_health_status_name") !=
    info_.hardware_parameters.end())
  {
    bus_health_status_name_ = info_.hardware_parameters["dynamixel_health_status_name"];
  }
  bus_health_instance_id_ = std::to_string(this->now().nanoseconds());
  const auto bus_health_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  bus_health_pub_ = this->create_publisher<BusHealthMsg>(bus_health_topic, bus_health_qos);
  bus_health_pub_uni_ptr_ = std::make_unique<BusHealthPublisher>(bus_health_pub_);
  bus_health_pub_uni_ptr_->lock();
  bus_health_pub_uni_ptr_->msg_.status.resize(1);
  auto & health_status = bus_health_pub_uni_ptr_->msg_.status.front();
  health_status.name = bus_health_status_name_;
  health_status.hardware_id = port_name_;
  health_status.values.resize(kHealthValueCount);
  health_status.values[kHealthSchemaVersion].key = "schema_version";
  health_status.values[kHealthDriverInstanceId].key = "driver_instance_id";
  health_status.values[kHealthReadFailureCount].key = "read_failure_count";
  health_status.values[kHealthWriteFailureCount].key = "write_failure_count";
  health_status.values[kHealthConsecutiveReadFailures].key =
    "consecutive_read_failures";
  health_status.values[kHealthConsecutiveWriteFailures].key =
    "consecutive_write_failures";
  health_status.values[kHealthCurrentReadError].key = "current_read_error";
  health_status.values[kHealthCurrentWriteError].key = "current_write_error";
  health_status.values[kHealthLastCommError].key = "last_comm_error";
  health_status.values[kHealthLastFailureStampNs].key = "last_failure_stamp_ns";
  health_status.values[kHealthFailSafeTriggered].key = "fail_safe_triggered";
  health_status.values[kHealthTorqueAllEnabled].key = "torque_all_enabled";
  health_status.values[kHealthHardwareErrorMask].key = "hardware_error_mask";
  health_status.values[kHealthTorqueAllDisabled].key = "torque_all_disabled";
  health_status.values[kHealthTorqueEnableInhibited].key = "torque_enable_inhibited";
  health_status.values[kHealthHardwareErrorExpectedCount].key =
    "hardware_error_expected_count";
  health_status.values[kHealthHardwareErrorMonitoredCount].key =
    "hardware_error_monitored_count";
  health_status.values[kHealthHardwareErrorMonitoringComplete].key =
    "hardware_error_monitoring_complete";
  health_status.values[kHealthInputVoltageExpectedCount].key =
    "input_voltage_expected_count";
  health_status.values[kHealthInputVoltageMonitoredCount].key =
    "input_voltage_monitored_count";
  health_status.values[kHealthInputVoltageMonitoringComplete].key =
    "input_voltage_monitoring_complete";
  health_status.values[kHealthInputVoltageMinV].key = "input_voltage_min_v";
  health_status.values[kHealthInputVoltageMinId].key = "input_voltage_min_id";
  bus_health_pub_uni_ptr_->unlock();

  using namespace std::placeholders;

  // Get Dynamixel data service
  std::string str_get_dxl_data_srv_name = "dynamixel_hardware_interface/get_dxl_data";
  if (info_.hardware_parameters.find("get_dynamixel_data_srv_name") !=
    info_.hardware_parameters.end())
  {
    str_get_dxl_data_srv_name = info_.hardware_parameters["get_dynamixel_data_srv_name"];
  }
  get_dxl_data_srv_ = create_service<dynamixel_interfaces::srv::GetDataFromDxl>(
    str_get_dxl_data_srv_name,
    std::bind(&DynamixelHardware::get_dxl_data_srv_callback, this, _1, _2));

  // Set Dynamixel data service
  std::string str_set_dxl_data_srv_name = "dynamixel_hardware_interface/set_dxl_data";
  if (info_.hardware_parameters.find("set_dynamixel_data_srv_name") !=
    info_.hardware_parameters.end())
  {
    str_set_dxl_data_srv_name = info_.hardware_parameters["set_dynamixel_data_srv_name"];
  }
  set_dxl_data_srv_ = create_service<dynamixel_interfaces::srv::SetDataToDxl>(
    str_set_dxl_data_srv_name,
    std::bind(&DynamixelHardware::set_dxl_data_srv_callback, this, _1, _2));

  // Reboot Dynamixel service
  std::string str_reboot_dxl_srv_name = "dynamixel_hardware_interface/reboot_dxl";
  if (info_.hardware_parameters.find("reboot_dxl_srv_name") != info_.hardware_parameters.end()) {
    str_reboot_dxl_srv_name = info_.hardware_parameters["reboot_dxl_srv_name"];
  }
  reboot_dxl_srv_ = create_service<dynamixel_interfaces::srv::RebootDxl>(
    str_reboot_dxl_srv_name,
    std::bind(&DynamixelHardware::reboot_dxl_srv_callback, this, _1, _2));

  // Set Dynamixel torque service
  std::string str_set_dxl_torque_srv_name = "dynamixel_hardware_interface/set_dxl_torque";
  if (info_.hardware_parameters.find("set_dxl_torque_srv_name") !=
    info_.hardware_parameters.end())
  {
    str_set_dxl_torque_srv_name = info_.hardware_parameters["set_dxl_torque_srv_name"];
  }
  set_dxl_torque_srv_ = create_service<std_srvs::srv::SetBool>(
    str_set_dxl_torque_srv_name,
    std::bind(&DynamixelHardware::set_dxl_torque_srv_callback, this, _1, _2));

  return hardware_interface::CallbackReturn::SUCCESS;
}  // NOLINT(readability/fn_size): keep the existing hardware initialization sequence intact.

std::vector<hardware_interface::StateInterface>
DynamixelHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (auto & entry : gravity_current_limits_) {
    state_interfaces.emplace_back(entry.first, "stored_current_limit", &entry.second);
  }
  if (gravity_current_budget_) {
    state_interfaces.emplace_back("gravity_budget", "read_ok", &gravity_budget_read_ok_);
  }

  try {
    for (auto it : hdl_trans_states_) {
      for (size_t i = 0; i < it.value_ptr_vec.size(); i++) {
        if (i >= it.interface_name_vec.size()) {
          RCLCPP_ERROR_STREAM(
            logger_,
            "Interface name vector size mismatch for " << it.name <<
              ". Expected size: " << it.value_ptr_vec.size() <<
              ", Actual size: " << it.interface_name_vec.size());
          continue;
        }
        state_interfaces.emplace_back(
          hardware_interface::StateInterface(
            it.name, it.interface_name_vec.at(i), it.value_ptr_vec.at(i).get()));
      }
    }
    for (auto it : hdl_joint_states_) {
      for (size_t i = 0; i < it.value_ptr_vec.size(); i++) {
        if (i >= it.interface_name_vec.size()) {
          RCLCPP_ERROR_STREAM(
            logger_, "Interface name vector size mismatch for joint " << it.name <<
              ". Expected size: " << it.value_ptr_vec.size() <<
              ", Actual size: " << it.interface_name_vec.size());
          continue;
        }
        state_interfaces.emplace_back(
          hardware_interface::StateInterface(
            it.name, it.interface_name_vec.at(i), it.value_ptr_vec.at(i).get()));
      }
    }
    for (auto it : hdl_sensor_states_) {
      for (size_t i = 0; i < it.value_ptr_vec.size(); i++) {
        if (i >= it.interface_name_vec.size()) {
          RCLCPP_ERROR_STREAM(
            logger_, "Interface name vector size mismatch for sensor " << it.name <<
              ". Expected size: " << it.value_ptr_vec.size() <<
              ", Actual size: " << it.interface_name_vec.size());
          continue;
        }
        state_interfaces.emplace_back(
          hardware_interface::StateInterface(
            it.name, it.interface_name_vec.at(i), it.value_ptr_vec.at(i).get()));
      }
    }
    for (auto it : hdl_gpio_controller_states_) {
      for (size_t i = 0; i < it.value_ptr_vec.size(); i++) {
        if (i >= it.interface_name_vec.size()) {
          RCLCPP_ERROR_STREAM(
            logger_, "Interface name vector size mismatch for gpio controller " << it.name <<
              ". Expected size: " << it.value_ptr_vec.size() <<
              ", Actual size: " << it.interface_name_vec.size());
          continue;
        }
        state_interfaces.emplace_back(
          hardware_interface::StateInterface(
            it.name, it.interface_name_vec.at(i), it.value_ptr_vec.at(i).get()));
      }
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(logger_, "Error in export_state_interfaces: " << e.what());
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
DynamixelHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  try {
    for (auto it : hdl_trans_commands_) {
      for (size_t i = 0; i < it.value_ptr_vec.size(); i++) {
        if (i >= it.interface_name_vec.size()) {
          RCLCPP_ERROR_STREAM(
            logger_, "Interface name vector size mismatch for " << it.name <<
              ". Expected size: " << it.value_ptr_vec.size() <<
              ", Actual size: " << it.interface_name_vec.size());
          continue;
        }
        command_interfaces.emplace_back(
          hardware_interface::CommandInterface(
            it.name, it.interface_name_vec.at(i), it.value_ptr_vec.at(i).get()));
      }
    }
    for (auto it : hdl_joint_commands_) {
      for (size_t i = 0; i < it.value_ptr_vec.size(); i++) {
        if (i >= it.interface_name_vec.size()) {
          RCLCPP_ERROR_STREAM(
            logger_, "Interface name vector size mismatch for joint " << it.name <<
              ". Expected size: " << it.value_ptr_vec.size() <<
              ", Actual size: " << it.interface_name_vec.size());
          continue;
        }
        command_interfaces.emplace_back(
          hardware_interface::CommandInterface(
            it.name, it.interface_name_vec.at(i), it.value_ptr_vec.at(i).get()));
      }
    }
    for (auto it : hdl_gpio_controller_commands_) {
      for (size_t i = 0; i < it.value_ptr_vec.size(); i++) {
        if (i >= it.interface_name_vec.size()) {
          RCLCPP_ERROR_STREAM(
            logger_, "Interface name vector size mismatch for gpio controller " <<
              it.name << ". Expected size: " << it.value_ptr_vec.size() <<
              ", Actual size: " << it.interface_name_vec.size());
          continue;
        }
        command_interfaces.emplace_back(
          hardware_interface::CommandInterface(
            it.name, it.interface_name_vec.at(i), it.value_ptr_vec.at(i).get()));
      }
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(logger_, "Error in export_command_interfaces: " << e.what());
  }

  return command_interfaces;
}

hardware_interface::CallbackReturn DynamixelHardware::on_activate(
  [[maybe_unused]] const rclcpp_lifecycle::State & previous_state)
{
  return start();
}

hardware_interface::CallbackReturn DynamixelHardware::on_deactivate(
  [[maybe_unused]] const rclcpp_lifecycle::State & previous_state)
{
  // Do not let an offset outlive the controller that produced it: the next
  // activation would silently fold it into the very first motor command.
  ZeroPositionOffsets();
  return stop();
}

hardware_interface::CallbackReturn DynamixelHardware::start()
{
  rclcpp::Time start_time = this->now();
  rclcpp::Duration error_duration(0, 0);
  while (true) {
    dxl_comm_err_ = CheckError(dxl_comm_->ReadMultiDxlData(read_packet_timeout_ms_));
    if (dxl_comm_err_ == DxlError::OK) {
      bus_health_.RecordReadSuccess();
      break;
    }
    bus_health_.RecordReadFailure(
      static_cast<std::int32_t>(dxl_comm_err_), this->now().nanoseconds());
    PublishBusHealth(true, "Dynamixel startup read failure");
    error_duration = this->now() - start_time;
    if (error_duration.seconds() * 1000 >= err_timeout_ms_) {
      RCLCPP_ERROR_STREAM(
        logger_,
        "Dynamixel Start Fail (Timeout: " << error_duration.seconds() * 1000 << "ms/" <<
          err_timeout_ms_ << "ms): " << Dynamixel::DxlErrorToString(dxl_comm_err_));
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  CalcTransmissionToJoint();

  torque_state_feedback_valid_ = RefreshTorqueStateFromFeedback();
  if (!EnforceTorqueOffDiagnosticMode("hardware activation")) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  SyncJointCommandWithStates();

  CalcJointToTransmission();

  const DxlError initial_write_result = dxl_comm_->WriteMultiDxlData();
  if (initial_write_result != DxlError::OK) {
    bus_health_.RecordWriteFailure(
      static_cast<std::int32_t>(initial_write_result), this->now().nanoseconds());
    PublishBusHealth(true, "Dynamixel startup write failure");
    RCLCPP_ERROR(logger_, "Failed to write initial Dynamixel command values");
    return hardware_interface::CallbackReturn::ERROR;
  }
  bus_health_.RecordWriteSuccess();

  // Arm the actuator watchdog only after read/write handlers and the initial
  // command packet are valid. Enabling it during on_init can expire while the
  // remaining servos are still being configured.
  if (!SetConfiguredBusWatchdogs(true)) {
    RCLCPP_ERROR(logger_, "Failed to enable configured Dynamixel Bus Watchdogs");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (!auto_enable_torque_on_start_) {
    dxl_torque_state_ = dxl_comm_->GetDxlTorqueState();
    dxl_torque_status_ = TORQUE_DISABLED;
    if (torque_off_diagnostic_mode_) {
      RCLCPP_WARN(
        logger_, "Dynamixel torque is locked OFF for the lifetime of this diagnostic process");
    } else {
      RCLCPP_WARN(
        logger_,
        "Leaving Dynamixel torque disabled on start; explicitly arm only after the effort "
        "controller is active and commanding zero current");
    }
  } else if (torque_enabled_comm_id_id_.size() > 0) {
    RCLCPP_INFO_STREAM(logger_, "Enabling torque for Dynamixels");
    bool enabled = false;
    if (startup_torque_enable_delay_ms_ > 0) {
      enabled = true;
      for (const auto & device : torque_enabled_comm_id_id_) {
        if (&device != &torque_enabled_comm_id_id_.front()) {
          std::this_thread::sleep_for(
            std::chrono::milliseconds(startup_torque_enable_delay_ms_));
          // Refresh the bus watchdog using the seeded hold positions before enabling the next motor.
          if (dxl_comm_->WriteMultiDxlData() != DxlError::OK) {
            enabled = false;
            break;
          }
        }
        if (dxl_comm_->DynamixelEnable({device}) != DxlError::OK) {
          enabled = false;
          break;
        }
      }
    } else {
      for (int i = 0; i < 10; i++) {
        if (dxl_comm_->DynamixelEnable(torque_enabled_comm_id_id_) == DxlError::OK) {
          enabled = true;
          break;
        }
        RCLCPP_ERROR_STREAM(logger_, "Failed to enable torque for Dynamixels, retry...");
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
    if (!enabled) {
      (void)dxl_comm_->DynamixelDisable(torque_enabled_comm_id_id_);
      dxl_torque_state_ = dxl_comm_->GetDxlTorqueState();
      dxl_torque_status_ = TORQUE_DISABLED;
      RCLCPP_ERROR(logger_, "Failed to complete Dynamixel startup torque enable");
      return hardware_interface::CallbackReturn::ERROR;
    }
    dxl_torque_state_ = dxl_comm_->GetDxlTorqueState();
    dxl_torque_status_ = TORQUE_ENABLED;
  }

  RCLCPP_INFO_STREAM(logger_, "Dynamixel Hardware Start!");
  PublishBusHealth(true, "Dynamixel hardware started");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DynamixelHardware::stop()
{
  if (dxl_comm_) {
    const DxlError physical_result = dxl_comm_->DynamixelDisable(dxl_comm_id_id_);
    const DxlError virtual_result = dxl_comm_->DynamixelDisable(virtual_dxl_comm_id_id_);
    const bool watchdog_result = SetConfiguredBusWatchdogs(false);
    dxl_torque_state_ = dxl_comm_->GetDxlTorqueState();
    dxl_torque_status_ = TORQUE_DISABLED;
    PublishBusHealth(true, "Dynamixel hardware stopped");
    if (physical_result != DxlError::OK || virtual_result != DxlError::OK || !watchdog_result) {
      RCLCPP_ERROR_STREAM(
        logger_, "Failed to confirm torque disable/watchdog clear while stopping hardware");
      return hardware_interface::CallbackReturn::ERROR;
    }
  } else {
    RCLCPP_ERROR_STREAM(logger_, "Dynamixel Hardware Stop Fail : dxl_comm_ is nullptr");
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO_STREAM(logger_, "Dynamixel Hardware Stop!");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type DynamixelHardware::read(
  [[maybe_unused]] const rclcpp::Time & time, const rclcpp::Duration & period)
{
  gravity_budget_read_ok_ = 0.0;
  if (dxl_status_ == REBOOTING) {
    RCLCPP_ERROR_STREAM(logger_, "Dynamixel Read Fail : REBOOTING");
    return hardware_interface::return_type::ERROR;
  } else if (dxl_status_ == DXL_OK || dxl_status_ == COMM_ERROR || dxl_status_ == HW_ERROR) {
    // Packet response time is independent of scheduler delay. Keep this
    // deadline fixed and bounded rather than deriving it from `period`, which
    // could be arbitrarily large after a host stall. Fail-safe accounting
    // below still uses the real control period.
    dxl_comm_err_ = CheckError(dxl_comm_->ReadMultiDxlData(read_packet_timeout_ms_));
    if (dxl_comm_err_ == DxlError::DXL_HARDWARE_ERROR) {
      bus_health_.RecordReadFailure(
        static_cast<std::int32_t>(dxl_comm_err_), this->now().nanoseconds());
      (void)dxl_comm_->DynamixelDisable(torque_enabled_comm_id_id_);
      dxl_torque_state_ = dxl_comm_->GetDxlTorqueState();
      dxl_torque_status_ = TORQUE_DISABLED;
      fail_safe_triggered_ = true;
      bus_health_.fail_safe_triggered = true;
      PublishBusHealth(true, "Dynamixel hardware fault detected");
      RCLCPP_FATAL(
        logger_, "Dynamixel hardware fault detected; torque-disable requested and control stopped");
      return hardware_interface::return_type::ERROR;
    }
    if (dxl_comm_err_ != DxlError::OK) {
      ++consecutive_read_failures_;
      if (torque_off_diagnostic_mode_) {
        // Never advertise a stale torque-off confirmation for a failed read.
        torque_state_feedback_valid_ = false;
      }
      bus_health_.RecordReadFailure(
        static_cast<std::int32_t>(dxl_comm_err_), this->now().nanoseconds());
      if (!is_read_in_error_) {
        is_read_in_error_ = true;
        read_error_duration_ = rclcpp::Duration(0, 0);
      }
      read_error_duration_ = read_error_duration_ + period;

      RCLCPP_ERROR_STREAM_THROTTLE(
        logger_, clock_, 5000,
        "Dynamixel Read Fail (Duration: " << read_error_duration_.seconds() * 1000 << "ms/" <<
          err_timeout_ms_ << "ms, consecutive attempts: " << consecutive_read_failures_ << "/" <<
          consecutive_failure_shutdown_threshold_ << ")");

      if (!fail_safe_triggered_ &&
        consecutive_read_failures_ >= consecutive_failure_shutdown_threshold_)
      {
        fail_safe_triggered_ = true;
        bus_health_.fail_safe_triggered = true;
        PublishBusHealth(true, "Dynamixel read fail-safe threshold reached");
        RCLCPP_FATAL(
          logger_,
          "Dynamixel communication failed %d consecutive times. Stopping the OM6DOF stack; "
          "manual restart is required.",
          consecutive_read_failures_);
        std::raise(SIGTERM);
        return hardware_interface::return_type::ERROR;
      }

      PublishBusHealth(true, "Dynamixel read failure");
      if (read_error_duration_.seconds() * 1000 >= err_timeout_ms_) {
        return hardware_interface::return_type::ERROR;
      }
      return hardware_interface::return_type::OK;
    }
    const bool read_recovered = bus_health_.consecutive_read_failures > 0;
    if (consecutive_read_failures_ > 0) {
      RCLCPP_INFO_STREAM_THROTTLE(
        logger_, clock_, 5000,
        "Dynamixel communication recovered after " << consecutive_read_failures_ <<
          " consecutive failures");
    }
    consecutive_read_failures_ = 0;
    bus_health_.RecordReadSuccess();
    is_read_in_error_ = false;
    read_error_duration_ = rclcpp::Duration(0, 0);
    if (read_recovered) {
      PublishBusHealth(true, "Dynamixel read communication recovered");
    }
  }

  CalcTransmissionToJoint();

  // Refresh the public torque status from the state values read this cycle.
  torque_state_feedback_valid_ = RefreshTorqueStateFromFeedback();
  if (dxl_torque_status_ != REQUESTED_TO_ENABLE &&
    dxl_torque_status_ != REQUESTED_TO_DISABLE)
  {
    bool all_enabled = !torque_enabled_comm_id_id_.empty();
    for (const auto & device : torque_enabled_comm_id_id_) {
      const auto state = dxl_torque_state_.find(device);
      all_enabled = all_enabled && state != dxl_torque_state_.end() && state->second;
    }
    dxl_torque_status_ = all_enabled ? TORQUE_ENABLED : TORQUE_DISABLED;
  }
  if (!EnforceTorqueOffDiagnosticMode("cyclic read")) {
    // A separately opened bus client or future regression must not be able to
    // leave this process alive after Torque Enable becomes ON or unreadable.
    std::raise(SIGTERM);
    return hardware_interface::return_type::ERROR;
  }

  for (auto sensor : hdl_gpio_sensor_states_) {
    ReadSensorData(sensor);
  }

  dxl_comm_->ReadItemBuf();

  size_t index = 0;
  if (dxl_state_pub_uni_ptr_ && dxl_state_pub_uni_ptr_->trylock()) {
    dxl_state_pub_uni_ptr_->msg_.header.stamp = this->now();
    dxl_state_pub_uni_ptr_->msg_.comm_state = dxl_comm_err_;
    for (auto it : hdl_trans_states_) {
      dxl_state_pub_uni_ptr_->msg_.id.at(index) = it.id;
      dxl_state_pub_uni_ptr_->msg_.dxl_hw_state.at(index) = dxl_hw_err_[it.id];
      auto ts_it = dxl_torque_state_.find({it.comm_id, it.id});
      bool ts = (ts_it != dxl_torque_state_.end()) ? ts_it->second : false;
      dxl_state_pub_uni_ptr_->msg_.torque_state.at(index) = ts;
      index++;
    }
    dxl_state_pub_uni_ptr_->unlockAndPublish();
  }
  PublishBusHealth(false, "OK");

  if (!fail_safe_triggered_ && dxl_status_ == DXL_OK &&
    consecutive_read_failures_ == 0 && consecutive_write_failures_ == 0 &&
    torque_state_feedback_valid_ && dxl_torque_status_ == TORQUE_ENABLED)
  {
    gravity_budget_read_ok_ = 1.0;
    gravity_budget_read_time_ = std::chrono::steady_clock::now();
  }

  if (rclcpp::ok()) {
    rclcpp::spin_some(this->get_node_base_interface());
  }
  return hardware_interface::return_type::OK;
}
hardware_interface::return_type DynamixelHardware::write(
  [[maybe_unused]] const rclcpp::Time & time, const rclcpp::Duration & period)
{
  const auto record_write_failure = [this, &period](DxlError error) {
      ++consecutive_write_failures_;
      bus_health_.RecordWriteFailure(
        static_cast<std::int32_t>(error), this->now().nanoseconds());
      is_write_in_error_ = true;
      write_error_duration_ = write_error_duration_ + period;
      RCLCPP_ERROR_STREAM_THROTTLE(
        logger_, clock_, 1000,
        "Dynamixel write failed (consecutive attempts: " << consecutive_write_failures_ << "/" <<
          consecutive_failure_shutdown_threshold_ << ")");

      if (consecutive_write_failures_ >= consecutive_failure_shutdown_threshold_) {
        if (!torque_enabled_comm_id_id_.empty()) {
          (void)dxl_comm_->DynamixelDisable(torque_enabled_comm_id_id_);
        }
        dxl_torque_state_ = dxl_comm_->GetDxlTorqueState();
        dxl_torque_status_ = TORQUE_DISABLED;
        fail_safe_triggered_ = true;
        bus_health_.fail_safe_triggered = true;
        PublishBusHealth(true, "Dynamixel write fail-safe threshold reached");
        RCLCPP_FATAL(
          logger_,
          "Dynamixel writes failed %d consecutive times; torque-disable requested and the "
          "hardware loop is stopping",
          consecutive_write_failures_);
        return hardware_interface::return_type::ERROR;
      }
      PublishBusHealth(true, "Dynamixel write failure");
      return hardware_interface::return_type::OK;
    };

  if (dxl_status_ == HW_ERROR) {
    (void)dxl_comm_->DynamixelDisable(torque_enabled_comm_id_id_);
    dxl_torque_state_ = dxl_comm_->GetDxlTorqueState();
    dxl_torque_status_ = TORQUE_DISABLED;
    PublishBusHealth(true, "write refused while Dynamixel hardware is faulted");
    RCLCPP_FATAL(logger_, "Refusing to write current while Dynamixel hardware is faulted");
    return hardware_interface::return_type::ERROR;
  }

  if (dxl_status_ == DXL_OK) {
    // A disable request always wins and is executed before any other bus write.
    if (dxl_torque_status_ == REQUESTED_TO_DISABLE) {
      const DxlError torque_result = ChangeDxlTorqueState();
      if (torque_result != DxlError::OK) {
        return record_write_failure(torque_result);
      }
    }

    bool commands_are_finite = true;
    bool effort_commands_are_zero = true;
    for (const auto & joint : hdl_joint_commands_) {
      for (size_t i = 0; i < joint.value_ptr_vec.size(); ++i) {
        const double value = *joint.value_ptr_vec.at(i);
        // The additive offset channel is exempt: ApplyPositionOffsets() already
        // treats a non-finite offset as zero, and a stray NaN from the operator
        // side must not be able to trip the torque-disable fail-safe.
        if (joint.interface_name_vec.at(i) == HW_IF_POSITION_OFFSET) {
          continue;
        }
        commands_are_finite = commands_are_finite && std::isfinite(value);
        if (joint.interface_name_vec.at(i) == hardware_interface::HW_IF_EFFORT) {
          effort_commands_are_zero = effort_commands_are_zero && std::abs(value) <= 1.0e-6;
        }
      }
    }
    if (!commands_are_finite) {
      (void)dxl_comm_->DynamixelDisable(torque_enabled_comm_id_id_);
      dxl_torque_state_ = dxl_comm_->GetDxlTorqueState();
      dxl_torque_status_ = TORQUE_DISABLED;
      PublishBusHealth(true, "non-finite joint command rejected");
      RCLCPP_FATAL(logger_, "Non-finite joint command rejected; torque-disable requested");
      return hardware_interface::return_type::ERROR;
    }

    if (dxl_torque_status_ == REQUESTED_TO_ENABLE && !effort_commands_are_zero) {
      (void)dxl_comm_->DynamixelDisable(torque_enabled_comm_id_id_);
      dxl_torque_state_ = dxl_comm_->GetDxlTorqueState();
      dxl_torque_status_ = TORQUE_DISABLED;
      PublishBusHealth(true, "unsafe torque-enable request rejected");
      RCLCPP_FATAL(
        logger_, "Torque enable rejected because the effort/current command is not zero");
      return hardware_interface::return_type::ERROR;
    }

    // position + position_offset, for the duration of this mapping only. The
    // controllers own those doubles and only touch them in update(), so the
    // summed value is never visible to them.
    const auto saved_positions = ApplyPositionOffsets();
    CalcJointToTransmission();
    RestorePositionOffsets(saved_positions);

    if (gravity_current_budget_) {
      const bool fresh = gravity_budget_read_ok_ == 1.0 &&
        std::chrono::duration<double>(
        std::chrono::steady_clock::now() -
        gravity_budget_read_time_).count() <= 0.1;
      for (auto & transmission : hdl_trans_commands_) {
        const auto ceiling = gravity_current_limits_.find(transmission.name);
        if (ceiling == gravity_current_limits_.end()) {continue;}
        for (size_t i = 0; i < transmission.interface_name_vec.size(); ++i) {
          if (transmission.interface_name_vec[i] != "Goal Current") {continue;}
          auto & value = *transmission.value_ptr_vec[i];
          value = bounded_mode5_current(value, ceiling->second, fresh);
        }
      }
    }

    const DxlError item_result = dxl_comm_->WriteItemBuf();
    const DxlError command_result = dxl_comm_->WriteMultiDxlData();
    if (item_result != DxlError::OK || command_result != DxlError::OK) {
      // Never honor a pending enable after the zero-current write failed.
      return record_write_failure(
        item_result != DxlError::OK ? item_result : command_result);
    }

    if (dxl_torque_status_ == REQUESTED_TO_ENABLE) {
      const DxlError torque_result = ChangeDxlTorqueState();
      if (torque_result != DxlError::OK) {
        return record_write_failure(torque_result);
      }
    }

    const bool write_recovered = bus_health_.consecutive_write_failures > 0;
    consecutive_write_failures_ = 0;
    bus_health_.RecordWriteSuccess();
    is_write_in_error_ = false;
    write_error_duration_ = rclcpp::Duration(0, 0);
    if (write_recovered) {
      PublishBusHealth(true, "Dynamixel write communication recovered");
    }

    return hardware_interface::return_type::OK;
  } else {
    write_error_duration_ = write_error_duration_ + period;

    RCLCPP_ERROR_STREAM_THROTTLE(
      logger_, clock_, 5000,
      "Dynamixel Write Fail (Duration: " << write_error_duration_.seconds() * 1000 << "ms/" <<
        err_timeout_ms_ << "ms)");

    if (write_error_duration_.seconds() * 1000 >= err_timeout_ms_) {
      return hardware_interface::return_type::ERROR;
    }
    return hardware_interface::return_type::OK;
  }
}

bool DynamixelHardware::RefreshTorqueStateFromFeedback()
{
  if (torque_enabled_comm_id_id_.empty()) {
    return false;
  }

  std::map<std::pair<uint8_t, uint8_t>, bool> feedback_seen;
  for (const auto & device : torque_enabled_comm_id_id_) {
    feedback_seen[device] = false;
  }

  for (const auto & transmission : hdl_trans_states_) {
    const auto item = std::find(
      transmission.interface_name_vec.begin(), transmission.interface_name_vec.end(),
      "Torque Enable");
    if (item == transmission.interface_name_vec.end()) {
      continue;
    }
    const auto device = std::make_pair(transmission.comm_id, transmission.id);
    const auto expected = feedback_seen.find(device);
    if (expected == feedback_seen.end()) {
      continue;
    }
    const size_t index = std::distance(transmission.interface_name_vec.begin(), item);
    const double value = *transmission.value_ptr_vec.at(index);
    if (!std::isfinite(value)) {
      dxl_torque_state_[device] = false;
      continue;
    }
    dxl_torque_state_[device] = value > 0.5;
    expected->second = true;
  }

  return std::all_of(
    feedback_seen.begin(), feedback_seen.end(),
    [](const auto & entry) {return entry.second;});
}

bool DynamixelHardware::AllActuatorTorqueEnabled() const
{
  bool all_enabled = !torque_enabled_comm_id_id_.empty();
  for (const auto & device : torque_enabled_comm_id_id_) {
    const auto state = dxl_torque_state_.find(device);
    all_enabled = all_enabled && state != dxl_torque_state_.end() && state->second;
  }
  return all_enabled;
}

bool DynamixelHardware::AllActuatorTorqueDisabled() const
{
  if (!torque_state_feedback_valid_ || torque_enabled_comm_id_id_.empty()) {
    return false;
  }
  for (const auto & device : torque_enabled_comm_id_id_) {
    const auto state = dxl_torque_state_.find(device);
    if (state == dxl_torque_state_.end() || state->second) {
      return false;
    }
  }
  return true;
}

bool DynamixelHardware::EnforceTorqueOffDiagnosticMode(const char * context)
{
  if (!torque_off_diagnostic_mode_ || AllActuatorTorqueDisabled()) {
    return true;
  }

  const bool feedback_was_valid = torque_state_feedback_valid_;
  // Torque feedback is either ON or unknown.  Request Torque Enable=0 for
  // every physical actuator, latch the failure, and make the caller stop the
  // hardware component.  This action can only remove actuator torque.
  const DxlError disable_result = dxl_comm_->DynamixelDisable(dxl_comm_id_id_);
  dxl_torque_state_ = dxl_comm_->GetDxlTorqueState();
  torque_state_feedback_valid_ = disable_result == DxlError::OK;
  dxl_torque_status_ = TORQUE_DISABLED;
  fail_safe_triggered_ = true;
  bus_health_.fail_safe_triggered = true;
  PublishBusHealth(true, "torque-off diagnostic invariant violated");
  RCLCPP_FATAL(
    logger_,
    "Torque-off diagnostic invariant violated during %s (feedback %s, disable request %s); "
    "the hardware loop is stopping",
    context,
    feedback_was_valid ? "reported torque ON" : "was unknown",
    disable_result == DxlError::OK ? "succeeded" : "failed");
  return false;
}

std::uint32_t DynamixelHardware::AggregateHardwareError() const
{
  return AggregateHardwareErrorStatus(dxl_hw_err_);
}

void DynamixelHardware::PublishBusHealth(bool force, const std::string & event)
{
  if (!rclcpp::ok() || !bus_health_pub_uni_ptr_) {
    return;
  }

  const auto steady_now = std::chrono::steady_clock::now();
  if (!force && last_bus_health_publish_.time_since_epoch().count() != 0 &&
    steady_now - last_bus_health_publish_ < kHealthPublishPeriod)
  {
    return;
  }
  if (!bus_health_pub_uni_ptr_->trylock()) {
    return;
  }

  const bool torque_all_enabled = AllActuatorTorqueEnabled();
  const bool torque_all_disabled = AllActuatorTorqueDisabled();
  const bool torque_state_expected = torque_off_diagnostic_mode_ ?
    torque_all_disabled : torque_all_enabled;
  const std::size_t hardware_error_expected_count = dxl_comm_id_id_.size();
  const std::size_t hardware_error_monitored_count =
    HardwareErrorMonitoredCount(dxl_comm_id_id_, dxl_hw_err_);
  const bool hardware_error_monitoring_complete =
    HardwareErrorMonitoringComplete(dxl_comm_id_id_, dxl_hw_err_);
  const std::uint32_t hardware_error_mask = AggregateHardwareError();

  std::map<std::uint8_t, double> input_voltages;
  for (const auto & transmission : hdl_trans_states_) {
    const auto item = std::find(
      transmission.interface_name_vec.begin(), transmission.interface_name_vec.end(),
      "Present Input Voltage");
    if (item == transmission.interface_name_vec.end()) {
      continue;
    }
    const size_t index = std::distance(transmission.interface_name_vec.begin(), item);
    input_voltages[transmission.id] = *transmission.value_ptr_vec.at(index);
  }
  const InputVoltageSummary input_voltage =
    SummarizeInputVoltages(dxl_comm_id_id_, input_voltages);

  const bool healthy = bus_health_.CommunicationHealthy() && torque_state_expected &&
    hardware_error_monitoring_complete && hardware_error_mask == 0 &&
    input_voltage.monitoring_complete;
  auto & message = bus_health_pub_uni_ptr_->msg_;
  message.header.stamp = this->now();
  auto & status = message.status.front();
  status.level = healthy ? diagnostic_msgs::msg::DiagnosticStatus::OK :
    diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  if (healthy) {
    status.message = torque_off_diagnostic_mode_ ?
      "OK (torque-off diagnostic mode)" : "OK";
  } else if (bus_health_.fail_safe_triggered) {
    status.message = "Dynamixel fail-safe triggered";
  } else if (!hardware_error_monitoring_complete) {
    status.message = "Dynamixel hardware-error monitoring incomplete";
  } else if (hardware_error_mask != 0) {
    status.message = "Dynamixel hardware error";
  } else if (!input_voltage.monitoring_complete) {
    status.message = "Dynamixel input-voltage monitoring incomplete";
  } else if (!bus_health_.CommunicationHealthy()) {
    status.message = event.empty() ? "Dynamixel communication failure" : event;
  } else if (torque_off_diagnostic_mode_) {
    status.message = torque_state_feedback_valid_ ?
      "torque unexpectedly enabled in diagnostic mode" :
      "torque feedback incomplete in diagnostic mode";
  } else {
    status.message = "torque is not enabled on every actuator";
  }

  status.values[kHealthSchemaVersion].value = "1";
  status.values[kHealthDriverInstanceId].value = bus_health_instance_id_;
  status.values[kHealthReadFailureCount].value =
    std::to_string(bus_health_.read_failure_count);
  status.values[kHealthWriteFailureCount].value =
    std::to_string(bus_health_.write_failure_count);
  status.values[kHealthConsecutiveReadFailures].value =
    std::to_string(bus_health_.consecutive_read_failures);
  status.values[kHealthConsecutiveWriteFailures].value =
    std::to_string(bus_health_.consecutive_write_failures);
  status.values[kHealthCurrentReadError].value =
    std::to_string(bus_health_.current_read_error);
  status.values[kHealthCurrentWriteError].value =
    std::to_string(bus_health_.current_write_error);
  status.values[kHealthLastCommError].value =
    std::to_string(bus_health_.last_comm_error);
  status.values[kHealthLastFailureStampNs].value =
    std::to_string(bus_health_.last_failure_stamp_ns);
  status.values[kHealthFailSafeTriggered].value =
    bus_health_.fail_safe_triggered ? "true" : "false";
  status.values[kHealthTorqueAllEnabled].value = torque_all_enabled ? "true" : "false";
  status.values[kHealthHardwareErrorMask].value = std::to_string(hardware_error_mask);
  status.values[kHealthTorqueAllDisabled].value = torque_all_disabled ? "true" : "false";
  status.values[kHealthTorqueEnableInhibited].value =
    torque_off_diagnostic_mode_ ? "true" : "false";
  status.values[kHealthHardwareErrorExpectedCount].value =
    std::to_string(hardware_error_expected_count);
  status.values[kHealthHardwareErrorMonitoredCount].value =
    std::to_string(hardware_error_monitored_count);
  status.values[kHealthHardwareErrorMonitoringComplete].value =
    hardware_error_monitoring_complete ? "true" : "false";
  status.values[kHealthInputVoltageExpectedCount].value =
    std::to_string(input_voltage.expected_count);
  status.values[kHealthInputVoltageMonitoredCount].value =
    std::to_string(input_voltage.monitored_count);
  status.values[kHealthInputVoltageMonitoringComplete].value =
    input_voltage.monitoring_complete ? "true" : "false";
  status.values[kHealthInputVoltageMinV].value =
    std::to_string(input_voltage.minimum_voltage);
  status.values[kHealthInputVoltageMinId].value =
    std::to_string(input_voltage.minimum_voltage_id);

  last_bus_health_publish_ = steady_now;
  bus_health_pub_uni_ptr_->unlockAndPublish();
}

DxlError DynamixelHardware::CheckError(DxlError dxl_comm_err)
{
  DxlError error_state = DxlError::OK;
  dxl_status_ = DXL_OK;

  // check comm error
  if (dxl_comm_err != DxlError::OK) {
    RCLCPP_ERROR_STREAM_THROTTLE(
      logger_, clock_, 5000,
      "Communication Fail --> " << Dynamixel::DxlErrorToString(dxl_comm_err));
    dxl_status_ = COMM_ERROR;
    return dxl_comm_err;
  }

  // check hardware error
  for (size_t i = 0; i < num_of_transmissions_; i++) {
    for (size_t j = 0; j < hdl_trans_states_.at(i).interface_name_vec.size(); j++) {
      if (hdl_trans_states_.at(i).interface_name_vec.at(j) == "Hardware Error Status") {
        dxl_hw_err_[hdl_trans_states_.at(i).id] =
          static_cast<uint8_t>(*hdl_trans_states_.at(i).value_ptr_vec.at(j));
        uint8_t hw_error_status = static_cast<uint8_t>(dxl_hw_err_[hdl_trans_states_.at(i).id]);
        std::string error_string = "";

        // Check each bit in the hardware error status
        for (int bit = 0; bit < 8; ++bit) {
          if (hw_error_status & (1 << bit)) {
            const HardwareErrorStatusBitInfo * bit_info = get_hardware_error_status_bit_info(bit);
            if (bit_info) {
              error_string += bit_info->label;
              error_string += " (" + std::string(bit_info->description) + ")/ ";
            } else {
              error_string += "Unknown Error Bit " + std::to_string(bit) + "/ ";
            }
          }
        }

        if (!error_string.empty()) {
          RCLCPP_ERROR_STREAM_THROTTLE(
            logger_, clock_, 1000,
            "Dynamixel Hardware Error States [ ID:" <<
              static_cast<int>(hdl_trans_states_.at(i).id) << "] --> " <<
              "0x" << std::hex << static_cast<int>(hw_error_status) << std::dec <<
              " (" << static_cast<int>(hw_error_status) << "): " << error_string);
          dxl_status_ = HW_ERROR;
          error_state = DxlError::DXL_HARDWARE_ERROR;
        }
      }
      if (hdl_trans_states_.at(i).interface_name_vec.at(j) == "Error Code") {
        dxl_error_code_[hdl_trans_states_.at(i).id] =
          static_cast<uint8_t>(*hdl_trans_states_.at(i).value_ptr_vec.at(j));
        uint8_t error_code = static_cast<uint8_t>(dxl_error_code_[hdl_trans_states_.at(i).id]);

        if (error_code != 0x00) {
          const ErrorCodeInfo * error_info = get_error_code_info(error_code);
          if (error_info) {
            RCLCPP_ERROR_STREAM_THROTTLE(
              logger_, clock_, 1000,
              "Dynamixel Error Code [ ID:" <<
                static_cast<int>(hdl_trans_states_.at(i).id) << "] --> " <<
                "0x" << std::hex << static_cast<int>(error_code) << std::dec <<
                " (" << error_info->label << "): " << error_info->description);
          } else {
            RCLCPP_ERROR_STREAM_THROTTLE(
              logger_, clock_, 1000,
              "Dynamixel Error Code [ ID:" <<
                static_cast<int>(hdl_trans_states_.at(i).id) << "] --> " <<
                "0x" << std::hex << static_cast<int>(error_code) << std::dec <<
                " (Unknown Error Code)");
          }
          dxl_status_ = HW_ERROR;
          error_state = DxlError::DXL_HARDWARE_ERROR;
        }
      }
    }
  }

  for (size_t i = 0; i < num_of_joints_; i++) {
    for (size_t j = 0; j < hdl_joint_states_.at(i).interface_name_vec.size(); j++) {
      if (hdl_joint_states_.at(i).interface_name_vec.at(j) == HW_IF_HARDWARE_STATE) {
        *hdl_joint_states_.at(i).value_ptr_vec.at(j) = error_state;
      }
    }
  }

  return error_state;
}

bool DynamixelHardware::CommReset()
{
  dxl_status_ = REBOOTING;
  stop();
  RCLCPP_INFO_STREAM(logger_, "Communication Reset Start");
  dxl_comm_->RWDataReset();

  auto start_time = this->now();
  while ((this->now() - start_time) < rclcpp::Duration(3, 0)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    RCLCPP_INFO_STREAM(logger_, "Reset Start");
    bool result = true;
    for (auto pr : dxl_comm_id_id_) {
      if (dxl_comm_->Reboot(pr.first) != DxlError::OK) {
        RCLCPP_ERROR_STREAM(logger_, "Cannot reboot dynamixel! :(");
        result = false;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    if (!result) {continue;}
    // if (!InitControllerItems()) {continue;}
    // if (!InitDxlItems()) {continue;}
    if (!InitDxlReadItems()) {continue;}
    if (!InitDxlWriteItems()) {continue;}

    RCLCPP_INFO_STREAM(logger_, "RESET Success");
    std::this_thread::sleep_for(std::chrono::seconds(1));
    start();
    dxl_status_ = DXL_OK;
    return true;
  }
  RCLCPP_ERROR_STREAM(logger_, "RESET Failure");
  std::this_thread::sleep_for(std::chrono::seconds(1));
  start();
  return false;
}

bool DynamixelHardware::InitItem(const hardware_interface::ComponentInfo & gpio)
{
  uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
  uint8_t comm_id = (gpio.parameters.find("comm_id") != gpio.parameters.end()) ?
    static_cast<uint8_t>(stoi(gpio.parameters.at("comm_id"))) : id;

  const auto operating_mode = gpio.parameters.find("Operating Mode");
  const auto goal_current = gpio.parameters.find("Goal Current");
  const bool stored_current_limit = goal_current != gpio.parameters.end() &&
    goal_current->second == "current_limit";
  const bool budget_motor = gravity_current_budget_ &&
    (gpio.name == "dxl1" || gpio.name == "dxl2" || gpio.name == "dxl3" ||
    gpio.name == "dxl4" || gpio.name == "dxl5" || gpio.name == "dxl6");
  if (budget_motor && (operating_mode == gpio.parameters.end() ||
    operating_mode->second != "5" || goal_current == gpio.parameters.end() ||
    goal_current->second != "0" || gpio.parameters.count("Current Limit")))
  {
    RCLCPP_ERROR(
      logger_,
      "Gravity budget requires Mode 5, initial Goal Current 0, no EEPROM override");
    return false;
  }
  if (stored_current_limit &&
    (operating_mode == gpio.parameters.end() || operating_mode->second != "5" ||
    gpio.parameters.count("Current Limit") != 0))
  {
    RCLCPP_ERROR_STREAM(
      logger_, "Goal Current=current_limit requires Mode 5 and no Current Limit override; ID " <<
        std::to_string(id));
    return false;
  }
  if (operating_mode != gpio.parameters.end() && std::stoi(operating_mode->second) == 0) {
    const auto zero_current = gpio.parameters.find("Goal Current");
    if (zero_current == gpio.parameters.end() || std::stoi(zero_current->second) != 0) {
      RCLCPP_ERROR_STREAM(
        logger_, "Current Mode requires an explicit zero 'Goal Current' for Dynamixel ID " <<
          std::to_string(id));
      return false;
    }
  }

  auto unit_it = gpio.parameters.find("[unit info]");
  if (unit_it != gpio.parameters.end()) {
    std::string value = unit_it->second;
    std::vector<std::string> entries;
    {
      std::stringstream ss(value);
      std::string token;
      while (std::getline(ss, token, ';')) {
        size_t first = token.find_first_not_of(" \t\r\n");
        if (first != std::string::npos) {
          size_t last = token.find_last_not_of(" \t\r\n");
          token = token.substr(first, last - first + 1);
        } else {
          token.clear();
        }
        if (!token.empty()) {entries.push_back(token);}
      }
      if (entries.empty()) {entries.push_back(value);}
    }
    for (auto & entry : entries) {
      std::stringstream ls(entry);
      std::string line;
      while (std::getline(ls, line)) {
        size_t first = line.find_first_not_of(" \t\r\n");
        if (first != std::string::npos) {
          size_t last = line.find_last_not_of(" \t\r\n");
          line = line.substr(first, last - first + 1);
        } else {
          line.clear();
        }
        if (line.empty()) {continue;}
        std::vector<std::string> parts;
        std::stringstream ps(line);
        std::string p;
        while (std::getline(ps, p, ',')) {
          size_t p_first = p.find_first_not_of(" \t\r\n");
          if (p_first != std::string::npos) {
            size_t p_last = p.find_last_not_of(" \t\r\n");
            p = p.substr(p_first, p_last - p_first + 1);
          } else {
            p.clear();
          }
          parts.push_back(p);
        }
        if (parts.size() < 4) {continue;}
        std::string data_name = parts[0];
        double unit_multiplier = 1.0;
        try {
          unit_multiplier = std::stod(parts[1]);
        } catch (...) {
          unit_multiplier = 1.0;
        }
        bool is_signed = (parts[3] == std::string("signed"));
        double offset = 0.0;
        if (parts.size() >= 5) {
          try {
            offset = std::stod(parts[4]);
          } catch (...) {
            offset = 0.0;
          }
        }
        dxl_comm_->OverrideUnitInfo(comm_id, id, data_name, unit_multiplier, is_signed, offset);
        RCLCPP_INFO_STREAM(
          logger_,
          "[ID:" << std::to_string(id) << "] override [unit info] for '" << data_name
                 << "' = multiplier:" << unit_multiplier << ", signed:" <<
            (is_signed ? "true" : "false")
                 << ", offset:" << offset);
      }
    }
  }

  bool torque_enabled =
    (gpio.parameters.find("type") != gpio.parameters.end() &&
    (gpio.parameters.at("type") == "dxl" || gpio.parameters.at("type") == "virtual_dxl"));
  if (gpio.parameters.find("Torque Enable") != gpio.parameters.end()) {
    torque_enabled = std::stoi(gpio.parameters.at("Torque Enable")) != 0;
  }
  if (torque_enabled) {
    torque_enabled_comm_id_id_.emplace_back(comm_id, id);
  }

  // A timed-out Dynamixel Bus Watchdog reports 0xFF (-1) and makes the
  // profile/goal registers read-only. Clear it before every other init item,
  // but remember the configured nonzero timeout so start() can re-enable the
  // fail-safe only after cyclic command traffic is ready.
  for (const auto & param : gpio.parameters) {
    const std::string & param_name = param.first;
    if (param_name == "Bus Watchdog") {
      const int requested_timeout = stoi(param.second);
      if (requested_timeout <= 0 || requested_timeout > 127) {
        RCLCPP_ERROR_STREAM(
          logger_, "Bus Watchdog for Dynamixel ID " << std::to_string(id) <<
            " must be in [1, 127] (20 ms units), got " << requested_timeout);
        return false;
      }
      RCLCPP_INFO_STREAM(
        logger_,
        "[InitItem][comm_id:" << std::to_string(comm_id) << "][ID:" << std::to_string(id) <<
          "] clearing stale Bus Watchdog before register initialization; configured timeout: " <<
          requested_timeout << " x 20 ms");
      const DxlError result = dxl_comm_->WriteItem(
        comm_id, id, param_name, 0U);
      if (result != DxlError::OK) {
        RCLCPP_ERROR_STREAM(
          logger_, "Failed to clear Bus Watchdog for Dynamixel ID " <<
            std::to_string(id) << ": " << Dynamixel::DxlErrorToString(result));
        return false;
      }
      bus_watchdog_configs_.push_back(
        {comm_id, id, static_cast<uint8_t>(requested_timeout)});
    }
  }

  for (const auto & param : gpio.parameters) {
    const std::string & param_name = param.first;
    if (param_name == "Operating Mode") {
      if (budget_motor) {
        // Even re-writing Mode 5 can reset RAM gains on some firmware.
        // This profile requires the existing mode, and NEVER writes PID.
        uint32_t actual_mode = 0;
        if (dxl_comm_->ReadItem(comm_id, id, param_name, actual_mode) != DxlError::OK ||
          actual_mode != 5)
        {
          RCLCPP_ERROR(
            logger_,
            "Gravity budget requires motors already in Mode 5; refusing mode/PID change");
          return false;
        }
        continue;
      }
      RCLCPP_INFO_STREAM(
        logger_,
        "[InitItem][comm_id:" << std::to_string(comm_id) << "][ID:" << std::to_string(id) <<
          "] item_name: " << param_name.c_str() << "\tdata: " <<
          param.second);
      if (dxl_comm_->WriteItem(
          comm_id, id, param_name,
          static_cast<uint32_t>(stoi(param.second))) != DxlError::OK)
      {
        return false;
      }
    }
  }

  for (const auto & param : gpio.parameters) {
    const std::string & param_name = param.first;
    if (param_name == "ID" || param_name == "type" ||
      param_name == "Torque Enable" || param_name == "Operating Mode" ||
      param_name == "model_num" || param_name == "comm_id" || param_name == "Reboot")
    {
      continue;
    }
    if (param_name.find("Limit") != std::string::npos) {
      const uint32_t requested_value = static_cast<uint32_t>(stoi(param.second));
      uint32_t current_value = 0;
      RCLCPP_INFO_STREAM(
        logger_,
        "[InitItem][comm_id:" << std::to_string(comm_id) << "][ID:" << std::to_string(id) <<
          "] item_name: " << param_name.c_str() << "\tdata: " <<
          param.second);
      if (dxl_comm_->ReadItem(comm_id, id, param_name, current_value) != DxlError::OK) {
        return false;
      }
      if (current_value != requested_value) {
        if (dxl_comm_->WriteItem(comm_id, id, param_name, requested_value) != DxlError::OK) {
          return false;
        }
      } else {
        RCLCPP_DEBUG_STREAM(
          logger_, "Skipping unchanged EEPROM limit '" << param_name << "' for ID " <<
            std::to_string(id));
      }
    }
  }

  for (const auto & param : gpio.parameters) {
    const std::string & param_name = param.first;
    if (param_name == "ID" || param_name == "type" ||
      param_name == "Torque Enable" || param_name == "Operating Mode" ||
      param_name == "model_num" || param_name == "comm_id" || param_name == "Reboot" ||
      param_name == "[unit info]" || param_name == "Bus Watchdog" ||
      param_name.find("Limit") != std::string::npos)
    {
      continue;
    }
    if (budget_motor && param_name.find("Gain") != std::string::npos) {continue;}
    RCLCPP_INFO_STREAM(
      logger_,
      "[InitItem][comm_id:" << std::to_string(comm_id) << "][ID:" << std::to_string(id) <<
        "] item_name: " << param_name.c_str() << "\tdata: " <<
        param.second);
    if (param_name == "Goal Current" && stored_current_limit) {
      const bool applied = apply_stored_current_limit(
        [&](const char * item, uint32_t & value) {
          return dxl_comm_->ReadItem(comm_id, id, item, value) == DxlError::OK;
        },
        [&](const char * item, uint32_t value) {
          RCLCPP_INFO_STREAM(
            logger_, "ID " << std::to_string(id) <<
              ": Goal Current follows stored Current Limit: " << value << " raw");
          return dxl_comm_->WriteItem(comm_id, id, item, value) == DxlError::OK;
        });
      if (!applied) {
        RCLCPP_ERROR_STREAM(
          logger_, "Cannot verify stored-limit Goal Current; ID " <<
            std::to_string(id));
        return false;
      }
      continue;
    }
    const uint32_t requested_value = static_cast<uint32_t>(stoi(param.second));
    if (dxl_comm_->WriteItem(comm_id, id, param_name, requested_value) != DxlError::OK) {
      return false;
    }
    if (param_name == "Goal Current") {
      uint32_t verified_value = std::numeric_limits<uint32_t>::max();
      if (dxl_comm_->ReadItem(comm_id, id, param_name, verified_value) != DxlError::OK ||
        verified_value != requested_value)
      {
        RCLCPP_ERROR_STREAM(
          logger_, "Failed to verify Goal Current for Dynamixel ID " <<
            std::to_string(id));
        return false;
      }
    }
  }
  if (budget_motor) {
    uint32_t mode = 0, limit = 0;
    if (dxl_comm_->ReadItem(comm_id, id, "Operating Mode", mode) != DxlError::OK ||
      mode != 5 || dxl_comm_->ReadItem(comm_id, id, "Current Limit", limit) != DxlError::OK ||
      limit == 0 || limit > 32767)
    {
      RCLCPP_ERROR(logger_, "Cannot verify Mode 5 / stored Current Limit for gravity budget");
      return false;
    }
    gravity_current_limits_[gpio.name] = static_cast<double>(limit);
  }
  // Mode-0 FORCE uses the existing EEPROM ceiling, never an invented torque
  // budget or a write to Current Limit. Read while torque is off at startup.
  if (operating_mode != gpio.parameters.end() && operating_mode->second == "0") {
    uint32_t limit = 0;
    if (!read_stored_current_limit(
        [&](const char * item, uint32_t & value) {
          return dxl_comm_->ReadItem(comm_id, id, item, value) == DxlError::OK;
        }, 0, limit))
    {
      RCLCPP_ERROR(logger_, "Cannot verify Mode 0 / stored Current Limit for FORCE");
      return false;
    }
    gravity_current_limits_[gpio.name] = static_cast<double>(limit);
    RCLCPP_INFO(logger_, "ID %u: FORCE reads stored Current Limit %u raw (EEPROM unchanged)", id, limit);
  }
  return true;
}

bool DynamixelHardware::SetConfiguredBusWatchdogs(bool enabled)
{
  std::size_t configured = 0;
  for (const BusWatchdogConfig & watchdog : bus_watchdog_configs_) {
    const uint32_t value = enabled ? static_cast<uint32_t>(watchdog.timeout) : 0U;
    const DxlError result = dxl_comm_->WriteItem(
      watchdog.comm_id, watchdog.id, "Bus Watchdog", value);
    if (result != DxlError::OK) {
      RCLCPP_ERROR_STREAM(
        logger_, "Failed to " << (enabled ? "enable" : "clear") <<
          " Bus Watchdog for Dynamixel ID " << std::to_string(watchdog.id) <<
          ": " << Dynamixel::DxlErrorToString(result));
      if (enabled) {
        // Do not leave a partially armed set when no reliable cyclic loop is
        // available. Torque is still disabled at this point in start().
        for (std::size_t index = 0; index < configured; ++index) {
          const BusWatchdogConfig & rollback = bus_watchdog_configs_[index];
          (void)dxl_comm_->WriteItem(
            rollback.comm_id, rollback.id, "Bus Watchdog", 0U);
        }
      }
      return false;
    }
    ++configured;
  }
  if (!bus_watchdog_configs_.empty()) {
    RCLCPP_INFO(
      logger_, "%s Bus Watchdog on %zu Dynamixels",
      enabled ? "Enabled" : "Cleared", bus_watchdog_configs_.size());
  }
  return true;
}

bool DynamixelHardware::InitDxlReadItems()
{
  RCLCPP_INFO_STREAM(logger_, "$$$$$ Init Dxl Read Items");
  is_set_hdl_ = false;

  if (!is_set_hdl_) {
    hdl_trans_states_.clear();
    hdl_gpio_sensor_states_.clear();
    hdl_gpio_controller_states_.clear();
    for (const hardware_interface::ComponentInfo & gpio : info_.gpios) {
      if (gpio.parameters.at("type") == "dxl") {
        uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
        HandlerVarType temp_read;
        temp_read.id = id;
        temp_read.comm_id = id;
        temp_read.name = gpio.name;

        for (auto it : gpio.state_interfaces) {
          temp_read.interface_name_vec.push_back(it.name);
          temp_read.value_ptr_vec.push_back(std::make_shared<double>(0.0));

          if (it.name == "Hardware Error Status") {
            dxl_hw_err_[id] = 0x00;
          }
        }
        hdl_trans_states_.push_back(temp_read);
      } else if (gpio.parameters.at("type") == "sensor") {
        uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
        HandlerVarType temp_sensor;
        temp_sensor.id = id;
        temp_sensor.comm_id = id;
        temp_sensor.name = gpio.name;

        for (auto it : gpio.state_interfaces) {
          temp_sensor.interface_name_vec.push_back(it.name);
          temp_sensor.value_ptr_vec.push_back(std::make_shared<double>(0.0));
        }
        hdl_gpio_sensor_states_.push_back(temp_sensor);
      } else if (gpio.parameters.at("type") == "controller") {
        uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
        HandlerVarType temp_controller;
        temp_controller.id = id;
        temp_controller.comm_id = id;
        temp_controller.name = gpio.name;

        for (auto it : gpio.state_interfaces) {
          temp_controller.interface_name_vec.push_back(it.name);
          temp_controller.value_ptr_vec.push_back(std::make_shared<double>(0.0));
        }
        hdl_gpio_controller_states_.push_back(temp_controller);
      } else if (gpio.parameters.at("type") == "virtual_dxl") {
        uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
        uint8_t comm_id = static_cast<uint8_t>(stoi(gpio.parameters.at("comm_id")));
        HandlerVarType temp_read;
        temp_read.id = id;
        temp_read.comm_id = comm_id;
        temp_read.name = gpio.name;

        for (auto it : gpio.state_interfaces) {
          temp_read.interface_name_vec.push_back(it.name);
          temp_read.value_ptr_vec.push_back(std::make_shared<double>(0.0));

          if (it.name == "Hardware Error Status") {
            dxl_hw_err_[id] = 0x00;
          }
        }
        hdl_trans_states_.push_back(temp_read);
      } else if (gpio.parameters.at("type") == "virtual_sensor") {
        uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
        uint8_t comm_id = static_cast<uint8_t>(stoi(gpio.parameters.at("comm_id")));
        HandlerVarType temp_sensor;
        temp_sensor.id = id;
        temp_sensor.comm_id = comm_id;
        temp_sensor.name = gpio.name;

        for (auto it : gpio.state_interfaces) {
          temp_sensor.interface_name_vec.push_back(it.name);
          temp_sensor.value_ptr_vec.push_back(std::make_shared<double>(0.0));
        }
        hdl_gpio_sensor_states_.push_back(temp_sensor);
      }
    }
    is_set_hdl_ = true;
  }
  for (auto it : hdl_gpio_controller_states_) {
    if (dxl_comm_->SetDxlReadItems(
        it.comm_id, it.id, it.interface_name_vec,
        it.value_ptr_vec) != DxlError::OK)
    {
      return false;
    }
  }
  for (auto it : hdl_trans_states_) {
    if (dxl_comm_->SetDxlReadItems(
        it.comm_id, it.id, it.interface_name_vec,
        it.value_ptr_vec) != DxlError::OK)
    {
      return false;
    }
  }
  for (auto it : hdl_gpio_sensor_states_) {
    if (dxl_comm_->SetDxlReadItems(
        it.comm_id, it.id, it.interface_name_vec,
        it.value_ptr_vec) != DxlError::OK)
    {
      return false;
    }
  }
  if (dxl_comm_->SetMultiDxlRead() != DxlError::OK) {
    return false;
  }
  return true;
}

bool DynamixelHardware::InitDxlWriteItems()
{
  RCLCPP_INFO_STREAM(logger_, "$$$$$ Init Dxl Write Items");
  is_set_hdl_ = false;

  if (!is_set_hdl_) {
    hdl_trans_commands_.clear();
    hdl_gpio_controller_commands_.clear();
    for (const hardware_interface::ComponentInfo & gpio : info_.gpios) {
      if (gpio.parameters.at("type") == "dxl") {
        uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
        HandlerVarType temp_write;
        temp_write.id = id;
        temp_write.comm_id = id;
        temp_write.name = gpio.name;

        for (auto it : gpio.command_interfaces) {
          // if (it.name != "Goal Position" &&
          //   it.name != "Goal Velocity" &&
          //   it.name != "Goal Current")
          // {
          //   continue;
          // }
          temp_write.interface_name_vec.push_back(it.name);
          temp_write.value_ptr_vec.push_back(std::make_shared<double>(0.0));
        }
        hdl_trans_commands_.push_back(temp_write);
      } else if (gpio.parameters.at("type") == "controller") {
        uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
        HandlerVarType temp_controller;
        temp_controller.id = id;
        temp_controller.comm_id = id;
        temp_controller.name = gpio.name;

        for (auto it : gpio.command_interfaces) {
          temp_controller.interface_name_vec.push_back(it.name);
          temp_controller.value_ptr_vec.push_back(std::make_shared<double>(0.0));
        }
        hdl_gpio_controller_commands_.push_back(temp_controller);
      } else if (gpio.parameters.at("type") == "virtual_dxl") {
        uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
        uint8_t comm_id = static_cast<uint8_t>(stoi(gpio.parameters.at("comm_id")));
        HandlerVarType temp_write;
        temp_write.id = id;
        temp_write.comm_id = comm_id;
        temp_write.name = gpio.name;

        for (auto it : gpio.command_interfaces) {
          // if (it.name != "Goal Position" &&
          //   it.name != "Goal Velocity" &&
          //   it.name != "Goal Current")
          // {
          //   continue;
          // }
          temp_write.interface_name_vec.push_back(it.name);
          temp_write.value_ptr_vec.push_back(std::make_shared<double>(0.0));
        }
        hdl_trans_commands_.push_back(temp_write);
      }
    }
    is_set_hdl_ = true;
  }

  for (auto it : hdl_trans_commands_) {
    if (dxl_comm_->SetDxlWriteItems(
        it.comm_id, it.id, it.interface_name_vec,
        it.value_ptr_vec) != DxlError::OK)
    {
      return false;
    }
  }

  for (auto it : hdl_gpio_controller_commands_) {
    if (dxl_comm_->SetDxlWriteItems(
        it.comm_id, it.id, it.interface_name_vec,
        it.value_ptr_vec) != DxlError::OK)
    {
      return false;
    }
  }
  if (dxl_comm_->SetMultiDxlWrite() != DxlError::OK) {
    return false;
  }

  return true;
}

void DynamixelHardware::ReadSensorData(const HandlerVarType & sensor)
{
  for (auto item : sensor.interface_name_vec) {
    for (size_t i = 0; i < hdl_sensor_states_.size(); i++) {
      for (size_t j = 0; j < hdl_sensor_states_.at(i).interface_name_vec.size(); j++) {
        if (hdl_sensor_states_.at(i).name == sensor.name &&
          hdl_sensor_states_.at(i).interface_name_vec.at(j) == item)
        {
          *hdl_sensor_states_.at(i).value_ptr_vec.at(j) = *sensor.value_ptr_vec.at(j);
        }
      }
    }
  }
}

bool DynamixelHardware::SetMatrix()
{
  std::string str;
  std::vector<double> d_vec;

  // resize storage (number_of_transmissions x number_of_joint)
  transmission_to_joint_matrix_.assign(
    num_of_joints_, std::vector<double>(num_of_transmissions_, 0.0));

  d_vec.clear();
  if (info_.hardware_parameters.find("transmission_to_joint_matrix") ==
    info_.hardware_parameters.end())
  {
    RCLCPP_WARN_STREAM(
      logger_,
      "Parameter 'transmission_to_joint_matrix' not provided. Using identity matrix by default.");
    for (size_t i = 0; i < num_of_joints_; i++) {
      for (size_t j = 0; j < num_of_transmissions_; j++) {
        transmission_to_joint_matrix_[i][j] = (i == j) ? 1.0 : 0.0;
      }
    }
  } else {
    try {
      std::stringstream ss_tj(info_.hardware_parameters["transmission_to_joint_matrix"]);
      while (std::getline(ss_tj, str, ',')) {
        d_vec.push_back(stod(str));
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR_STREAM(
        logger_,
        "Failed to parse 'transmission_to_joint_matrix': " << e.what());
      return false;
    }
    const size_t expected_tj = num_of_joints_ * num_of_transmissions_;
    if (d_vec.size() != expected_tj) {
      RCLCPP_ERROR_STREAM(
        logger_,
        "Parameter 'transmission_to_joint_matrix' has " << d_vec.size()
                                                        << " elements, expected " << expected_tj);
      return false;
    }
    for (size_t i = 0; i < num_of_joints_; i++) {
      for (size_t j = 0; j < num_of_transmissions_; j++) {
        transmission_to_joint_matrix_[i][j] = d_vec.at(i * num_of_transmissions_ + j);
      }
    }
  }

  fprintf(stderr, "transmission_to_joint_matrix_ \n");
  for (size_t i = 0; i < num_of_joints_; i++) {
    for (size_t j = 0; j < num_of_transmissions_; j++) {
      fprintf(stderr, "[%zu][%zu] %lf, ", i, j, transmission_to_joint_matrix_[i][j]);
    }
    fprintf(stderr, "\n");
  }

  joint_to_transmission_matrix_.assign(
    num_of_transmissions_, std::vector<double>(num_of_joints_, 0.0));

  d_vec.clear();
  if (info_.hardware_parameters.find("joint_to_transmission_matrix") ==
    info_.hardware_parameters.end())
  {
    RCLCPP_WARN_STREAM(
      logger_,
      "Parameter 'joint_to_transmission_matrix' not provided. Using identity matrix by default.");
    for (size_t i = 0; i < num_of_transmissions_; i++) {
      for (size_t j = 0; j < num_of_joints_; j++) {
        joint_to_transmission_matrix_[i][j] = (i == j) ? 1.0 : 0.0;
      }
    }
  } else {
    try {
      std::stringstream ss_jt(info_.hardware_parameters["joint_to_transmission_matrix"]);
      while (std::getline(ss_jt, str, ',')) {
        d_vec.push_back(stod(str));
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR_STREAM(
        logger_,
        "Failed to parse 'joint_to_transmission_matrix': " << e.what());
      return false;
    }
    const size_t expected_jt = num_of_transmissions_ * num_of_joints_;
    if (d_vec.size() != expected_jt) {
      RCLCPP_ERROR_STREAM(
        logger_,
        "Parameter 'joint_to_transmission_matrix' has " << d_vec.size()
                                                        << " elements, expected " << expected_jt);
      return false;
    }
    for (size_t i = 0; i < num_of_transmissions_; i++) {
      for (size_t j = 0; j < num_of_joints_; j++) {
        joint_to_transmission_matrix_[i][j] = d_vec.at(i * num_of_joints_ + j);
      }
    }
  }


  fprintf(stderr, "joint_to_transmission_matrix_ \n");
  for (size_t i = 0; i < num_of_transmissions_; i++) {
    for (size_t j = 0; j < num_of_joints_; j++) {
      fprintf(stderr, "[%zu][%zu] %lf, ", i, j, joint_to_transmission_matrix_[i][j]);
    }
    fprintf(stderr, "\n");
  }

  return true;
}

void DynamixelHardware::MapInterfaces(
  size_t outer_size,
  size_t inner_size,
  std::vector<HandlerVarType> & outer_handlers,
  std::vector<HandlerVarType> & inner_handlers,
  const std::vector<std::vector<double>> & matrix,
  const std::unordered_map<std::string, std::vector<std::string>> & iface_map,
  const std::string & conversion_iface,
  const std::string & conversion_name,
  std::function<double(double)> conversion)
{
  for (size_t i = 0; i < outer_size; ++i) {
    for (size_t k = 0; k < outer_handlers.at(i).interface_name_vec.size(); ++k) {
      double value = 0.0;
      const std::string & outer_iface = outer_handlers.at(i).interface_name_vec.at(k);
      auto map_it = iface_map.find(outer_iface);
      if (map_it == iface_map.end()) {
        std::ostringstream oss;
        oss << "No mapping found for '" << outer_handlers.at(i).name
            << "', interface '" << outer_iface
            << "'. Skipping. Available mapping keys: [";
        size_t key_count = 0;
        for (const auto & pair : iface_map) {
          oss << pair.first;
          if (++key_count < iface_map.size()) {oss << ", ";}
        }
        oss << "]";
        RCLCPP_DEBUG_STREAM(logger_, oss.str());
        continue;
      }
      const std::vector<std::string> & mapped_ifaces = map_it->second;
      for (size_t j = 0; j < inner_size; ++j) {
        for (const auto & mapped_iface : mapped_ifaces) {
          auto it = std::find(
            inner_handlers.at(j).interface_name_vec.begin(),
            inner_handlers.at(j).interface_name_vec.end(),
            mapped_iface);
          if (it != inner_handlers.at(j).interface_name_vec.end()) {
            size_t idx = std::distance(inner_handlers.at(j).interface_name_vec.begin(), it);
            value += matrix[i][j] * (*inner_handlers.at(j).value_ptr_vec.at(idx));
            break;
          }
        }
      }
      if (!conversion_iface.empty() && !conversion_name.empty() &&
        outer_iface == conversion_iface &&
        outer_handlers.at(i).name == conversion_name &&
        conversion)
      {
        value = conversion(value);
      }
      *outer_handlers.at(i).value_ptr_vec.at(k) = value;
    }
  }
}

void DynamixelHardware::CalcTransmissionToJoint()
{
  std::function<double(double)> conv = use_revolute_to_prismatic_ ?
    std::function<double(double)>(
    std::bind(&DynamixelHardware::revoluteToPrismatic, this, std::placeholders::_1)) :
    std::function<double(double)>();
  this->MapInterfaces(
    num_of_joints_,
    num_of_transmissions_,
    hdl_joint_states_,
    hdl_trans_states_,
    transmission_to_joint_matrix_,
    dynamixel_hardware_interface::ros2_to_dxl_state_map,
    hardware_interface::HW_IF_POSITION,
    conversion_joint_name_,
    conv
  );
}

std::vector<std::pair<std::shared_ptr<double>, double>>
DynamixelHardware::ApplyPositionOffsets()
{
  std::vector<std::pair<std::shared_ptr<double>, double>> saved;
  for (auto & joint : hdl_joint_commands_) {
    std::shared_ptr<double> position;
    double offset = 0.0;
    for (size_t i = 0; i < joint.interface_name_vec.size(); ++i) {
      if (joint.interface_name_vec.at(i) == hardware_interface::HW_IF_POSITION) {
        position = joint.value_ptr_vec.at(i);
      } else if (joint.interface_name_vec.at(i) == HW_IF_POSITION_OFFSET) {
        offset = *joint.value_ptr_vec.at(i);
      }
    }
    if (position == nullptr) {
      continue;
    }
    // A joint with no offset interface, or an offset that has never been
    // written, contributes nothing. Non-finite is treated as zero rather than
    // faulted: this channel must never be able to torque-disable the arm.
    if (!std::isfinite(offset)) {
      offset = 0.0;
    }
    offset = std::max(-max_position_offset_, std::min(max_position_offset_, offset));
    if (offset == 0.0) {
      continue;
    }
    saved.emplace_back(position, *position);
    *position = *position + offset;
  }
  return saved;
}

void DynamixelHardware::RestorePositionOffsets(
  const std::vector<std::pair<std::shared_ptr<double>, double>> & saved)
{
  for (const auto & entry : saved) {
    *entry.first = entry.second;
  }
}

void DynamixelHardware::ZeroPositionOffsets()
{
  for (auto & joint : hdl_joint_commands_) {
    for (size_t i = 0; i < joint.interface_name_vec.size(); ++i) {
      if (joint.interface_name_vec.at(i) == HW_IF_POSITION_OFFSET) {
        *joint.value_ptr_vec.at(i) = 0.0;
      }
    }
  }
}

void DynamixelHardware::CalcJointToTransmission()
{
  std::function<double(double)> conv = use_revolute_to_prismatic_ ?
    std::function<double(double)>(
    std::bind(&DynamixelHardware::prismaticToRevolute, this, std::placeholders::_1)) :
    std::function<double(double)>();
  this->MapInterfaces(
    num_of_transmissions_,
    num_of_joints_,
    hdl_trans_commands_,
    hdl_joint_commands_,
    joint_to_transmission_matrix_,
    dynamixel_hardware_interface::dxl_to_ros2_cmd_map,
    "Goal Position",
    conversion_dxl_name_,
    conv
  );
}

void DynamixelHardware::SyncJointCommandWithStates()
{
  // Syncing means "command exactly where the arm already is", so a stale
  // operator offset left over from the previous session must not survive it.
  ZeroPositionOffsets();
  for (auto & it_states : hdl_joint_states_) {
    for (auto & it_commands : hdl_joint_commands_) {
      if (it_states.name == it_commands.name) {
        std::string pos_cmd_name = hardware_interface::HW_IF_POSITION;
        // Find index in command interfaces
        auto cmd_it = std::find(
          it_commands.interface_name_vec.begin(),
          it_commands.interface_name_vec.end(),
          pos_cmd_name);
        if (cmd_it == it_commands.interface_name_vec.end()) {
          RCLCPP_WARN_STREAM(
            logger_,
            "No position interface found in command interfaces for joint '" <<
              it_commands.name << "'. Skipping sync!");
          continue;
        }
        size_t cmd_idx = std::distance(it_commands.interface_name_vec.begin(), cmd_it);
        // Find index in state interfaces
        auto state_it = std::find(
          it_states.interface_name_vec.begin(),
          it_states.interface_name_vec.end(),
          pos_cmd_name);
        if (state_it == it_states.interface_name_vec.end()) {
          RCLCPP_WARN_STREAM(
            logger_,
            "No position interface found in state interfaces for joint '" <<
              it_states.name << "'. Skipping sync!");
          continue;
        }
        size_t state_idx = std::distance(it_states.interface_name_vec.begin(), state_it);
        // Sync the value
        *it_commands.value_ptr_vec.at(cmd_idx) = *it_states.value_ptr_vec.at(state_idx);
        RCLCPP_INFO_STREAM(
          logger_, "Sync joint state to command (joint: " << it_states.name << ", " <<
            it_commands.interface_name_vec.at(cmd_idx).c_str() << ", " <<
            *it_commands.value_ptr_vec.at(cmd_idx) << " <- " <<
            it_states.interface_name_vec.at(state_idx).c_str() << ", " <<
            *it_states.value_ptr_vec.at(state_idx));
      }
    }
  }
}

DxlError DynamixelHardware::ChangeDxlTorqueState()
{
  if (torque_enabled_comm_id_id_.size() == 0) {
    return DxlError::OK;
  }

  DxlError result = DxlError::OK;
  if (dxl_torque_status_ == REQUESTED_TO_ENABLE) {
    if (torque_off_diagnostic_mode_) {
      dxl_torque_status_ = TORQUE_DISABLED;
      RCLCPP_ERROR(
        logger_, "Internal torque-enable request blocked by torque-off diagnostic mode");
      return DxlError::ITEM_WRITE_FAIL;
    }
    RCLCPP_WARN_STREAM(logger_, "Requested to enable torque, Enabling torque for all Dynamixels");
    result = dxl_comm_->DynamixelEnable(torque_enabled_comm_id_id_);
  } else if (dxl_torque_status_ == REQUESTED_TO_DISABLE) {
    RCLCPP_WARN_STREAM(logger_, "Requested to disable torque, Disabling torque for all Dynamixels");
    result = dxl_comm_->DynamixelDisable(torque_enabled_comm_id_id_);
  }
  if (result != DxlError::OK) {
    return result;
  }

  // Aggregate only the devices managed by this hardware profile.
  dxl_torque_state_ = dxl_comm_->GetDxlTorqueState();
  for (const auto & device : torque_enabled_comm_id_id_) {
    const auto state = dxl_torque_state_.find(device);
    if (state == dxl_torque_state_.end() || state->second == TORQUE_OFF) {
      dxl_torque_status_ = TORQUE_DISABLED;
      return DxlError::OK;
    }
  }
  dxl_torque_status_ = TORQUE_ENABLED;
  return DxlError::OK;
}

void DynamixelHardware::get_dxl_data_srv_callback(
  const std::shared_ptr<dynamixel_interfaces::srv::GetDataFromDxl::Request> request,
  std::shared_ptr<dynamixel_interfaces::srv::GetDataFromDxl::Response> response)
{
  uint8_t id = static_cast<uint8_t>(request->id);
  std::string name = request->item_name;

  if (dxl_comm_->InsertReadItemBuf(id, name) != DxlError::OK) {
    RCLCPP_ERROR_STREAM(logger_, "get_dxl_data_srv_callback InsertReadItemBuf");

    response->result = false;
    return;
  }
  double timeout_sec = request->timeout_sec;
  if (timeout_sec == 0.0) {
    timeout_sec = 1.0;
  }
  rclcpp::Time t_start = rclcpp::Clock().now();
  while (dxl_comm_->CheckReadItemBuf(id, name) == false) {
    if ((rclcpp::Clock().now() - t_start).seconds() > timeout_sec) {
      RCLCPP_ERROR_STREAM(
        logger_,
        "get_dxl_data_srv_callback Timeout : " << (rclcpp::Clock().now() - t_start).seconds() );
      response->result = false;
      return;
    }
  }

  response->item_data = dxl_comm_->GetReadItemDataBuf(id, name);
  response->result = true;
}

void DynamixelHardware::set_dxl_data_srv_callback(
  const std::shared_ptr<dynamixel_interfaces::srv::SetDataToDxl::Request> request,
  std::shared_ptr<dynamixel_interfaces::srv::SetDataToDxl::Response> response)
{
  if (torque_off_diagnostic_mode_) {
    RCLCPP_ERROR_STREAM(
      logger_, "Rejected all register writes in torque-off diagnostic mode (requested item: " <<
        request->item_name << ")");
    response->result = false;
    return;
  }
  if (gravity_current_budget_ && request->item_name.find("Gain") != std::string::npos) {
    response->result = false;
    return;
  }
  if (restrict_critical_write_service_ &&
    (request->item_name == "Torque Enable" || request->item_name == "Operating Mode" ||
    request->item_name == "Goal Current" || request->item_name == "Current Limit" ||
    request->item_name == "Bus Watchdog"))
  {
    RCLCPP_ERROR_STREAM(
      logger_, "Rejected critical item write through generic service: " << request->item_name);
    response->result = false;
    return;
  }
  uint8_t dxl_id = static_cast<uint8_t>(request->id);
  uint32_t dxl_data = static_cast<uint32_t>(request->item_data);
  if (dxl_comm_->InsertWriteItemBuf(dxl_id, request->item_name, dxl_data) == DxlError::OK) {
    response->result = true;
  } else {
    response->result = false;
  }
}

void DynamixelHardware::reboot_dxl_srv_callback(
  [[maybe_unused]] const std::shared_ptr<dynamixel_interfaces::srv::RebootDxl::Request> request,
  std::shared_ptr<dynamixel_interfaces::srv::RebootDxl::Response> response)
{
  if (gravity_current_budget_) {
    RCLCPP_ERROR(logger_, "Stop the supported gravity-budget stack before rebooting motors");
    response->result = false;
    return;
  }
  if (torque_off_diagnostic_mode_) {
    RCLCPP_ERROR(logger_, "Rejected Dynamixel reboot in torque-off diagnostic mode");
    response->result = false;
    return;
  }
  if (CommReset()) {
    response->result = true;
    RCLCPP_INFO_STREAM(logger_, "[reboot_dxl_srv_callback] SUCCESS");
  } else {
    response->result = false;
    RCLCPP_INFO_STREAM(logger_, "[reboot_dxl_srv_callback] FAIL");
  }
}

void DynamixelHardware::set_dxl_torque_srv_callback(
  const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
  std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
  if (request->data) {
    if (torque_off_diagnostic_mode_) {
      response->success = false;
      response->message = "Torque enable is inhibited by torque-off diagnostic mode.";
      RCLCPP_ERROR(logger_, "Rejected torque-enable request in torque-off diagnostic mode");
      return;
    }
    if (dxl_torque_status_ == TORQUE_ENABLED) {
      response->success = true;
      response->message = "Already enabled.";
      RCLCPP_INFO_STREAM(logger_, "Requested to enable torque, but already enabled.");
      return;
    } else {
      dxl_torque_status_ = REQUESTED_TO_ENABLE;
    }
  } else {
    if (dxl_torque_status_ == TORQUE_DISABLED) {
      response->success = true;
      response->message = "Already disabled.";
      RCLCPP_INFO_STREAM(logger_, "Requested to disable torque, but already disabled.");
      return;
    } else {
      dxl_torque_status_ = REQUESTED_TO_DISABLE;
    }
  }
  response->success = true;
  response->message = "Success to write request.";

  // auto start = std::chrono::steady_clock::now();
  // while (std::chrono::steady_clock::now() - start < std::chrono::seconds(1)) {
  //   if (dxl_torque_status_ == TORQUE_ENABLED) {
  //     if (request->data) {
  //       response->success = true;
  //       response->message = "Success to enable.";
  //     } else {
  //       response->success = false;
  //       response->message = "Fail to enable.";
  //     }
  //     return;
  //   } else if (dxl_torque_status_ == TORQUE_DISABLED) {
  //     if (!request->data) {
  //       response->success = true;
  //       response->message = "Success to disable.";
  //     } else {
  //       response->success = false;
  //       response->message = "Fail to disable.";
  //     }
  //     return;
  //   }
  //   // std::this_thread::sleep_for(std::chrono::milliseconds(50));
  // }
  // response->success = false;
  // response->message = "Fail to write requeset. main thread is not running.";
}

void DynamixelHardware::initRevoluteToPrismaticParam()
{
  if (info_.hardware_parameters.find("revolute_to_prismatic_dxl") !=
    info_.hardware_parameters.end())
  {
    conversion_dxl_name_ = info_.hardware_parameters.at("revolute_to_prismatic_dxl");
  }

  if (info_.hardware_parameters.find("revolute_to_prismatic_joint") !=
    info_.hardware_parameters.end())
  {
    conversion_joint_name_ = info_.hardware_parameters.at("revolute_to_prismatic_joint");
  }

  if (info_.hardware_parameters.find("prismatic_min") != info_.hardware_parameters.end()) {
    prismatic_min_ = std::stod(info_.hardware_parameters.at("prismatic_min"));
  }

  if (info_.hardware_parameters.find("prismatic_max") != info_.hardware_parameters.end()) {
    prismatic_max_ = std::stod(info_.hardware_parameters.at("prismatic_max"));
  }

  if (info_.hardware_parameters.find("revolute_min") != info_.hardware_parameters.end()) {
    revolute_min_ = std::stod(info_.hardware_parameters.at("revolute_min"));
  }

  if (info_.hardware_parameters.find("revolute_max") != info_.hardware_parameters.end()) {
    revolute_max_ = std::stod(info_.hardware_parameters.at("revolute_max"));
  }

  conversion_slope_ = (prismatic_max_ - prismatic_min_) / (revolute_max_ - revolute_min_);
  conversion_intercept_ = prismatic_min_ - conversion_slope_ * revolute_min_;
}

double DynamixelHardware::revoluteToPrismatic(double revolute_value)
{
  return conversion_slope_ * revolute_value + conversion_intercept_;
}

double DynamixelHardware::prismaticToRevolute(double prismatic_value)
{
  return (prismatic_value - conversion_intercept_) / conversion_slope_;
}

std::string DynamixelHardware::getErrorSummary(uint8_t id) const
{
  std::ostringstream summary;
  summary << "Dynamixel ID " << static_cast<int>(id) << " Error Summary:\n";

  // Check hardware error status
  auto hw_err_it = dxl_hw_err_.find(id);
  if (hw_err_it != dxl_hw_err_.end() && hw_err_it->second != 0) {
    uint8_t hw_error_status = static_cast<uint8_t>(hw_err_it->second);
    summary << "  Hardware Error Status: 0x" << std::hex << static_cast<int>(hw_error_status)
            << std::dec << " (" << static_cast<int>(hw_error_status) << ")\n";

    for (int bit = 0; bit < 8; ++bit) {
      if (hw_error_status & (1 << bit)) {
        const HardwareErrorStatusBitInfo * bit_info = get_hardware_error_status_bit_info(bit);
        if (bit_info) {
          summary << "    Bit " << bit << ": " << bit_info->label
                  << " - " << bit_info->description << "\n";
        } else {
          summary << "    Bit " << bit << ": Unknown Error\n";
        }
      }
    }
  }

  // Check error code
  auto error_code_it = dxl_error_code_.find(id);
  if (error_code_it != dxl_error_code_.end() && error_code_it->second != 0x00) {
    uint8_t error_code = static_cast<uint8_t>(error_code_it->second);
    summary << "  Error Code: 0x" << std::hex << static_cast<int>(error_code)
            << std::dec << " (" << static_cast<int>(error_code) << ")\n";

    const ErrorCodeInfo * error_info = get_error_code_info(error_code);
    if (error_info) {
      summary << "    " << error_info->label << " - " << error_info->description << "\n";
    } else {
      summary << "    Unknown Error Code\n";
    }
  }

  // Check if no errors
  if ((hw_err_it == dxl_hw_err_.end() || hw_err_it->second == 0) &&
    (error_code_it == dxl_error_code_.end() || error_code_it->second == 0x00))
  {
    summary << "  No errors detected\n";
  }

  return summary.str();
}

std::string DynamixelHardware::getAllErrorSummaries() const
{
  std::ostringstream all_summaries;
  all_summaries << "=== All Dynamixel Error Summaries ===\n";

  // Get all unique IDs from both error maps
  std::set<uint8_t> all_ids;
  for (const auto & pair : dxl_hw_err_) {
    all_ids.insert(pair.first);
  }
  for (const auto & pair : dxl_error_code_) {
    all_ids.insert(pair.first);
  }

  if (all_ids.empty()) {
    all_summaries << "No Dynamixel IDs found in error maps.\n";
  } else {
    for (uint8_t id : all_ids) {
      all_summaries << getErrorSummary(id) << "\n";
    }
  }

  all_summaries << "=====================================\n";
  return all_summaries.str();
}

}  // namespace dynamixel_hardware_interface

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  dynamixel_hardware_interface::DynamixelHardware,
  hardware_interface::SystemInterface
)
