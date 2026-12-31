  //  COPYRIGHT (C) 2024 Mitsubishi Electric Corporation

  //  Licensed under the Apache License, Version 2.0 (the "License");
  //  you may not use this file except in compliance with the License.
  //  You may obtain a copy of the License at

  //      http://www.apache.org/licenses/LICENSE-2.0

  //  Unless required by applicable law or agreed to in writing, software
  //  distributed under the License is distributed on an "AS IS" BASIS,
  //  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
  //  See the License for the specific language governing permissions and
  //  limitations under the License.

#include "melfa_io_controllers/melfa_io_controllers.hpp"

#include <cmath>

namespace melfa_io_controllers
{
  namespace
  {
    // Throttle period for warnings emitted from the realtime loop
    constexpr int64_t kThrottleMs = 5000;

    // Converts a finite state value to uint16_t, rejecting values outside the uint16_t range
    std::optional<uint16_t> toUint16(const std::optional<double> & value)
    {
      if (!value.has_value() || *value < 0.0 || *value > 65535.0)
      {
        return std::nullopt;
      }
      return static_cast<uint16_t>(*value);
    }

    const char * const kIoGroupNames[kNumIoGroups] = {
        "hand_io", "plc_link_io", "safety_io", "io_unit", "misc1_io", "misc2_io", "misc3_io"};
  } // namespace

  controller_interface::CallbackReturn MelfaGPIOController::on_init()
  {
    /**
     * @brief on_init method for MelfaGPIOController class
     *
     * This method initializes the limits of the IO interfaces by reading from the IO limits YAML config file
     *
     * @returns CallbackReturn::SUCCESS if IO limits components are loading in YAML node
     * @returns CallbackReturn::ERROR if exception is raised
     *
     */

    try
    {
      const std::string package_name = "melfa_io_controllers";
      std::string confg_file = "io_limits.yaml";
      std::string yamlFilePath = ament_index_cpp::get_package_share_directory(package_name) + "/config/" + confg_file;

      // Load the YAML file
      io_limits_ = YAML::LoadFile(yamlFilePath);

      // Parse the limit tables once; on_activate selects one of them based on the controller type.
      const char * const ctrl_type_keys[3] = {"R", "Q", "D"};
      for (std::size_t i = 0; i < io_limit_tables_.size(); ++i)
      {
        io_limit_tables_[i].clear();
        if (io_limits_[ctrl_type_keys[i]])
        {
          io_limit_tables_[i] = io_limits_[ctrl_type_keys[i]].as<std::vector<long int>>();
        }
      }
    }
    catch (const std::exception &e)
    {
      fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
      return controller_interface::CallbackReturn::ERROR;
    }

    // Declare IO interface parameters (required in ROS 2 Jazzy)
    try
    {
      auto_declare<std::vector<std::string>>("hand_io_state_interfaces", {});
      auto_declare<std::vector<std::string>>("plc_link_io_state_interfaces", {});
      auto_declare<std::vector<std::string>>("safety_io_state_interfaces", {});
      auto_declare<std::vector<std::string>>("io_unit_state_interfaces", {});
      auto_declare<std::vector<std::string>>("misc1_io_state_interfaces", {});
      auto_declare<std::vector<std::string>>("misc2_io_state_interfaces", {});
      auto_declare<std::vector<std::string>>("misc3_io_state_interfaces", {});
      auto_declare<std::vector<std::string>>("misc_io_state_interfaces", {});

      auto_declare<std::vector<std::string>>("hand_io_command_interfaces", {});
      auto_declare<std::vector<std::string>>("plc_link_io_command_interfaces", {});
      auto_declare<std::vector<std::string>>("safety_io_command_interfaces", {});
      auto_declare<std::vector<std::string>>("io_unit_command_interfaces", {});
      auto_declare<std::vector<std::string>>("misc1_io_command_interfaces", {});
      auto_declare<std::vector<std::string>>("misc2_io_command_interfaces", {});
      auto_declare<std::vector<std::string>>("misc3_io_command_interfaces", {});
      auto_declare<std::vector<std::string>>("misc_io_command_interfaces", {});
    }
    catch (const std::exception &e)
    {
      fprintf(stderr, "Exception thrown during parameter declaration with message: %s \n", e.what());
      return controller_interface::CallbackReturn::ERROR;
    }

    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::InterfaceConfiguration MelfaGPIOController::command_interface_configuration() const
  {
    /**
     * @brief configuration method for MelfaGPIOController's command interface
     *
     * This method configures command interfaces for Melfa GPIO controller
     *
     * @return An InterfaceConfiguration object representing the configuration of the command interface
     *
     */
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    config.names.insert(config.names.end(), hand_io_command_interfaces_.begin(), hand_io_command_interfaces_.end());
    config.names.insert(config.names.end(), plc_link_io_command_interfaces_.begin(), plc_link_io_command_interfaces_.end());
    config.names.insert(config.names.end(), safety_io_command_interfaces_.begin(), safety_io_command_interfaces_.end());
    config.names.insert(config.names.end(), io_unit_command_interfaces_.begin(), io_unit_command_interfaces_.end());
    config.names.insert(config.names.end(), misc1_io_command_interfaces_.begin(), misc1_io_command_interfaces_.end());
    config.names.insert(config.names.end(), misc2_io_command_interfaces_.begin(), misc2_io_command_interfaces_.end());
    config.names.insert(config.names.end(), misc3_io_command_interfaces_.begin(), misc3_io_command_interfaces_.end());
    config.names.insert(config.names.end(), misc_io_command_interfaces_.begin(), misc_io_command_interfaces_.end());

    return config;
  }

  controller_interface::InterfaceConfiguration MelfaGPIOController::state_interface_configuration() const
  {
    /**
     * @brief configuration method for MelfaGPIOController's state interface
     *
     * This method configures state interfaces for Melfa GPIO controller
     *
     * @return An InterfaceConfiguration object representing the configuration of the state interface
     *
     */
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    config.names.insert(config.names.end(), hand_io_state_interfaces_.begin(), hand_io_state_interfaces_.end());
    config.names.insert(config.names.end(), plc_link_io_state_interfaces_.begin(), plc_link_io_state_interfaces_.end());
    config.names.insert(config.names.end(), safety_io_state_interfaces_.begin(), safety_io_state_interfaces_.end());
    config.names.insert(config.names.end(), io_unit_state_interfaces_.begin(), io_unit_state_interfaces_.end());
    config.names.insert(config.names.end(), misc1_io_state_interfaces_.begin(), misc1_io_state_interfaces_.end());
    config.names.insert(config.names.end(), misc2_io_state_interfaces_.begin(), misc2_io_state_interfaces_.end());
    config.names.insert(config.names.end(), misc3_io_state_interfaces_.begin(), misc3_io_state_interfaces_.end());
    config.names.insert(config.names.end(), misc_io_state_interfaces_.begin(), misc_io_state_interfaces_.end());

    return config;
  }

  std::optional<double> MelfaGPIOController::readState(std::size_t index) const
  {
    /**
     * @brief Reads a state interface value
     *
     * @returns the value, or std::nullopt if the interface could not be read this cycle
     *          or holds a non-finite value (e.g. NaN before the hardware reported anything)
     */
    const std::optional<double> value = state_interfaces_[index].get_optional();
    if (!value.has_value() || !std::isfinite(*value))
    {
      return std::nullopt;
    }
    return value;
  }

  controller_interface::return_type MelfaGPIOController::update(
      const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
  {
    /**
     * @brief Update method for MelfaGPIOController class
     *
     * This method periodically updates IO state information, binary IO control mode and Controller Type,
     * applies commands queued by the gpio_command subscription and the configuration services,
     * and resets the command interfaces of disabled IO interfaces.
     *
     * @param time The time recorded at the beginning of the current iteration of the update loop
     * @param period The duration measured for the last iteration of the update loop
     * @returns Controller_interface::return_type::OK after update of the states
     * @note updateGPIO function facilitates updating different IO interfaces current state.
     *       A publish is skipped for a cycle in which any of its state values is unavailable.
     *
     */
    auto logger = get_node()->get_logger();
    auto & clock = *get_node()->get_clock();

    auto updateGPIO = [&](melfa_msgs::msg::GpioState &gpio_msg, const char *io_interface_name, GpioIdentifier identifier,
                          rclcpp::Publisher<melfa_msgs::msg::GpioState>::SharedPtr &gpio_msg_publisher_)
    {
      const auto bitid = toUint16(readState(identifier));
      const auto bitmask = toUint16(readState(identifier + 1));
      const auto send_type = readState(identifier + 2);
      const auto input_data = toUint16(readState(identifier + 3));
      const auto output_data = toUint16(readState(identifier + 4));

      if (!bitid || !bitmask || !send_type || !input_data || !output_data)
      {
        RCLCPP_WARN_THROTTLE(
            logger, clock, kThrottleMs,
            "%s: state values unavailable or out of range, skipping publish this cycle", io_interface_name);
        return;
      }

      gpio_msg.interface_name = io_interface_name;
      gpio_msg.bitid = *bitid;
      gpio_msg.bitmask = *bitmask;
      gpio_msg.bit_send_type = (*send_type == 0.0) ? "MXT_IO_NULL" : ((*send_type == 1.0) ? "MXT_IO_OUT" : "MXT_IO_IN");
      gpio_msg.input_data = *input_data;
      gpio_msg.output_data = *output_data;
      gpio_msg_publisher_->publish(gpio_msg);
    };

    // Publishes updated IO State Interfaces
    updateGPIO(hand_gpio_msg_, "Hand IO State", GpioIdentifier::hand_io_, hand_io_state_publisher_);
    updateGPIO(plc_link_gpio_msg_, "PLC Link IO State", GpioIdentifier::plc_link_io_, plc_link_io_state_publisher_);
    updateGPIO(safety_gpio_msg_, "Safety IO State", GpioIdentifier::safety_io_, safety_io_state_publisher_);
    updateGPIO(io_unit_gpio_msg_, "IO Unit State", GpioIdentifier::io_unit_, io_unit_state_publisher_);
    updateGPIO(misc1_gpio_msg_, "Misc1 IO State", GpioIdentifier::misc1_io_, misc1_io_state_publisher_);
    updateGPIO(misc2_gpio_msg_, "Misc2 IO State", GpioIdentifier::misc2_io_, misc2_io_state_publisher_);
    updateGPIO(misc3_gpio_msg_, "Misc3 IO State", GpioIdentifier::misc3_io_, misc3_io_state_publisher_);

    // Publishes Binary IO Control Mode
    std::optional<unsigned long> control_mode;
    if (const auto mode_value = toUint16(readState(GpioIdentifier::control_mode_io)))
    {
      control_mode = std::bitset<7>(*mode_value).to_ulong();
      control_mode_config_ = static_cast<unsigned int>(*control_mode);

      io_control_mode.hand_io_interface = (control_mode_config_ & 0b0000001) != 0;
      io_control_mode.plc_link_io_interface = (control_mode_config_ & 0b0000010) != 0;
      io_control_mode.safety_io_interface = (control_mode_config_ & 0b0000100) != 0;
      io_control_mode.io_unit_interface = (control_mode_config_ & 0b0001000) != 0;
      io_control_mode.misc1_io_interface = (control_mode_config_ & 0b0010000) != 0;
      io_control_mode.misc2_io_interface = (control_mode_config_ & 0b0100000) != 0;
      io_control_mode.misc3_io_interface = (control_mode_config_ & 0b1000000) != 0;

      control_mode_publisher_->publish(io_control_mode);
    }
    else
    {
      RCLCPP_WARN_THROTTLE(
          logger, clock, kThrottleMs,
          "io_control_mode state unavailable, skipping control mode publish and disabled-IO reset this cycle");
    }

    // Applies commands queued by the ROS callbacks
    applyPendingCommands(control_mode);

    // Resets Command interfaces for disabled IO interface
    if (control_mode)
    {
      bool reset_ok = true;
      for (std::size_t group = 0; group < kNumIoGroups; ++group)
      {
        if ((*control_mode & (1ul << group)) != 0)
        {
          continue;
        }
        for (std::size_t i = 0; i < kIoGroupSize; ++i)
        {
          if (!command_interfaces_[group * kIoGroupSize + i].set_value(0.0))
          {
            reset_ok = false;
          }
        }
      }
      if (!reset_ok)
      {
        RCLCPP_WARN_THROTTLE(
            logger, clock, kThrottleMs,
            "Failed to reset the command interfaces of a disabled IO interface; retrying next cycle");
      }
    }

    // Publishes Controller Type
    if (const auto ctrl_type_value = readState(GpioIdentifier::ctrl_type))
    {
      ctrl_type_msg.controller_type = (*ctrl_type_value == 1.0) ? "R" : ((*ctrl_type_value == 2.0) ? "Q" : "D");
      controller_type_publisher_->publish(ctrl_type_msg);
    }
    else
    {
      RCLCPP_WARN_THROTTLE(
          logger, clock, kThrottleMs, "ctrl_type state unavailable, skipping controller type publish this cycle");
    }

    return controller_interface::return_type::OK;
  }

  void MelfaGPIOController::applyPendingCommands(const std::optional<unsigned long> & control_mode)
  {
    /**
     * @brief Applies queued commands to the command interfaces (realtime side)
     *
     * Commands queued in an earlier activation epoch are dropped. Commands for an IO interface that is
     * disabled by the current binary IO control mode are dropped (update() would reset them anyway).
     * If a set_value() call fails, the command is kept and retried next cycle.
     *
     * @param control_mode current binary IO control mode, or std::nullopt if unknown this cycle
     */
    auto logger = get_node()->get_logger();
    auto & clock = *get_node()->get_clock();
    const uint32_t epoch = epoch_.load();

    for (std::size_t group = 0; group < kNumIoGroups; ++group)
    {
      const PendingIoCommand * cmd = pending_io_cmds_[group].readFromRT();
      if (cmd == nullptr || cmd->seq == applied_io_seq_[group])
      {
        continue;
      }
      if (cmd->epoch != epoch)
      {
        applied_io_seq_[group] = cmd->seq;
        continue;
      }
      if (control_mode && (*control_mode & (1ul << group)) == 0)
      {
        RCLCPP_WARN_THROTTLE(
            logger, clock, kThrottleMs,
            "Command for %s dropped: the IO interface is disabled by io_control_mode (use configure_mode)",
            kIoGroupNames[group]);
        applied_io_seq_[group] = cmd->seq;
        continue;
      }

      bool ok = true;
      for (std::size_t i = 0; i < kIoGroupSize; ++i)
      {
        if (!command_interfaces_[group * kIoGroupSize + i].set_value(cmd->values[i]))
        {
          ok = false;
        }
      }
      if (ok)
      {
        applied_io_seq_[group] = cmd->seq;
      }
      else
      {
        RCLCPP_WARN_THROTTLE(
            logger, clock, kThrottleMs, "Failed to write command interfaces of %s; retrying next cycle",
            kIoGroupNames[group]);
      }
    }

    const PendingModeCommand * mode_cmd = pending_mode_cmd_.readFromRT();
    if (mode_cmd != nullptr && mode_cmd->seq != applied_mode_seq_)
    {
      if (mode_cmd->epoch != epoch)
      {
        applied_mode_seq_ = mode_cmd->seq;
      }
      else if (command_interfaces_[GpioIdentifier::control_mode_io].set_value(mode_cmd->value))
      {
        applied_mode_seq_ = mode_cmd->seq;
      }
      else
      {
        RCLCPP_WARN_THROTTLE(
            logger, clock, kThrottleMs, "Failed to write io_control_mode command interface; retrying next cycle");
      }
    }
  }

  void MelfaGPIOController::queueIoCommand(
      GpioIdentifier identifier, const std::array<double, kIoGroupSize> & values, uint32_t epoch)
  {
    PendingIoCommand cmd;
    cmd.seq = next_seq_.fetch_add(1);
    cmd.epoch = epoch;
    cmd.values = values;
    pending_io_cmds_[static_cast<std::size_t>(identifier) / kIoGroupSize].writeFromNonRT(cmd);
  }

  void MelfaGPIOController::queueModeCommand(double value, uint32_t epoch)
  {
    PendingModeCommand cmd;
    cmd.seq = next_seq_.fetch_add(1);
    cmd.epoch = epoch;
    cmd.value = value;
    pending_mode_cmd_.writeFromNonRT(cmd);
  }

  uint32_t MelfaGPIOController::invalidatePendingCommands()
  {
    // Called from lifecycle transitions, never concurrently with update().
    // Moving to a new epoch makes update() drop anything queued before this point; also mark the
    // commands currently visible to the realtime side as consumed.
    const uint32_t new_epoch = epoch_.fetch_add(1) + 1;
    for (std::size_t group = 0; group < kNumIoGroups; ++group)
    {
      if (const PendingIoCommand * cmd = pending_io_cmds_[group].readFromRT())
      {
        applied_io_seq_[group] = cmd->seq;
      }
    }
    if (const PendingModeCommand * mode_cmd = pending_mode_cmd_.readFromRT())
    {
      applied_mode_seq_ = mode_cmd->seq;
    }
    return new_epoch;
  }

  controller_interface::CallbackReturn MelfaGPIOController::on_configure(
      const rclcpp_lifecycle::State & /*previous_state*/)
  {
    /**
     * @brief configuration method for MelfaGPIOController class
     *
     * This method retrieves IO state and command interfaces, creates publishers for IO interfaces state,
     * current binary IO control mode, controller type and services for configuring IO interfaces and IO control mode.
     * The publishers, subscription and services live until on_cleanup.
     *
     * @param previous_state lifecycle state object representing state before current state
     * @returns CallbackReturn::SUCCESS if interfaces are retrieved, publishers and services are created
     * @returns CallbackReturn::ERROR if exception is raised
     */
    try
    {
      hand_io_state_interfaces_ = get_node()->get_parameter("hand_io_state_interfaces").as_string_array();
      plc_link_io_state_interfaces_ = get_node()->get_parameter("plc_link_io_state_interfaces").as_string_array();
      safety_io_state_interfaces_ = get_node()->get_parameter("safety_io_state_interfaces").as_string_array();
      io_unit_state_interfaces_ = get_node()->get_parameter("io_unit_state_interfaces").as_string_array();
      misc1_io_state_interfaces_ = get_node()->get_parameter("misc1_io_state_interfaces").as_string_array();
      misc2_io_state_interfaces_ = get_node()->get_parameter("misc2_io_state_interfaces").as_string_array();
      misc3_io_state_interfaces_ = get_node()->get_parameter("misc3_io_state_interfaces").as_string_array();
      misc_io_state_interfaces_ = get_node()->get_parameter("misc_io_state_interfaces").as_string_array();

      hand_io_command_interfaces_ = get_node()->get_parameter("hand_io_command_interfaces").as_string_array();
      plc_link_io_command_interfaces_ = get_node()->get_parameter("plc_link_io_command_interfaces").as_string_array();
      safety_io_command_interfaces_ = get_node()->get_parameter("safety_io_command_interfaces").as_string_array();
      io_unit_command_interfaces_ = get_node()->get_parameter("io_unit_command_interfaces").as_string_array();
      misc1_io_command_interfaces_ = get_node()->get_parameter("misc1_io_command_interfaces").as_string_array();
      misc2_io_command_interfaces_ = get_node()->get_parameter("misc2_io_command_interfaces").as_string_array();
      misc3_io_command_interfaces_ = get_node()->get_parameter("misc3_io_command_interfaces").as_string_array();

      misc_io_command_interfaces_ = get_node()->get_parameter("misc_io_command_interfaces").as_string_array();

      hand_io_state_publisher_ = get_node()->create_publisher<melfa_msgs::msg::GpioState>(
          "~/hand_io_state", rclcpp::SystemDefaultsQoS());

      plc_link_io_state_publisher_ = get_node()->create_publisher<melfa_msgs::msg::GpioState>(
          "~/plc_link_io_state", rclcpp::SystemDefaultsQoS());

      safety_io_state_publisher_ = get_node()->create_publisher<melfa_msgs::msg::GpioState>(
          "~/safety_io_state", rclcpp::SystemDefaultsQoS());

      io_unit_state_publisher_ = get_node()->create_publisher<melfa_msgs::msg::GpioState>(
          "~/io_unit_state", rclcpp::SystemDefaultsQoS());

      misc1_io_state_publisher_ = get_node()->create_publisher<melfa_msgs::msg::GpioState>(
          "~/misc1_io_state", rclcpp::SystemDefaultsQoS());

      misc2_io_state_publisher_ = get_node()->create_publisher<melfa_msgs::msg::GpioState>(
          "~/misc2_io_state", rclcpp::SystemDefaultsQoS());

      misc3_io_state_publisher_ = get_node()->create_publisher<melfa_msgs::msg::GpioState>(
          "~/misc3_io_state", rclcpp::SystemDefaultsQoS());

      controller_type_publisher_ = get_node()->create_publisher<melfa_msgs::msg::ControllerType>(
          "~/controller_type", rclcpp::SystemDefaultsQoS());

      control_mode_publisher_ = get_node()->create_publisher<melfa_msgs::msg::ControlMode>(
          "~/io_control_mode", rclcpp::SystemDefaultsQoS());

      gpio_command_subscriber_ = get_node()->create_subscription<melfa_msgs::msg::GpioCommand>(
          "~/gpio_command", rclcpp::SystemDefaultsQoS(),
          [this](const melfa_msgs::msg::GpioCommand::SharedPtr gpio_msg)
          { commandGPIOCallback(gpio_msg); });

      configure_gpio_srv_ = get_node()->create_service<melfa_msgs::srv::GpioConfigure>(
          "~/configure_gpio", std::bind(&MelfaGPIOController::configGpio, this, std::placeholders::_1, std::placeholders::_2));

      configure_mode_srv_ = get_node()->create_service<melfa_msgs::srv::ModeConfigure>(
          "~/configure_mode", std::bind(&MelfaGPIOController::configControlMode, this, std::placeholders::_1, std::placeholders::_2));
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Exception in on_configure: %s", e.what());
      return LifecycleNodeInterface::CallbackReturn::ERROR;
    }
    catch (...)
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Unknown exception in on_configure");
      return LifecycleNodeInterface::CallbackReturn::ERROR;
    }
    return LifecycleNodeInterface::CallbackReturn::SUCCESS;
  }

  bool MelfaGPIOController::configGpio(melfa_msgs::srv::GpioConfigure::Request::SharedPtr req, melfa_msgs::srv::GpioConfigure::Response::SharedPtr res)
  {
    /**
     * @brief GPIO configuration method for MelfaGPIOController class
     *
     * This method binds to configure the GPIO service. The request is validated here (non-realtime)
     * and queued; update() writes it to the command interfaces.
     *
     * @param req The request containing IO interface configuration parameters
     * @param res The response with the result of the configuration service
     * @returns res->success as true if the request was accepted else false
     */
    res->success = false;

    // Read the epoch before checking the activation state, so a request racing a deactivation is dropped.
    const uint32_t epoch = epoch_.load();
    const int ctrl_type = active_ctrl_type_.load();
    if (ctrl_type < 1 || ctrl_type > 3)
    {
      RCLCPP_WARN(get_node()->get_logger(), "configure_gpio service: controller is not active, request rejected.");
      return res->success;
    }
    const std::vector<long int> & ctrl_limits = io_limit_tables_[static_cast<std::size_t>(ctrl_type - 1)];

    auto processIO = [&](GpioIdentifier identifier, const std::array<uint16_t, 3> &mode_values, long int ctrl_limit)
    {
      int limit_mask_ = (1 << std::min(16, static_cast<int>(ctrl_limit - req->bitid) + 1)) - 1;

      // bit_id, bit_mask, bit_recv_type, bit_send_type, output_data
      std::array<double, kIoGroupSize> values{};
      if (req->mode == req->SET_WRITE_OUT)
      {
        values[1] = static_cast<double>(req->bitmask & limit_mask_);
        values[2] = 1.0;
        values[3] = 1.0;
      }
      else if (req->mode == req->SET_READ_OUT)
      {
        values[1] = static_cast<double>(mode_values[1]);
        values[2] = 1.0;
        values[3] = 1.0;
      }
      else if (req->mode == req->SET_READ_IN)
      {
        values[1] = static_cast<double>(mode_values[2]);
        values[2] = 2.0;
        values[3] = 0.0;
      }
      else
      {
        RCLCPP_WARN(
            get_node()->get_logger(),
            "configure_gpio service: INVALID MODE REQUEST. "
            "Please select one of the following modes: WRITE_OUT, READ_OUT, READ_IN.");
        return;
      }

      values[0] = static_cast<double>(req->bitid);
      values[4] = static_cast<double>(req->bitdata);

      queueIoCommand(identifier, values, epoch);
      res->success = true;
    };

    if (req->bitid >= ctrl_limits[0] && req->bitid <= ctrl_limits[1])
    {
      processIO(GpioIdentifier::hand_io_, hand_io_mode_, ctrl_limits[1]);
    }
    else if (req->bitid >= ctrl_limits[2] && req->bitid <= ctrl_limits[3])
    {
      processIO(GpioIdentifier::plc_link_io_, plc_link_io_mode_, ctrl_limits[3]);
    }
    else if ((req->mode == req->SET_READ_IN &&
              ((req->bitid >= ctrl_limits[4] && req->bitid <= ctrl_limits[5]) ||
               (req->bitid >= ctrl_limits[6] && req->bitid <= ctrl_limits[7]))) ||
             (req->mode == req->SET_READ_OUT &&
              ((req->bitid >= ctrl_limits[8] && req->bitid <= ctrl_limits[9]) ||
               (req->bitid >= ctrl_limits[10] && req->bitid <= ctrl_limits[11]))))
    {
      processIO(GpioIdentifier::safety_io_, safety_io_mode, ctrl_limits[7]);
    }
    else if (req->bitid >= ctrl_limits[12] && req->bitid <= ctrl_limits[13])
    {
      processIO(GpioIdentifier::io_unit_, io_unit_mode_, ctrl_limits[13]);
    }
    else if (req->bitid >= ctrl_limits[14] && req->bitid <= ctrl_limits[15])
    {
      processIO(GpioIdentifier::misc1_io_, misc1_io_mode_, ctrl_limits[15]);
    }
    else if (req->bitid >= ctrl_limits[16] && req->bitid <= ctrl_limits[17])
    {
      processIO(GpioIdentifier::misc2_io_, misc2_io_mode_, ctrl_limits[17]);
    }
    else if (req->bitid >= ctrl_limits[18] && req->bitid <= ctrl_limits[19])
    {
      processIO(GpioIdentifier::misc3_io_, misc3_io_mode_, ctrl_limits[19]);
    }
    else
    {
      RCLCPP_WARN(
          get_node()->get_logger(),
          "configure_gpio service: INVALID BIT TOP (%d) or INVALID MODE REQUEST. "
          "Please select Bit Top within acceptable range of IO interfaces (or) "
          "Please select one of the following modes: WRITE_OUT, READ_OUT, READ_IN.",
          req->bitid);
    }

    return res->success;
  }

  void MelfaGPIOController::commandGPIOCallback(const melfa_msgs::msg::GpioCommand::SharedPtr io_cmd_)
  {
    /**
     * @brief GPIO command callback method for MelfaGPIOController class
     *
     * This method binds to gpio_command_subscriber_. The command is validated here (non-realtime)
     * and queued; update() writes it to the command interfaces.
     *
     * @param io_cmd_ The message containing IO interface configuration parameters
     */

    // Read the epoch before checking the activation state, so a command racing a deactivation is dropped.
    const uint32_t epoch = epoch_.load();
    const int ctrl_type = active_ctrl_type_.load();
    if (ctrl_type < 1 || ctrl_type > 3)
    {
      RCLCPP_WARN(get_node()->get_logger(), "gpio_command subscriber: controller is not active, command ignored.");
      return;
    }
    const std::vector<long int> & ctrl_limits = io_limit_tables_[static_cast<std::size_t>(ctrl_type - 1)];

    auto commandGPIO = [&](GpioIdentifier identifier, long int ctrl_limit)
    {
      auto cmdType = [](const std::string &typeSendRecv) -> double
      {
        return (typeSendRecv == "MXT_IO_NULL") ? 0.0 : (typeSendRecv == "MXT_IO_OUT") ? 1.0
                                                   : (typeSendRecv == "MXT_IO_IN")    ? 2.0
                                                                                      : 3.0;
      };

      int limit_mask_ = (1 << std::min(16, static_cast<int>(ctrl_limit - io_cmd_->bitid) + 1)) - 1;

      double recvType = cmdType(io_cmd_->bit_recv_type);
      double sendType = cmdType(io_cmd_->bit_send_type);

      if (recvType != 3.0 && sendType != 3.0)
      {
        queueIoCommand(
            identifier,
            {static_cast<double>(io_cmd_->bitid), static_cast<double>(io_cmd_->bitmask & limit_mask_), recvType,
             sendType, static_cast<double>(io_cmd_->bitdata)},
            epoch);
      }
      else
      {
        RCLCPP_WARN(
            get_node()->get_logger(),
            "gpio_command publisher: INVALID SEND/RECEIVE REQUEST. "
            "Please select one of the following for receive and send type: "
            "[MXT_IO_IN, MXT_IO_NULL] to read input (or) "
            "[MXT_IO_OUT, MXT_IO_OUT] to read/write output");
      }
    };

    if (io_cmd_->bitid >= ctrl_limits[0] && io_cmd_->bitid <= ctrl_limits[1])
    {
      commandGPIO(GpioIdentifier::hand_io_, ctrl_limits[1]);
    }
    else if (io_cmd_->bitid >= ctrl_limits[2] && io_cmd_->bitid <= ctrl_limits[3])
    {
      commandGPIO(GpioIdentifier::plc_link_io_, ctrl_limits[3]);
    }
    else if (((io_cmd_->bit_recv_type == "MXT_IO_IN" && io_cmd_->bit_send_type == "MXT_IO_NULL") &&
              ((io_cmd_->bitid >= ctrl_limits[4] && io_cmd_->bitid <= ctrl_limits[5]) ||
               (io_cmd_->bitid >= ctrl_limits[6] && io_cmd_->bitid <= ctrl_limits[7]))) ||
             ((io_cmd_->bit_recv_type == "MXT_IO_OUT" && io_cmd_->bit_send_type == "MXT_IO_OUT") &&
              ((io_cmd_->bitid >= ctrl_limits[8] && io_cmd_->bitid <= ctrl_limits[9]) ||
               (io_cmd_->bitid >= ctrl_limits[10] && io_cmd_->bitid <= ctrl_limits[11]))))
    {
      commandGPIO(GpioIdentifier::safety_io_, ctrl_limits[7]);
    }
    else if (io_cmd_->bitid >= ctrl_limits[12] && io_cmd_->bitid <= ctrl_limits[13])
    {
      commandGPIO(GpioIdentifier::io_unit_, ctrl_limits[13]);
    }
    else if (io_cmd_->bitid >= ctrl_limits[14] && io_cmd_->bitid <= ctrl_limits[15])
    {
      commandGPIO(GpioIdentifier::misc1_io_, ctrl_limits[15]);
    }
    else if (io_cmd_->bitid >= ctrl_limits[16] && io_cmd_->bitid <= ctrl_limits[17])
    {
      commandGPIO(GpioIdentifier::misc2_io_, ctrl_limits[17]);
    }
    else if (io_cmd_->bitid >= ctrl_limits[18] && io_cmd_->bitid <= ctrl_limits[19])
    {
      commandGPIO(GpioIdentifier::misc3_io_, ctrl_limits[19]);
    }
    else
    {
      RCLCPP_WARN(
          get_node()->get_logger(),
          "gpio_command publisher: INVALID BIT TOP (%d) or INVALID SEND/RECEIVE TYPE. "
          "Please select one of the following for receive and send type: "
          "[MXT_IO_IN, MXT_IO_NULL] to read input (or) "
          "[MXT_IO_OUT, MXT_IO_OUT] to read/write output",
          io_cmd_->bitid);
    }
  }

  bool MelfaGPIOController::configControlMode(melfa_msgs::srv::ModeConfigure::Request::SharedPtr req,
                                              melfa_msgs::srv::ModeConfigure::Response::SharedPtr res)
  {
    /**
     * @brief Control mode configuration method for MelfaGPIOController class
     *
     * This is a binding method for configure_mode_srv_ service. The request is queued;
     * update() writes it to the io_control_mode command interface.
     *
     * @param req The request containing control mode configuration
     * @param res The response with the result of the configuration service.
     * @returns true if the request was accepted else false
     */
    res->success = false;

    // Read the epoch before checking the activation state, so a request racing a deactivation is dropped.
    const uint32_t epoch = epoch_.load();
    const int ctrl_type = active_ctrl_type_.load();
    if (ctrl_type < 1 || ctrl_type > 3)
    {
      RCLCPP_WARN(get_node()->get_logger(), "configure_mode service: controller is not active, request rejected.");
      return res->success;
    }

    std::string control_mode_binary_ = std::to_string(req->misc3_io_interface) +
                                       std::to_string(req->misc2_io_interface) +
                                       std::to_string(req->misc1_io_interface) +
                                       std::to_string(req->io_unit_interface) +
                                       std::to_string(req->safety_io_interface) +
                                       std::to_string(req->plc_link_io_interface) +
                                       std::to_string(req->hand_io_interface);

    int control_mode_int_ = static_cast<int>(std::bitset<7>(control_mode_binary_).to_ulong());

    if (control_mode_int_ <= 0b1111111)
    {
      queueModeCommand(static_cast<double>(control_mode_int_), epoch);
      res->success = true;
    }

    return res->success;
  }

  controller_interface::CallbackReturn MelfaGPIOController::on_activate(
      const rclcpp_lifecycle::State & /*previous_state*/)
  {
    /**
     * @brief activation method for MelfaGPIOController class
     *
     * This method selects the IO limits from io_limits.yaml based on the controller type
     * reported by the ctrl/ctrl_type state interface.
     *
     * @param previous_state lifecycle state object representing state before current state
     * @returns CallbackReturn::SUCCESS if limits are retrieved
     * @returns CallbackReturn::ERROR if the interfaces are missing, the controller type is not
     *          1 (R), 2 (Q) or 3 (D), or the limits for that type are missing
     */
    auto logger = get_node()->get_logger();

    if (state_interfaces_.size() < kNumInterfaces || command_interfaces_.size() < kNumInterfaces)
    {
      RCLCPP_ERROR(
          logger,
          "Cannot activate: expected at least %zu state and %zu command interfaces, got %zu and %zu. "
          "Check the *_state_interfaces / *_command_interfaces parameters.",
          kNumInterfaces, kNumInterfaces, state_interfaces_.size(), command_interfaces_.size());
      return LifecycleNodeInterface::CallbackReturn::ERROR;
    }

    const std::optional<double> ctrl_type_value = readState(GpioIdentifier::ctrl_type);
    if (!ctrl_type_value)
    {
      RCLCPP_ERROR(
          logger, "Cannot activate: state interface '%s' has no valid value (expected 1=R, 2=Q or 3=D).",
          state_interfaces_[GpioIdentifier::ctrl_type].get_name().c_str());
      return LifecycleNodeInterface::CallbackReturn::ERROR;
    }

    int ctrl_type = 0;
    if (*ctrl_type_value == 1.0)
      ctrl_type = 1;
    else if (*ctrl_type_value == 2.0)
      ctrl_type = 2;
    else if (*ctrl_type_value == 3.0)
      ctrl_type = 3;

    if (ctrl_type == 0)
    {
      RCLCPP_ERROR(
          logger, "Cannot activate: invalid controller type %f on '%s' (expected 1=R, 2=Q or 3=D).",
          *ctrl_type_value, state_interfaces_[GpioIdentifier::ctrl_type].get_name().c_str());
      return LifecycleNodeInterface::CallbackReturn::ERROR;
    }

    const std::vector<long int> & ctrl_limits = io_limit_tables_[static_cast<std::size_t>(ctrl_type - 1)];
    if (ctrl_limits.size() < kNumCtrlLimits)
    {
      RCLCPP_ERROR(
          logger, "Cannot activate: io_limits.yaml has %zu limits for controller type %c (expected %zu).",
          ctrl_limits.size(), "RQD"[ctrl_type - 1], kNumCtrlLimits);
      return LifecycleNodeInterface::CallbackReturn::ERROR;
    }

    invalidatePendingCommands();
    active_ctrl_type_.store(ctrl_type);

    return LifecycleNodeInterface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn MelfaGPIOController::on_deactivate(
      const rclcpp_lifecycle::State & /*previous_state*/)
  {
    /**
     * @brief deactivation method for MelfaGPIOController class
     *
     * This method stops accepting new requests and discards queued commands. Publishers,
     * the subscription and the services stay alive so the controller can be reactivated;
     * they are released in on_cleanup.
     *
     * @param previous_state lifecycle state object representing state before current state
     * @returns CallbackReturn::SUCCESS
     */
    active_ctrl_type_.store(0);
    invalidatePendingCommands();
    return LifecycleNodeInterface::CallbackReturn::SUCCESS;
  }

  void MelfaGPIOController::releaseRosInterfaces()
  {
    gpio_command_subscriber_.reset();
    configure_gpio_srv_.reset();
    configure_mode_srv_.reset();
    hand_io_state_publisher_.reset();
    plc_link_io_state_publisher_.reset();
    safety_io_state_publisher_.reset();
    io_unit_state_publisher_.reset();
    misc1_io_state_publisher_.reset();
    misc2_io_state_publisher_.reset();
    misc3_io_state_publisher_.reset();
    controller_type_publisher_.reset();
    control_mode_publisher_.reset();
  }

  controller_interface::CallbackReturn MelfaGPIOController::on_cleanup(
      const rclcpp_lifecycle::State & /*previous_state*/)
  {
    /**
     * @brief cleanup method for MelfaGPIOController class
     *
     * This method releases all IO state publishers, the GPIO command subscription and the configuration services
     *
     * @param previous_state lifecycle state object representing state before current state
     * @returns CallbackReturn::SUCCESS if resets are done
     * @returns CallbackReturn::ERROR if exception is raised
     */
    try
    {
      active_ctrl_type_.store(0);
      releaseRosInterfaces();
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Exception in on_cleanup: %s", e.what());
      return LifecycleNodeInterface::CallbackReturn::ERROR;
    }
    catch (...)
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Unknown exception in on_cleanup");
      return LifecycleNodeInterface::CallbackReturn::ERROR;
    }
    return LifecycleNodeInterface::CallbackReturn::SUCCESS;
  }

} // namespace melfa_io_controllers

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(melfa_io_controllers::MelfaGPIOController, controller_interface::ControllerInterface)
