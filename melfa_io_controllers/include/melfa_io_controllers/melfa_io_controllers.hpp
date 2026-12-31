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
  
#ifndef MELFA_IO__CONTROLLER_HPP_
#define MELFA_IO__CONTROLLER_HPP_

// Include headers for MELFA and ros2_control interfaces
#include "controller_interface/controller_interface.hpp"
#include "melfa_io_controllers/visibility_control.h"


// Melfa message service interfaces
#include "melfa_msgs/srv/gpio_configure.hpp"
#include "melfa_msgs/srv/mode_configure.hpp"

#include "melfa_msgs/msg/gpio_state.hpp"
#include "melfa_msgs/msg/gpio_command.hpp"
#include "melfa_msgs/msg/controller_type.hpp"
#include "melfa_msgs/msg/control_mode.hpp"
#include "std_msgs/msg/string.hpp"

// Lock-free (on the realtime side) handoff of commands from ROS callbacks to update()
#include "realtime_tools/realtime_buffer.hpp"

// Include headers for system libraries
#include "yaml-cpp/yaml.h"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include <array>
#include <atomic>
#include <bitset>
#include <cstdint>
#include <optional>

namespace melfa_io_controllers
{

enum GpioIdentifier
{
  hand_io_ = 0,
  plc_link_io_ = 5,
  safety_io_ = 10,
  io_unit_ = 15,
  misc1_io_=20,
  misc2_io_=25,
  misc3_io_=30,
  control_mode_io = 35,
  ctrl_type = 36,
};

// Number of 5-interface IO groups (hand, plc_link, safety, io_unit, misc1, misc2, misc3)
constexpr std::size_t kNumIoGroups = 7;
// Interfaces per IO group
constexpr std::size_t kIoGroupSize = 5;
// Minimum number of state/command interfaces the controller indexes into (0..36)
constexpr std::size_t kNumInterfaces = GpioIdentifier::ctrl_type + 1;
// Number of entries in each io_limits.yaml row
constexpr std::size_t kNumCtrlLimits = 20;

// Command for one IO group, produced by a ROS callback and applied in update().
// values[] is in command interface order: bit_id, bit_mask, bit_recv_type, bit_send_type, output_data
struct PendingIoCommand
{
  uint64_t seq{0};    // 0 = no command; strictly increasing otherwise
  uint32_t epoch{0};  // activation epoch the command was accepted in
  std::array<double, kIoGroupSize> values{};
};

// Binary IO control mode command, produced by configure_mode and applied in update()
struct PendingModeCommand
{
  uint64_t seq{0};
  uint32_t epoch{0};
  double value{0.0};
};

class MelfaGPIOController : public controller_interface::ControllerInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(MelfaGPIOController)

  MELFA_IO_CONTROLLERS_PUBLIC
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  MELFA_IO_CONTROLLERS_PUBLIC
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  MELFA_IO_CONTROLLERS_PUBLIC
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  MELFA_IO_CONTROLLERS_PUBLIC
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

  MELFA_IO_CONTROLLERS_PUBLIC
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  MELFA_IO_CONTROLLERS_PUBLIC
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  MELFA_IO_CONTROLLERS_PUBLIC
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

  MELFA_IO_CONTROLLERS_PUBLIC
  CallbackReturn on_init() override;

  const std::array<uint16_t, 3> hand_io_mode_{0xFFFF, 0x0, 0X0};
  const std::array<uint16_t, 3> plc_link_io_mode_{0xFFFF, 0x0, 0X0};
  const std::array<uint16_t, 3> safety_io_mode{0x0, 0x0, 0X0};
  const std::array<uint16_t, 3> io_unit_mode_{0xFFFF, 0x0, 0X0};
  const std::array<uint16_t, 3> misc1_io_mode_{0xFFFF, 0x0, 0X0};
  const std::array<uint16_t, 3> misc2_io_mode_{0xFFFF, 0x0, 0X0};
  const std::array<uint16_t, 3> misc3_io_mode_{0xFFFF, 0x0, 0X0};

  
private:
  std::vector<std::string> hand_io_state_interfaces_;
  std::vector<std::string> plc_link_io_state_interfaces_;
  std::vector<std::string> safety_io_state_interfaces_;
  std::vector<std::string> io_unit_state_interfaces_;
  std::vector<std::string> misc1_io_state_interfaces_;
  std::vector<std::string> misc2_io_state_interfaces_;
  std::vector<std::string> misc3_io_state_interfaces_;
  std::vector<std::string> misc_io_state_interfaces_;

  std::vector<std::string> hand_io_command_interfaces_;
  std::vector<std::string> plc_link_io_command_interfaces_;
  std::vector<std::string> safety_io_command_interfaces_;
  std::vector<std::string> io_unit_command_interfaces_;
  std::vector<std::string> misc1_io_command_interfaces_;
  std::vector<std::string> misc2_io_command_interfaces_;
  std::vector<std::string> misc3_io_command_interfaces_;
  std::vector<std::string> misc_io_command_interfaces_;

  YAML::Node io_limits_;

  bool configGpio(melfa_msgs::srv::GpioConfigure::Request::SharedPtr req, melfa_msgs::srv::GpioConfigure::Response::SharedPtr res);

  bool configControlMode(melfa_msgs::srv::ModeConfigure::Request::SharedPtr req, melfa_msgs::srv::ModeConfigure::Response::SharedPtr res);


  void commandGPIOCallback(const melfa_msgs::msg::GpioCommand::SharedPtr gpio_msg);

  // Non-realtime side: queue a command for an IO group / the control mode (called from ROS callbacks)
  void queueIoCommand(GpioIdentifier identifier, const std::array<double, kIoGroupSize> & values, uint32_t epoch);
  void queueModeCommand(double value, uint32_t epoch);

  // Realtime side helpers used by update()
  std::optional<double> readState(std::size_t index) const;
  void applyPendingCommands(const std::optional<unsigned long> & control_mode);

  // Drops all queued commands (by moving to a new epoch) and returns the new epoch
  uint32_t invalidatePendingCommands();

  void releaseRosInterfaces();

  // IO limit tables for controller types R (index 0), Q (1) and D (2), loaded from io_limits.yaml in on_init
  std::array<std::vector<long int>, 3> io_limit_tables_;

  // Controller type selected in on_activate (1=R, 2=Q, 3=D); 0 while the controller is not active.
  // ROS callbacks reject requests while this is 0.
  std::atomic<int> active_ctrl_type_{0};

  // Activation epoch. Bumped in on_activate/on_deactivate so commands queued before a lifecycle
  // transition are never applied after it.
  std::atomic<uint32_t> epoch_{0};

  // Sequence number for queued commands (non-realtime writers only)
  std::atomic<uint64_t> next_seq_{1};

  // Handoff buffers: written by ROS callbacks, read by update()
  std::array<realtime_tools::RealtimeBuffer<PendingIoCommand>, kNumIoGroups> pending_io_cmds_;
  realtime_tools::RealtimeBuffer<PendingModeCommand> pending_mode_cmd_;

  // Last sequence number applied (or discarded) per buffer; realtime side only
  std::array<uint64_t, kNumIoGroups> applied_io_seq_{};
  uint64_t applied_mode_seq_{0};

protected:
  // GPIO command message
  std::shared_ptr<melfa_msgs::msg::GpioCommand> io_cmd_;

  // IO interface state publishers
  std::shared_ptr<rclcpp::Publisher<melfa_msgs::msg::GpioState>> hand_io_state_publisher_;
  std::shared_ptr<rclcpp::Publisher<melfa_msgs::msg::GpioState>> plc_link_io_state_publisher_;
  std::shared_ptr<rclcpp::Publisher<melfa_msgs::msg::GpioState>> safety_io_state_publisher_;
  std::shared_ptr<rclcpp::Publisher<melfa_msgs::msg::GpioState>> io_unit_state_publisher_;
  std::shared_ptr<rclcpp::Publisher<melfa_msgs::msg::GpioState>> misc1_io_state_publisher_;
  std::shared_ptr<rclcpp::Publisher<melfa_msgs::msg::GpioState>> misc2_io_state_publisher_;
  std::shared_ptr<rclcpp::Publisher<melfa_msgs::msg::GpioState>> misc3_io_state_publisher_;


  // Melfa Controller type publisher
  std::shared_ptr<rclcpp::Publisher<melfa_msgs::msg::ControllerType>> controller_type_publisher_;

  // Binary IO control mode publisher
  std::shared_ptr<rclcpp::Publisher<melfa_msgs::msg::ControlMode>> control_mode_publisher_;

  // IO interface state messages
  melfa_msgs::msg::GpioState hand_gpio_msg_; 
  melfa_msgs::msg::GpioState plc_link_gpio_msg_; 
  melfa_msgs::msg::GpioState safety_gpio_msg_;
  melfa_msgs::msg::GpioState io_unit_gpio_msg_;
  melfa_msgs::msg::GpioState misc1_gpio_msg_;
  melfa_msgs::msg::GpioState misc2_gpio_msg_;
  melfa_msgs::msg::GpioState misc3_gpio_msg_;



  // Melfa Controller type message 
  melfa_msgs::msg::ControllerType ctrl_type_msg;
 
  // Melfa Binary IO control mode message
  melfa_msgs::msg::ControlMode io_control_mode;

  // GPIO command subscriber
  rclcpp::Subscription<melfa_msgs::msg::GpioCommand>::SharedPtr gpio_command_subscriber_;

  // GPIO configuration service 
  rclcpp::Service<melfa_msgs::srv::GpioConfigure>::SharedPtr configure_gpio_srv_;

  // GPIO binary control mode service
  rclcpp::Service<melfa_msgs::srv::ModeConfigure>::SharedPtr configure_mode_srv_;

  unsigned int control_mode_config_{0};
  std::string robot_prefix_;

};
}  // namespace melfa_io_controllers

#endif  // MELFA_IO__CONTROLLER_HPP_