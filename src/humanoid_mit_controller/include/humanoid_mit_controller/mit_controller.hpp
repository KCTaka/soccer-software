// Copyright 2026 Your Organization Name
// MitImpedanceController: the sole owner of every controlled joint's five-field MIT tuple
// (ADR-001-02). HumanoidActuatorSystem rejects a switch that starts or stops part of a tuple, and
// sends this controller's command only while it owns every joint's tuple.
#ifndef HUMANOID_MIT_CONTROLLER__MIT_CONTROLLER_HPP_
#define HUMANOID_MIT_CONTROLLER__MIT_CONTROLLER_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include <rclcpp/clock.hpp>
#include <rclcpp/subscription.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "controller_interface/controller_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "humanoid_mit_controller/reference_buffer.hpp"
#include "humanoid_transport/batch_types.hpp"

namespace humanoid::control
{

namespace mit_controller_parameters
{
class ParamListener;  // generated from src/mit_controller_parameters.yaml
}  // namespace mit_controller_parameters

class MitImpedanceController : public controller_interface::ControllerInterface
{
public:
  MitImpedanceController();
  ~MitImpedanceController() override;

  // --- Lifecycle ---
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

  // --- Interface configuration ---
  controller_interface::InterfaceConfiguration command_interface_configuration()
  const override;
  controller_interface::InterfaceConfiguration state_interface_configuration()
  const override;

  // --- Real-time loop: no ROS, no allocation, no logging ---
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  /// A reference, or why a message gives none. (std::expected is C++23.)
  using ReferenceOrError = std::variant<ReferenceFrame, std::string>;

  /// The checked ROS parameters, as plain values.
  struct Parameters
  {
    std::vector<std::string> joint_names;  // the `joints` parameter
    std::vector<double> kp;  // N*m/rad, in joint_names order
    std::vector<double> kd;  // N*m*s/rad, in joint_names order
  };

  /// Everything the reference callback touches, one per configuration. The callback holds its own
  /// reference, so one still running after cleanup never reads the controller. It is the buffer's
  /// only producer because the node's default callback group is mutually exclusive.
  struct ReferenceInput
  {
    Parameters parameters;
    ReferenceBuffer buffer;
    rclcpp::Clock log_clock{RCL_STEADY_TIME};  // ROS time can stand still or step back
  };

  /// Builds the full interface name: "joint_name/suffix".
  static std::string interface_name(
    const std::string & joint, std::string_view suffix);

  /// The reference `msg` gives this controller's joints, matched by name, or why it gives none: a
  /// joint missing, named twice or without a position. Other joints' names are ignored, and a
  /// velocity or effort that `msg` leaves out is zero.
  static ReferenceOrError make_reference(
    const Parameters & parameters, const sensor_msgs::msg::JointState & msg);

  /// Joint j's tuple: these targets with joint j's gains from `parameters`.
  static transport::JointCommand joint_command(
    const Parameters & parameters, std::size_t j, double position, double velocity, double effort);

  // --- Parameters ---
  std::unique_ptr<mit_controller_parameters::ParamListener> param_listener_;

  // --- Reference ingress ---
  // Null while unconfigured. Only on_configure(), on_cleanup() and on_error() write it, and never
  // while update() or on_activate() runs.
  std::shared_ptr<ReferenceInput> input_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr ref_sub_;
};

}  // namespace humanoid::control

#endif  // HUMANOID_MIT_CONTROLLER__MIT_CONTROLLER_HPP_
