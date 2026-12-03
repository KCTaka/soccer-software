// Copyright 2026 Your Organization Name
// MitImpedanceController: the sole owner of the five-field MIT tuple (ADR-001-02).
//
// Claims all five command interfaces for every controlled joint. Stiffness and damping are
// per-joint parameters (`kp`, `kd`): a learned policy is trained against specific gains.
// HumanoidActuatorSystem::prepare_command_mode_switch rejects a switch that
// starts or stops part of any joint's tuple, and its write() sends this
// controller's command only while every joint's tuple is owned.
//
// update() reads one reference from the SPSC buffer and writes all five
// fields for all joints. No ROS, no allocation, no logging, no filesystem.
#ifndef HUMANOID_MIT_CONTROLLER__MIT_CONTROLLER_HPP_
#define HUMANOID_MIT_CONTROLLER__MIT_CONTROLLER_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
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

  // --- The 200 Hz loop. No ROS, no allocation, no logging. ---
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  /// A reference, or why a message gives none. (std::expected is C++23.)
  using ReferenceOrError = std::variant<ReferenceFrame, std::string>;

  /// Builds the full interface name: "joint_name/suffix".
  static std::string interface_name(
    const std::string & joint, std::string_view suffix);

  /// The reference `msg` gives this controller's joints, matched by name, or why it gives none: a
  /// joint missing, named twice or without a position. Other joints' names are ignored, and a
  /// velocity or effort that `msg` leaves out is zero.
  ReferenceOrError make_reference(const sensor_msgs::msg::JointState & msg) const;

  /// Joint j's tuple: these targets with this controller's gains.
  transport::JointCommand joint_command(
    std::size_t j, double position, double velocity, double effort) const;

  // --- Parameters ---
  std::unique_ptr<mit_controller_parameters::ParamListener> parameters_;
  std::vector<std::string> joint_names_;
  // One gain per joint, in joint_names_ order, resolved at configure from `kp`/`kd` (or their
  // defaults). Every reference carries them, the activation hold included.
  std::vector<double> kp_;
  std::vector<double> kd_;

  // Interface handles, ordered: [joint0/pos, joint0/vel, ..., jointN/damping]
  // The framework assigns them in the order returned by
  // command_interface_configuration(). We store indices for fast access.
  std::size_t num_joints_{0U};

  // --- Non-real-time reference ingress ---
  // Held by the reference callback and by every transition that sets ref_sub_ or what the callback
  // reads: resetting a subscription does not wait for its callback, which the executor may already
  // run on another thread. update() never takes it.
  std::mutex reference_mutex_;
  ReferenceBuffer reference_buffer_;
  // Rate-limits the callback's warnings. Steady, because ROS time can stand still or step back.
  rclcpp::Clock log_clock_{RCL_STEADY_TIME};
  // Declared after everything its callback uses (joints, gains, the mutex, reference_buffer_,
  // log_clock_): members are destroyed in reverse order, so the subscription is torn down first.
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr ref_sub_;
};

}  // namespace humanoid::control

#endif  // HUMANOID_MIT_CONTROLLER__MIT_CONTROLLER_HPP_
