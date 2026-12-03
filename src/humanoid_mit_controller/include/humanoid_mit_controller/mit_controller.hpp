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

#include <span>

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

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
  /// Builds the full interface name: "joint_name/suffix".
  static std::string interface_name(
    const std::string & joint, std::string_view suffix);

  /// A reference for the first `joint_count` joints with this controller's gains. Joint i targets
  /// positions[i], velocities[i] and efforts[i], or zero where a span is shorter: a JointState may
  /// leave any of them shorter than its names, or empty.
  ReferenceFrame make_reference(
    transport::CycleSequence sequence, std::size_t joint_count, std::span<const double> positions,
    std::span<const double> velocities, std::span<const double> efforts) const;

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
  transport::CycleSequence ref_sequence_{0};
  ReferenceBuffer reference_buffer_;
  // Declared after everything its callback captures (gains, joint count,
  // ref_sequence_, reference_buffer_): members are destroyed in reverse
  // order, so the subscription is torn down before the state it writes.
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr ref_sub_;
};

}  // namespace humanoid::control

#endif  // HUMANOID_MIT_CONTROLLER__MIT_CONTROLLER_HPP_
