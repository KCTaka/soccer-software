// Copyright 2026 Your Organization Name

#include "humanoid_mit_controller/mit_controller.hpp"

#include <format>
#include <span>

#include <algorithm>
#include <bitset>
#include <cmath>
#include <string>
#include <utility>
#include <variant>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "humanoid_mit_controller/mit_controller_parameters.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace humanoid::control
{

namespace
{

constexpr int kRejectionLogPeriodMs = 1000;

double value_or_zero(std::span<const double> values, std::size_t i)
{
  return i < values.size() ? values[i] : 0.0;
}

}  // namespace

MitImpedanceController::MitImpedanceController() = default;
MitImpedanceController::~MitImpedanceController() = default;

// ---------------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------------

controller_interface::CallbackReturn MitImpedanceController::on_init()
{
  try {
    param_listener_ = std::make_unique<mit_controller_parameters::ParamListener>(get_node());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "on_init: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MitImpedanceController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  const auto ros = param_listener_->get_params();
  if (ros.joints.size() > transport::kMaxJoints) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "on_configure: %zu joints exceeds kMaxJoints=%zu",
      ros.joints.size(), transport::kMaxJoints);
    return controller_interface::CallbackReturn::ERROR;
  }

  // The schema declares and requires both gains for every joint in `joints`.
  std::vector<double> kp;
  std::vector<double> kd;
  for (const auto & joint : ros.joints) {
    const auto & gains = ros.gains.joints_map.at(joint);
    for (const auto & [name, gain] : {std::pair{"kp", gains.kp}, std::pair{"kd", gains.kd}}) {
      if (!std::isfinite(gain) || gain < 0.0) {
        RCLCPP_ERROR(
          get_node()->get_logger(), "on_configure: gains.%s.%s must be finite and non-negative, "
          "got %f", joint.c_str(), name, gain);
        return controller_interface::CallbackReturn::ERROR;
      }
    }
    kp.push_back(gains.kp);
    kd.push_back(gains.kd);
  }
  // Only a complete, checked set replaces the last one. A callback still running from the last
  // configuration keeps that input alive and publishes into its buffer, which nothing reads.
  input_ = std::make_shared<ReferenceInput>(
    Parameters{.joint_names = ros.joints, .kp = std::move(kp), .kd = std::move(kd)});
  ref_sub_ = get_node()->create_subscription<sensor_msgs::msg::JointState>(
    "~/joint_references", rclcpp::QoS(1).best_effort(),
    [input = input_, logger = get_node()->get_logger()](const sensor_msgs::msg::JointState & msg) {
      const auto reference = make_reference(input->parameters, msg);
      if (const auto * error = std::get_if<std::string>(&reference)) {
        RCLCPP_WARN_THROTTLE(
          logger, input->log_clock, kRejectionLogPeriodMs,
          "Dropped a reference that %s; the previous one stays in force", error->c_str());
        return;
      }
      input->buffer.publish(std::get<ReferenceFrame>(reference));
    });

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MitImpedanceController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  const Parameters & parameters = input_->parameters;
  const std::size_t joints = parameters.joint_names.size();
  const std::size_t commands = joints * transport::kMitFields.size();
  if (command_interfaces_.size() != commands || state_interfaces_.size() != joints) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "on_activate: expected %zu command and %zu state interfaces, got %zu and %zu",
      commands, joints, command_interfaces_.size(), state_interfaces_.size());
    return controller_interface::CallbackReturn::ERROR;
  }

  // Until the first reference arrives, hold the measured pose with this controller's gains: a
  // zero-gain hold is limp, and a limp joint under load sags. This also drops any reference
  // published before activation.
  ReferenceFrame hold{};
  for (std::size_t j = 0U; j < joints; ++j) {
    const auto position = state_interfaces_[j].get_optional();
    if (!position || !std::isfinite(*position)) {
      RCLCPP_ERROR(
        get_node()->get_logger(), "on_activate: no measured position for '%s'",
        parameters.joint_names[j].c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
    hold.joints[j] = joint_command(parameters, j, *position, 0.0, 0.0);
  }
  input_->buffer.reset(hold);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MitImpedanceController::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  ref_sub_.reset();
  input_.reset();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MitImpedanceController::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Back to unconfigured without on_cleanup().
  ref_sub_.reset();
  input_.reset();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MitImpedanceController::on_shutdown(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  return controller_interface::CallbackReturn::SUCCESS;
}

// ---------------------------------------------------------------------------
// Interface configuration
// ---------------------------------------------------------------------------

controller_interface::InterfaceConfiguration
MitImpedanceController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  if (!input_) {
    return config;
  }
  config.names.reserve(input_->parameters.joint_names.size() * transport::kMitFields.size());
  for (const auto & joint : input_->parameters.joint_names) {
    for (const auto & field : transport::kMitFields) {
      config.names.push_back(interface_name(joint, field.name));
    }
  }
  return config;
}

controller_interface::InterfaceConfiguration
MitImpedanceController::state_interface_configuration() const
{
  // Each joint's position, for the hold on_activate() commands.
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  if (!input_) {
    return config;
  }
  config.names.reserve(input_->parameters.joint_names.size());
  for (const auto & joint : input_->parameters.joint_names) {
    config.names.push_back(interface_name(joint, hardware_interface::HW_IF_POSITION));
  }
  return config;
}

// ---------------------------------------------------------------------------
// The 200 Hz loop
// ---------------------------------------------------------------------------

controller_interface::return_type MitImpedanceController::update(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // on_activate() seeds the buffer, so it is never empty while the controller is active.
  const auto reference = input_->buffer.read();
  if (!reference) {
    return controller_interface::return_type::ERROR;
  }

  // Command interfaces are ordered: [joint0/pos, joint0/vel, ..., jointN/damping]
  const std::size_t joints = input_->parameters.joint_names.size();
  for (std::size_t j = 0U; j < joints; ++j) {
    const std::size_t base = j * transport::kMitFields.size();
    for (std::size_t f = 0U; f < transport::kMitFields.size(); ++f) {
      const double value = reference->joints[j].*transport::kMitFields[f].member;
      if (!command_interfaces_[base + f].set_value(value)) {
        return controller_interface::return_type::ERROR;
      }
    }
  }

  return controller_interface::return_type::OK;
}

// ---------------------------------------------------------------------------
// Private helpers
// ---------------------------------------------------------------------------

std::string MitImpedanceController::interface_name(
  const std::string & joint, std::string_view suffix)
{
  std::string s;
  s.reserve(joint.size() + 1U + suffix.size());
  s += joint;
  s += '/';
  s += suffix;
  return s;
}

MitImpedanceController::ReferenceOrError MitImpedanceController::make_reference(
  const Parameters & parameters, const sensor_msgs::msg::JointState & msg)
{
  const auto & joint_names = parameters.joint_names;
  ReferenceFrame frame{};
  std::bitset<transport::kMaxJoints> named;
  for (std::size_t i = 0U; i < msg.name.size(); ++i) {
    const auto joint = std::ranges::find(joint_names, msg.name[i]);
    if (joint == joint_names.end()) {
      continue;
    }
    const auto j = static_cast<std::size_t>(joint - joint_names.begin());
    if (named.test(j)) {
      return std::format("names '{}' twice", msg.name[i]);
    }
    if (i >= msg.position.size()) {
      return std::format("has no position for '{}'", msg.name[i]);
    }
    named.set(j);
    frame.joints[j] = joint_command(
      parameters, j, msg.position[i], value_or_zero(msg.velocity, i), value_or_zero(msg.effort, i));
  }
  for (std::size_t j = 0U; j < joint_names.size(); ++j) {
    if (!named.test(j)) {
      return std::format("lacks '{}'", joint_names[j]);
    }
  }
  return frame;
}

transport::JointCommand MitImpedanceController::joint_command(
  const Parameters & parameters, std::size_t j, double position, double velocity, double effort)
{
  return {
    .position_rad = position,
    .velocity_rad_s = velocity,
    .effort_nm = effort,
    .stiffness_nm_rad = parameters.kp[j],
    .damping_nm_s_rad = parameters.kd[j],
  };
}

}  // namespace humanoid::control

PLUGINLIB_EXPORT_CLASS(
  humanoid::control::MitImpedanceController,
  controller_interface::ControllerInterface)
