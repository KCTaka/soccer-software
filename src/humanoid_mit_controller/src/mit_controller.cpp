// Copyright 2026 Your Organization Name

#include "humanoid_mit_controller/mit_controller.hpp"

#include <span>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <variant>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "humanoid_mit_controller/gains.hpp"
#include "humanoid_mit_controller/mit_controller_parameters.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace humanoid::control
{

namespace
{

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
    parameters_ = std::make_unique<mit_controller_parameters::ParamListener>(get_node());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "on_init: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MitImpedanceController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  const auto parameters = parameters_->get_params();
  if (parameters.joints.size() > transport::kMaxJoints) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "on_configure: %zu joints exceeds kMaxJoints=%zu",
      parameters.joints.size(), transport::kMaxJoints);
    return controller_interface::CallbackReturn::ERROR;
  }
  joint_names_ = parameters.joints;
  num_joints_ = joint_names_.size();

  const auto kp = resolve_gains("kp", parameters.kp, parameters.default_kp, num_joints_);
  const auto kd = resolve_gains("kd", parameters.kd, parameters.default_kd, num_joints_);
  for (const auto * result : {&kp, &kd}) {
    if (const auto * error = std::get_if<std::string>(result)) {
      RCLCPP_ERROR(get_node()->get_logger(), "on_configure: %s", error->c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  kp_ = std::get<std::vector<double>>(kp);
  kd_ = std::get<std::vector<double>>(kd);

  // Non-RT subscription. Callback runs on executor thread, writes to SPSC buffer.
  ref_sub_ = get_node()->create_subscription<sensor_msgs::msg::JointState>(
    "~/joint_references", rclcpp::QoS(1).best_effort(),
    [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
      reference_buffer_.publish(make_reference(
        ++ref_sequence_, std::min(msg->name.size(), num_joints_), msg->position, msg->velocity,
        msg->effort));
    });

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MitImpedanceController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  const std::size_t commands = num_joints_ * transport::kMitFields.size();
  if (command_interfaces_.size() != commands || state_interfaces_.size() != num_joints_) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "on_activate: expected %zu command and %zu state interfaces, got %zu and %zu",
      commands, num_joints_, command_interfaces_.size(), state_interfaces_.size());
    return controller_interface::CallbackReturn::ERROR;
  }

  std::array<double, transport::kMaxJoints> positions{};
  for (std::size_t j = 0U; j < num_joints_; ++j) {
    const auto position = state_interfaces_[j].get_optional();
    if (!position || !std::isfinite(*position)) {
      RCLCPP_ERROR(
        get_node()->get_logger(), "on_activate: no measured position for '%s'",
        joint_names_[j].c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
    positions[j] = *position;
  }
  // Until the first reference arrives, hold the measured pose with this controller's gains: a
  // zero-gain hold is limp, and a limp joint under load sags. This also drops any reference
  // published before activation.
  reference_buffer_.reset(
    make_reference(0U, num_joints_, std::span{positions}.first(num_joints_), {}, {}));
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MitImpedanceController::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  joint_names_.clear();
  num_joints_ = 0U;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MitImpedanceController::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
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
  config.names.reserve(num_joints_ * transport::kMitFields.size());
  for (const auto & joint : joint_names_) {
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
  config.names.reserve(num_joints_);
  for (const auto & joint : joint_names_) {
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
  const auto reference = reference_buffer_.read();
  if (!reference) {
    return controller_interface::return_type::ERROR;
  }

  // Command interfaces are ordered: [joint0/pos, joint0/vel, ..., jointN/damping]
  for (std::size_t j = 0U; j < num_joints_; ++j) {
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

ReferenceFrame MitImpedanceController::make_reference(
  transport::CycleSequence sequence, std::size_t joint_count, std::span<const double> positions,
  std::span<const double> velocities, std::span<const double> efforts) const
{
  ReferenceFrame frame{
    .sequence = sequence,
    .stamp = std::chrono::steady_clock::now(),
    .joint_count = static_cast<std::uint8_t>(joint_count),
  };
  for (std::size_t i = 0; i < joint_count; ++i) {
    frame.joints[i] = transport::JointCommand{
      .position_rad = value_or_zero(positions, i),
      .velocity_rad_s = value_or_zero(velocities, i),
      .effort_nm = value_or_zero(efforts, i),
      .stiffness_nm_rad = kp_[i],
      .damping_nm_s_rad = kd_[i],
    };
  }
  return frame;
}

}  // namespace humanoid::control

PLUGINLIB_EXPORT_CLASS(
  humanoid::control::MitImpedanceController,
  controller_interface::ControllerInterface)
