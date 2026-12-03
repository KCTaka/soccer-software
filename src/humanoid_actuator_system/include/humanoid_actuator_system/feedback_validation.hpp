// Copyright 2026 UTRA-RoboSoccer
// What feedback counts as a measurement: whether a batch is a current answer to the command last
// sent, and what each joint's sample in it reads.
//
// Pure functions so the freshness rule -- ADR-001: reject duplicate, stale,
// or structurally invalid feedback -- can be tested without ros2_control.
#ifndef HUMANOID_ACTUATOR_SYSTEM__FEEDBACK_VALIDATION_HPP_
#define HUMANOID_ACTUATOR_SYSTEM__FEEDBACK_VALIDATION_HPP_

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>

#include "humanoid_transport/batch_types.hpp"

namespace humanoid::actuator_system
{

/// True only if `batch` answers the command with `sent_sequence`:
///   - a command has been sent at all (`sent_sequence` has a value);
///   - the batch echoes that sequence, so it is not a sample left over from
///     an earlier cycle by a failed exchange (ActuatorTransport::exchange);
///   - it covers exactly the manifest's joints;
///   - at least one joint contributed a fresh sample.
[[nodiscard]] constexpr bool answers_command(
  const transport::FeedbackBatch & batch, std::uint8_t joint_count,
  std::optional<transport::CycleSequence> sent_sequence) noexcept
{
  if (!sent_sequence || batch.sequence != *sent_sequence || batch.joint_count != joint_count) {
    return false;
  }
  return std::any_of(
    batch.joints.begin(), batch.joints.begin() + joint_count,
    [](const transport::JointFeedback & j) {return j.fresh;});
}

/// The values a joint's state interfaces read for `sample`, in kJointStateFields order: its
/// measurement if it is fresh, NaN otherwise. A sample that is not fresh holds whatever its
/// transport left there, such as an aged report or zeros, which must not look like a measurement.
[[nodiscard]] constexpr std::array<double, transport::kJointStateFields.size()> joint_state(
  const transport::JointFeedback & sample) noexcept
{
  std::array<double, transport::kJointStateFields.size()> values{};
  for (std::size_t f = 0; f < values.size(); ++f) {
    values[f] = sample.fresh ?
      sample.*transport::kJointStateFields[f].member : std::numeric_limits<double>::quiet_NaN();
  }
  return values;
}

}  // namespace humanoid::actuator_system

#endif  // HUMANOID_ACTUATOR_SYSTEM__FEEDBACK_VALIDATION_HPP_
