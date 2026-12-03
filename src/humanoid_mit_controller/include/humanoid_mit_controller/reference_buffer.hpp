// Copyright 2026 UTRA-RoboSoccer
// Reference handoff for the 200 Hz control loop.
//
// Producer: the controller's reference subscription, on the executor thread.
// Consumer: the controller's real-time thread (update(), on_activate(), on_deactivate()).
#ifndef HUMANOID_MIT_CONTROLLER__REFERENCE_BUFFER_HPP_
#define HUMANOID_MIT_CONTROLLER__REFERENCE_BUFFER_HPP_

#include <array>
#include <cstdint>

#include "humanoid_transport/batch_types.hpp"
#include "humanoid_transport/latest_value_buffer.hpp"

namespace humanoid::control
{

/// A single reference frame: what the controller should command this cycle.
/// Reuses the transport JointCommand layout for the five MIT fields.
struct ReferenceFrame
{
  transport::CycleSequence sequence{0U};
  transport::MonotonicStamp stamp{};
  std::uint8_t joint_count{0U};
  std::array<transport::JointCommand, transport::kMaxJoints> joints{};
};
static_assert(transport::LatestValueFrame<ReferenceFrame>);

using ReferenceBuffer = transport::LatestValueBuffer<ReferenceFrame>;

}  // namespace humanoid::control

#endif  // HUMANOID_MIT_CONTROLLER__REFERENCE_BUFFER_HPP_
