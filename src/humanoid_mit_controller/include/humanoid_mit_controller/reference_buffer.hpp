// Copyright 2026 UTRA-RoboSoccer
// Reference handoff to the real-time loop. Producer: the controller's reference callback.
// Consumer: update() and on_activate(), which never run at the same time.
#ifndef HUMANOID_MIT_CONTROLLER__REFERENCE_BUFFER_HPP_
#define HUMANOID_MIT_CONTROLLER__REFERENCE_BUFFER_HPP_

#include <array>

#include "humanoid_transport/batch_types.hpp"
#include "humanoid_transport/latest_value_buffer.hpp"

namespace humanoid::control
{

/// What the controller commands this cycle, in its joint order.
struct ReferenceFrame
{
  std::array<transport::JointCommand, transport::kMaxJoints> joints{};
};
static_assert(transport::LatestValueFrame<ReferenceFrame>);

using ReferenceBuffer = transport::LatestValueBuffer<ReferenceFrame>;

}  // namespace humanoid::control

#endif  // HUMANOID_MIT_CONTROLLER__REFERENCE_BUFFER_HPP_
