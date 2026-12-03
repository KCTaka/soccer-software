// Copyright 2026 UTRA-RoboSoccer
// SIL-only scenario control: a scheduled force pulse on one body. Simulator-side injection, not
// transport fault injection, which only touches batches (ADR-007-08). The transport owns it only
// because exchange() owns mjData.
#ifndef HUMANOID_TRANSPORT_MUJOCO__MUJOCO_DISTURBANCE_HPP_
#define HUMANOID_TRANSPORT_MUJOCO__MUJOCO_DISTURBANCE_HPP_

#include <array>
#include <optional>
#include <string>

struct mjModel_;
struct mjData_;

namespace humanoid::transport_mujoco
{

/// The push the "mujoco_sim" parameters describe; their schema holds the defaults.
struct PushConfig
{
  /// Force magnitude. Zero disables the push.
  double force_n{};
  /// Simulation time at which the pulse starts.
  double start_time_s{};
  double duration_s{};
  std::string body;
  /// World-frame direction. Normalised by configure().
  std::array<double, 3> direction{};
};

class MujocoDisturbance
{
public:
  // --- Non-real-time ---

  /// Resolves the body and validates the config against `model`.
  /// Returns an error message, or nullopt on success.
  [[nodiscard]] std::optional<std::string> configure(
    const mjModel_ & model, const PushConfig & config);

  // --- Real-time ---

  /// Writes the pulse force into d.xfrc_applied for the current step, or
  /// zero outside the pulse window. Stateless in time: the window alone
  /// decides, so a reset simulation (time back to 0) re-arms it for free.
  void apply(mjData_ & data) const noexcept;

private:
  int body_id_{-1};  // -1 = disabled
  std::array<double, 3> force_n_{0.0, 0.0, 0.0};
  double start_time_s_{0.0};
  double end_time_s_{0.0};
};

}  // namespace humanoid::transport_mujoco

#endif  // HUMANOID_TRANSPORT_MUJOCO__MUJOCO_DISTURBANCE_HPP_
