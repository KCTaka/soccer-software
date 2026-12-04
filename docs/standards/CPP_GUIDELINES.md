# C++ Engineering Guidelines

Rules for C++ in this repository. Each rule says **why** it exists and **how it is enforced**,
and points to real code. Where a tool enforces a rule, the tool is the authority and this page
only names it. Architecture decisions (ADR-xxx) live in the project's research-docs
repository; this page cites them by ID and never restates them.

Every rule here was learned by fixing a real defect in this codebase. Before breaking one, read
why it exists.

## 1. Tooling is the first authority

| Concern | Authority | Run it |
|---|---|---|
| Formatting (2 spaces, 100 cols) | `ament_uncrustify` (`ament_code_style_0_78.cfg`) | `colcon test`; fix with `ament_uncrustify --reformat <files>` |
| Lint, include order | `ament_cpplint`, `ament_cppcheck` | `colcon test` |
| C++20, warnings as errors, `override` on every override | `humanoid_set_compiler_options()` from `humanoid_cmake`, called by every C++ package | `colcon build` |
| Generated model artifacts | regenerate-and-diff | `python3 -m model.generators.cli check` |
| Commit messages | [.github/git-commit-instructions.md](../../.github/git-commit-instructions.md) | review |

- There is deliberately **no `.clang-format`**. A second formatter drifts from uncrustify and
  fails the lint on freshly formatted code. [.editorconfig](../../.editorconfig) only makes
  editors agree with uncrustify.
- cpplint's header list predates C++20: put `#include <format>` in its own block ahead of the
  other standard headers, or `build/include_order` fails.
- A change is not done until `colcon build` and `colcon test` pass with zero failures. A test
  that silently skips counts as a failure (§8).
- Shared CMake lives in `humanoid_cmake`: the compiler policy above and `Findmujoco.cmake`. A
  new C++ package calls `find_package(humanoid_cmake REQUIRED)` and
  `humanoid_set_compiler_options()` after `project()`, and lists `humanoid_cmake` as a
  `<buildtool_depend>`. Do not copy flags into a package.

## 2. Real-time path

The real-time path is `read()`, controller `update()`, `write()`, `SafetyKernel`, and
`ActuatorTransport::exchange()` (ADR-001).

- **No** allocation, logging, streams, filesystem access, ROS or Zenoh calls, parameter lookup,
  or unbounded wait. Logging belongs on a non-real-time thread; see
  `GroundTruthPublisher::run()`.
- Resolve everything by name at configure time and store indices. `exchange()` never searches
  the model; see `map_joint_drives()` in
  [mujoco_joints.hpp](../../src/humanoid_transport_mujoco/include/humanoid_transport_mujoco/mujoco_joints.hpp).
- Hand data between a real-time and a non-real-time thread only through a lock-free buffer:
  [`LatestValueBuffer`](../../src/humanoid_transport/include/humanoid_transport/latest_value_buffer.hpp).
  Its frame types must be trivially copyable; add a `static_assert`, as
  [ground_truth.hpp](../../src/humanoid_transport_mujoco/include/humanoid_transport_mujoco/ground_truth.hpp) does.
- `humanoid_transport` is the ROS-free hardware seam. It must never include or link ROS, even
  to pass something as convenient as an executor. ROS integration for a backend stays inside
  that backend; see
  [sim_node.hpp](../../src/humanoid_transport_mujoco/include/humanoid_transport_mujoco/sim_node.hpp).

## 3. Returning values

- **Return by value** (Core Guidelines F.20/F.21). A read that can find nothing returns
  `std::optional<T>`; a configure step that can fail with a reason returns
  `std::optional<std::string>` holding the error. Do not return `bool` and fill a reference.
  Examples: `LatestValueBuffer::read()`, `MujocoDisturbance::configure()`,
  `lowest_collision_z()`.
- **Exception: filling a caller-owned preallocated buffer.** `ActuatorTransport::exchange()`
  fills `FeedbackBatch & feedback` because the batch is a reused ~1.3 KB POD array and ADR-001
  requires preallocated cycle data. That is F.20's own stated exception. Returning it by value
  would add a copy per cycle, because it cannot be elided into an existing object.
- **In-out parameters are fine when the function transforms its argument** (F.17), e.g.
  `SafetyKernel::project(…, CommandBatch & command, …)`.
- Every out- or in-out parameter's contract must say what it holds **on failure**. An
  unspecified failure state once let a stale feedback batch be republished as current. Now
  `exchange()` documents it, and `answers_command()` checks the echoed sequence.

## 4. Configuration: ROS parameters, never environment variables

- **Do not read environment variables** in C++ or launch files for anything that configures
  behaviour. They bypass type checking and range validation, are invisible to
  `ros2 param`, and silently vanish under `colcon test`, which does not inherit the shell.
- Declare a node's **ROS 2 parameters** in a `generate_parameter_library` schema,
  `src/<node>_parameters.yaml`
  ([mujoco_sim_parameters.yaml](../../src/humanoid_transport_mujoco/src/mujoco_sim_parameters.yaml)):
  type, default, description, and `read_only` for a value read once at configure, so
  `ros2 param set` fails instead of appearing to work. Give no default where no value is safe.
  Include the generated header only in the `.cpp`, link it `PRIVATE`, and install the schema to
  the package's share: ROS silently drops an override that nothing declares, so
  `test_parameter_files.py` checks every key a bringup parameter file sets against the schemas
  (two bench configs carried such dead keys).
- Validate in the schema only what a value shows alone (not empty, positive, ±1). A rule that
  needs other values or the model (the wire's chain count) stays in a pure, tested function
  (`make_layout()`) and is not repeated in the schema. Note that `bounds<>` and the element
  validators accept NaN.
- Key per-joint values by joint name (`gains.__map_joints.kp`, set as `gains.<joint>.kp`), never
  by position in a list that another parameter orders: a reordered list still has the right
  length.
- Read all parameters **once, into a plain struct**, in one place
  (`MujocoActuatorTransport::read_parameters()`), and pass values to the ROS-free steps that
  follow (`SimParameters`). The schema holds the defaults; the struct does not repeat them.
- Put stable settings in the node's section of the ros2_control parameter file
  ([hardware_sil.yaml](../../src/humanoid_bringup/config/hardware_sil.yaml); a robot's own
  part is in `config/<robot>/sil_stand.yaml`). Expose per-run
  knobs as launch arguments passed through `ParameterValue(value_type=float)`: YAML and CLI
  integers (`50`) are a type error for a double parameter.
- A node must be spun, or its parameter services never answer and `ros2 param get` hangs. A
  node created inside a plugin needs an executor of its own (`SimNode`).
- Tests get paths as compile definitions (`HUMANOID_TEST_ROBOTS_DIR`, set by
  `humanoid_test_robots_dir()`) and parameters as `--ros-args -p` overrides, never through the
  environment.

## 5. Model data and invariants: one source, derived or checked, never copied

- **Never copy a number out of a model into C++.** The model pipeline is the single source of
  truth: `model/robots/<robot>/robot_model.yaml` → `model/generators` →
  `src/humanoid_description/robots/<robot>/` (URDF, MJCF, meshes, safety manifest, STM32 wiring)
  and `model/robots/<robot>/generated/` (the firmware export, kept there because the firmware
  repo's import script reads it from that path). Generated files are never hand-edited;
  `cli check` rejects drift in either tree.
- If code needs a geometric quantity, **derive it from the loaded model at configure time**.
  The initial root height is computed from collision geometry
  ([mujoco_placement.hpp](../../src/humanoid_transport_mujoco/include/humanoid_transport_mujoco/mujoco_placement.hpp)).
  It once was a hand-typed 0.793 that would have gone stale the moment the legs changed. The model
  generator derives `robot.xml`'s standing height by the same rule, so every consumer of the
  MJCF, not only SIL, starts on the ground.
- Do not identify model elements by conventional names like `"root"` when structure identifies
  them. The robot is the kinematic tree that holds the commanded joints; scene objects such as a
  ball are other trees.
- **Architectural invariants are compile-time constants defined once, and every runtime setting
  is checked against them rather than trusted.** The 200 Hz / 5 ms cycle (ADR-001-03) lives
  only in [timing.hpp](../../src/humanoid_transport/include/humanoid_transport/timing.hpp).
  `controller_manager`'s rate and each transport's reported cycle are verified against it at
  configure, and a mismatch is a configuration error.

## 6. Class and file layout

- Header order: `public:`, then `protected:`, then `private:`. Within `private:`: types, then
  member functions, then constants, then data, grouped under short `// --- Group ---` labels.
- Mark every override `override`; `-Wsuggest-override` makes this a build error.
- A `.cpp` defines functions in header order: special members, then overrides of the base
  interface, then private helpers, separated by `// ===` banners. This way a reader can tell
  which functions are required by inheritance without opening the header.
- File-local helpers go in an anonymous namespace, **declared** at the top and **defined** at
  the bottom of the file. A helper with one caller stays file-local. Promote a helper to a
  shared header only when a second package needs it (e.g. `transport::is_finite()`), never
  into a new package for one function.
- **Declaration order is a correctness property.** Members are destroyed in reverse order:
  - an object whose deleter lives in a loader is declared **after** the loader
    (`loader_` / `transport_` in `HumanoidActuatorSystem`);
  - a subscription, thread, or executor is declared **after** every member its callback
    touches, so it is torn down first (`ref_sub_` in `MitImpedanceController`,
    `ground_truth_` after `sim_node_`).
  Leave a comment wherever the order is load-bearing.
- Qualify MuJoCo C enumerators with their enum type (`mjtObj::mjOBJ_BODY`) instead of wrapping
  them. Include `<mujoco/mujoco.h>` only in `.cpp` files; headers forward-declare `mjModel_` and
  `mjData_`.

## 7. State and telemetry

- **Replace sets of boolean flags with state that cannot be inconsistent**: an `enum class`,
  or better, state derived from data you already have. The scheduled push needs no flags,
  because its time window decides (`MujocoDisturbance::apply()`).
- **A counter needs a reader.** Do not add telemetry nothing consumes. Delete it, or connect it
  to a consumer at once, even a log line at the end of a run.
- **Account where the information originates, once.** Everything derivable from a call belongs
  to its single caller, not to every implementation. `ExchangeStats` lives in
  `HumanoidActuatorSystem`, and transports report only what they alone observe
  (`HealthSnapshot`). The earlier design duplicated five counters per transport, and no one
  read any of them.
- Group telemetry into a trivially copyable struct with a `record()` method
  ([exchange_stats.hpp](../../src/humanoid_transport/include/humanoid_transport/exchange_stats.hpp)).
  Such structs are **not synchronised**: read them on the owning thread, or publish them
  through a `LatestValueBuffer`.

## 8. Tests and evidence

- Tests must run under `colcon test`, **not skip**. If a test needs a resource, the build
  supplies it.
- Put a rule you want tested in a pure function (`answers_command()`,
  `lowest_collision_z()`), so it can be tested without ros2_control or a running simulation.
  Use synthetic in-memory MJCF (MuJoCo VFS) to cover geometry cases the robot model lacks.
- Test the physics, not just the code path: include one check against an independent
  reference, such as the G1 height against Menagerie's value.
- **SIL timing is never timing evidence** (ADR-007-05). A deadline miss seen in simulation is
  a diagnostic, not a measurement.
- SIL launch tests need a Zenoh router: `ros2 run rmw_zenoh_cpp rmw_zenohd` (ADR-003).

### How tests are organised

- **Shared test code lives in `humanoid_test_support`**: the transport conformance suite, the
  generated-robot list, manifest builders, MuJoCo model loading, the allocation counter, and
  gmock matchers. Add a helper there instead of copying one into a second test file.
- **Every `ActuatorTransport` instantiates `TransportConformance`** (ADR-001) with a harness that
  configures it as its deployment does. Behaviour every transport owes goes in the suite; a
  transport's own file keeps only what that transport alone can show. A transport that cannot
  pass a suite check has a defect, not an exemption.
- **A test of generated files runs for every generated robot**, never for one named robot:
  `TEST_P` over `generated_robots()`, or one test binary per robot through CMake's
  `humanoid_generated_robots()` when the robot must be fixed per process (a ROS parameter
  override). A newly generated robot is then checked without editing a test. Name a robot only
  for an independent reference about that robot (Menagerie's G1 height). Python tests
  parametrise over the configured robots, and an empty parameter set fails collection.
- **Derive the expected value from the model or from independent physics, not by copying it.**
  Golden values that pin an external format (wire bytes, the CRC check value) and independent
  references stay literal, and so do the expected values of a codec test: computing them with
  the code under test proves nothing.
- **Pick the loop by the shape of the cases.** A small table of named cases is a parameterised
  test, which reports each case. A dense sweep (samples over a joint's range) stays one test
  with `SCOPED_TRACE`, so a failure names its sample. A test with one setup and one comment
  explaining why stays a plain `TEST_F`.
- Check a value-or-error result with `HoldsValue()` / `HoldsError(HasSubstr(...))` and an
  optional error with `Optional(HasSubstr(...))` or `std::nullopt`, so a failure prints the
  error. Never dereference an optional before asserting it holds a value.
- A test that initialises rclcpp does it once per process: under rmw_zenoh each `rclcpp::init`
  waits up to `ZENOH_ROUTER_CHECK_ATTEMPTS` seconds when no router runs.

## 9. Simulation versus fault injection

- A simulator transport must behave like the hardware at the `ActuatorTransport` seam, and
  nothing more (ADR-007-01).
- Scenario control, such as pushes and resets, is simulator-side, because only the simulator
  has bodies to push (`MujocoDisturbance`). Transport fault injection, such as corrupt,
  dropped, delayed, or replayed batches, is a `FaultInjectingTransport` decorator selected by
  configuration (ADR-007-08). Test flags inside production components are prohibited.
- Test doubles belong at the `ActuatorTransport` seam, never in place of the hardware component.
  `mock_components::GenericSystem` is prohibited wherever release evidence is produced: adopting
  it deletes `HumanoidActuatorSystem` from the configuration under test (ADR-007).
