// Copyright 2026 UTRA-RoboSoccer
// HumanoidActuatorSystem through hardware_interface::System, the wrapper the resource manager
// drives it through, with the transport SIL runs, for the generated robot this binary is built
// for (HUMANOID_TEST_ROBOT). The framework exports and owns the interfaces; these tests check
// that the cycle reads and writes the ones the description declares.
#ifndef HUMANOID_TEST_ROBOT
#error "HUMANOID_TEST_ROBOT is not defined: build this test once per robot"
#endif

#include <gmock/gmock.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "generated_description.hpp"
#include "hardware_interface/system.hpp"
#include "hardware_interface/types/hardware_component_params.hpp"
#include "hardware_interface/types/lifecycle_state_names.hpp"
#include "humanoid_actuator_system/humanoid_actuator_system.hpp"
#include "humanoid_test_support/generated_robots.hpp"
#include "humanoid_transport/timing.hpp"

namespace
{

using hardware_interface::return_type;
using ::testing::IsEmpty;
using ::testing::UnorderedElementsAreArray;
namespace states = hardware_interface::lifecycle_state_names;

const humanoid::test_support::GeneratedRobot & this_robot()
{
  static const auto robot = humanoid::test_support::generated_robot(HUMANOID_TEST_ROBOT);
  if (!robot || !robot->mjcf_scene()) {
    std::cerr << "no generated MJCF for robot '" HUMANOID_TEST_ROBOT "'\n";
    std::abort();
  }
  return *robot;
}

template<typename Map>
std::vector<std::string> keys(const Map & map)
{
  std::vector<std::string> names;
  for (const auto & [name, _] : map) {
    names.push_back(name);
  }
  return names;
}

class ActuatorSystem : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto info = humanoid::actuator_system::testing::parse_description(this_robot().urdf());
    ASSERT_TRUE(info);
    info_ = *info;
    info_.rw_rate = humanoid::transport::kControlRateHz;  // the controller_manager's update_rate

    hardware_interface::HardwareComponentParams params;
    params.hardware_info = info_;
    params.clock = clock_;
    params.executor = executor_;
    ASSERT_EQ(system_.initialize(params).label(), states::UNCONFIGURED);
    for (const auto & state : system_.export_state_interfaces()) {
      states_[state->get_name()] = state;
    }
    for (const auto & command : system_.export_command_interfaces()) {
      commands_[command->get_name()] = command;
    }
  }

  void configure() {ASSERT_EQ(system_.configure().label(), states::INACTIVE);}

  void activate()
  {
    if (system_.get_lifecycle_state().label() == states::UNCONFIGURED) {
      configure();
    }
    ASSERT_EQ(system_.activate().label(), states::ACTIVE);
  }

  void deactivate() {ASSERT_EQ(system_.deactivate().label(), states::INACTIVE);}

  /// What the description declares, as "<joint or sensor>/<interface>".
  std::vector<std::string> declared(bool commands) const
  {
    std::vector<std::string> names;
    for (const auto * components : {&info_.joints, &info_.sensors}) {
      for (const auto & component : *components) {
        for (const auto & interface :
          commands ? component.command_interfaces : component.state_interfaces)
        {
          names.push_back(component.name + "/" + interface.name);
        }
      }
    }
    return names;
  }

  double state(const std::string & name) const
  {
    return states_.at(name)->get_optional().value();
  }

  /// The state interfaces that read a value rather than NaN.
  std::vector<std::string> with_value() const
  {
    std::vector<std::string> names;
    for (const auto & [name, _] : states_) {
      if (!std::isnan(state(name))) {
        names.push_back(name);
      }
    }
    return names;
  }

  void command(const std::string & name, double value)
  {
    ASSERT_TRUE(commands_.at(name)->set_value(value));
  }

  /// The joints a controller commands, in description order.
  std::vector<std::string> command_joints() const
  {
    std::vector<std::string> joints;
    for (const auto & joint : info_.joints) {
      if (!joint.command_interfaces.empty()) {
        joints.push_back(joint.name);
      }
    }
    return joints;
  }

  /// A controller claiming every tuple, as the controller manager switches one in.
  void claim_every_tuple()
  {
    const auto names = keys(commands_);
    ASSERT_EQ(system_.prepare_command_mode_switch(names, {}), return_type::OK);
    ASSERT_EQ(system_.perform_command_mode_switch(names, {}), return_type::OK);
  }

  return_type read() {return system_.read(now(), period());}
  return_type write() {return system_.write(now(), period());}

  /// One controller_manager cycle with nothing updated between read() and write().
  return_type cycle()
  {
    const auto read_result = read();
    const auto write_result = write();
    ++cycles_;
    return read_result == return_type::OK ? write_result : read_result;
  }

  hardware_interface::HardwareInfo info_;
  std::map<std::string, hardware_interface::StateInterface::ConstSharedPtr> states_;
  std::map<std::string, hardware_interface::CommandInterface::SharedPtr> commands_;

private:
  rclcpp::Time now() const {return rclcpp::Time{cycles_ * period().nanoseconds(), RCL_ROS_TIME};}
  static rclcpp::Duration period() {return rclcpp::Duration{humanoid::transport::kControlPeriod};}

  std::shared_ptr<rclcpp::Clock> clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  std::shared_ptr<rclcpp::Executor> executor_ =
    std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  // Moved into place, as the resource manager stores every component: only the move constructor
  // and activate() reset the framework's read-cycle time. Built in place, it keeps
  // rclcpp::Time's system-time default, and a read() before the first activation throws when
  // subtracting it from the ROS time the controller manager passes.
  hardware_interface::System built_{
    std::make_unique<humanoid::actuator_system::HumanoidActuatorSystem>()};
  hardware_interface::System system_{std::move(built_)};
  std::int64_t cycles_{0};
};

TEST_F(ActuatorSystem, ExportsEveryInterfaceTheDescriptionDeclaresWithNoValueYet)
{
  EXPECT_THAT(keys(states_), UnorderedElementsAreArray(declared(false)));
  EXPECT_THAT(keys(commands_), UnorderedElementsAreArray(declared(true)));
  for (const auto & [name, _] : states_) {
    EXPECT_TRUE(std::isnan(state(name))) << name;
  }
}

TEST_F(ActuatorSystem, ReadPublishesTheFeedbackOfTheLastExchange)
{
  activate();
  ASSERT_EQ(read(), return_type::OK);  // no exchange has answered yet
  for (const auto & [name, _] : states_) {
    EXPECT_TRUE(std::isnan(state(name))) << name;
  }

  ASSERT_EQ(write(), return_type::OK);
  ASSERT_EQ(read(), return_type::OK);
  for (const auto & [name, _] : states_) {
    EXPECT_TRUE(std::isfinite(state(name))) << name;
  }
}

// The controller manager calls read() while INACTIVE too, where nothing is sent.
TEST_F(ActuatorSystem, AConfiguredComponentReadsNoValueAndOwesNoAnswer)
{
  configure();
  for (int i = 0; i < 10; ++i) {
    ASSERT_EQ(read(), return_type::OK) << "read " << i;
  }
  EXPECT_THAT(with_value(), IsEmpty());
}

// A run's answers describe the robot as it was then.
TEST_F(ActuatorSystem, AnEndedRunLeavesNoValueBehind)
{
  activate();
  ASSERT_EQ(cycle(), return_type::OK);
  ASSERT_EQ(read(), return_type::OK);
  ASSERT_THAT(with_value(), UnorderedElementsAreArray(keys(states_)));

  deactivate();
  ASSERT_EQ(read(), return_type::OK);
  EXPECT_THAT(with_value(), IsEmpty()) << "while inactive";

  activate();
  ASSERT_EQ(read(), return_type::OK);
  EXPECT_THAT(with_value(), IsEmpty()) << "before this activation's first answer";
  ASSERT_EQ(write(), return_type::OK);
  ASSERT_EQ(read(), return_type::OK);
  EXPECT_THAT(with_value(), UnorderedElementsAreArray(keys(states_)));
}

TEST_F(ActuatorSystem, WriteSendsTheTupleTheCommandInterfacesHold)
{
  activate();
  ASSERT_EQ(cycle(), return_type::OK);
  ASSERT_EQ(read(), return_type::OK);
  // A limp hold of the measured pose: within every envelope, whatever the robot.
  for (const auto & joint : command_joints()) {
    for (const auto & field : humanoid::transport::kMitFields) {
      command(joint + "/" + std::string{field.name}, 0.0);
    }
    command(joint + "/position", state(joint + "/position"));
  }
  claim_every_tuple();

  ASSERT_EQ(write(), return_type::OK);  // claimed: damping, one cycle
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(cycle(), return_type::OK) << "cycle " << i;
  }

  command(command_joints().back() + "/damping", std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(cycle(), return_type::ERROR);
}

TEST_F(ActuatorSystem, AClaimedTupleNoControllerHasWrittenIsSentLimp)
{
  // A switch on the service thread can pass authority before the new owner has written.
  activate();
  for (const auto & [name, command] : commands_) {
    EXPECT_EQ(command->get_optional().value(), 0.0) << name;
  }
  claim_every_tuple();
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(cycle(), return_type::OK) << "cycle " << i;
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleMock(&argc, argv);
  // The component and its transport read their parameters from the nodes they create, so they
  // are rclcpp's global overrides, as ros2_control_node hands them over.
  const std::vector<std::string> ros_args{
    "--ros-args",
    "-p", "transport_plugin:=humanoid_transport_mujoco/MujocoActuatorTransport",
    "-p", "mjcf_path:=" + this_robot().mjcf_scene()->string()};
  std::vector<const char *> args(argv, argv + argc);
  for (const auto & arg : ros_args) {
    args.push_back(arg.c_str());
  }
  rclcpp::init(static_cast<int>(args.size()), args.data());
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
