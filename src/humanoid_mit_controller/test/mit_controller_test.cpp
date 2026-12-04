// Copyright 2026 UTRA-RoboSoccer
// MitImpedanceController through its lifecycle, with interfaces handed over as controller_manager
// hands them and references sent on its topic. Both nodes use intra-process delivery, so a
// reference reaches the controller on its next spin without a Zenoh router.

#include <gmock/gmock.h>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <hardware_interface/handle.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "humanoid_mit_controller/mit_controller.hpp"
#include "humanoid_transport/batch_types.hpp"
#include "humanoid_transport/timing.hpp"

namespace
{

using humanoid::control::MitImpedanceController;
using humanoid::transport::JointCommand;
using humanoid::transport::kMitFields;
using lifecycle_msgs::msg::State;

const std::vector<std::string> kJoints{"hip", "knee"};
const std::vector<double> kKp{40.0, 60.0};
const std::vector<double> kKd{1.0, 2.0};

/// kJoints and their gains, as a parameter file gives them.
std::vector<rclcpp::Parameter> parameters()
{
  std::vector<rclcpp::Parameter> parameters{{"joints", kJoints}};
  for (std::size_t j = 0; j < kJoints.size(); ++j) {
    parameters.emplace_back("gains." + kJoints[j] + ".kp", kKp[j]);
    parameters.emplace_back("gains." + kJoints[j] + ".kd", kKd[j]);
  }
  return parameters;
}

controller_interface::return_type init(
  MitImpedanceController & controller, std::vector<rclcpp::Parameter> parameters)
{
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "mit_controller";
  params.node_options = rclcpp::NodeOptions()
    .use_intra_process_comms(true)
    .parameter_overrides(std::move(parameters));
  return controller.init(params);
}

class MitController : public ::testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_EQ(init(controller_, parameters()), controller_interface::return_type::OK);
    ASSERT_EQ(controller_.configure().id(), State::PRIMARY_STATE_INACTIVE);
    executor_.add_node(controller_.get_node()->get_node_base_interface());

    std::vector<hardware_interface::LoanedCommandInterface> commands;
    std::vector<hardware_interface::LoanedStateInterface> states;
    for (const auto & joint : kJoints) {
      for (const auto & field : kMitFields) {
        commands_.push_back(
          std::make_shared<hardware_interface::CommandInterface>(joint, std::string{field.name}));
        commands.emplace_back(commands_.back(), nullptr);
      }
      positions_.push_back(
        std::make_shared<hardware_interface::StateInterface>(
          joint, hardware_interface::HW_IF_POSITION));
      states.emplace_back(positions_.back());
    }
    controller_.assign_interfaces(std::move(commands), std::move(states));
  }

  void measure(const std::vector<double> & positions)
  {
    for (std::size_t j = 0; j < positions.size(); ++j) {
      ASSERT_TRUE(positions_[j]->set_value(positions[j]));
    }
  }

  std::uint8_t activate() {return controller_.get_node()->activate().id();}

  /// Publishes a reference and spins the controller, so its callback has taken it.
  void send(
    std::vector<std::string> names, std::vector<double> position,
    std::vector<double> velocity = {})
  {
    sensor_msgs::msg::JointState msg;
    msg.name = std::move(names);
    msg.position = std::move(position);
    msg.velocity = std::move(velocity);
    publisher_->publish(msg);
    executor_.spin_some();
  }

  /// The tuple the controller writes for each joint in one update().
  std::vector<JointCommand> commanded()
  {
    EXPECT_EQ(
      controller_.update(rclcpp::Time{}, rclcpp::Duration{humanoid::transport::kControlPeriod}),
      controller_interface::return_type::OK);
    std::vector<JointCommand> tuples(kJoints.size());
    for (std::size_t j = 0; j < kJoints.size(); ++j) {
      for (std::size_t f = 0; f < kMitFields.size(); ++f) {
        tuples[j].*kMitFields[f].member =
          commands_[j * kMitFields.size() + f]->get_optional().value_or(
          std::numeric_limits<double>::quiet_NaN());
      }
    }
    return tuples;
  }

  /// Joint j at the given position and velocity with the controller's gains.
  static JointCommand tuple(std::size_t j, double position, double velocity)
  {
    return {
      .position_rad = position, .velocity_rad_s = velocity, .effort_nm = 0.0,
      .stiffness_nm_rad = kKp[j], .damping_nm_s_rad = kKd[j]};
  }

  // The loaned interfaces refer to these without owning them, so they outlive the controller.
  std::vector<hardware_interface::CommandInterface::SharedPtr> commands_;
  std::vector<hardware_interface::StateInterface::SharedPtr> positions_;
  MitImpedanceController controller_;
  rclcpp::Node::SharedPtr source_ = std::make_shared<rclcpp::Node>(
    "reference_source", rclcpp::NodeOptions().use_intra_process_comms(true));
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_ =
    source_->create_publisher<sensor_msgs::msg::JointState>(
    "/mit_controller/joint_references", rclcpp::QoS(1).best_effort());
  rclcpp::executors::SingleThreadedExecutor executor_;
};

MATCHER_P(SameTuple, expected, "") {
  for (const auto & field : kMitFields) {
    if (arg.*field.member != expected.*field.member) {
      *result_listener << field.name << " is " << arg.*field.member;
      return false;
    }
  }
  return true;
}

TEST_F(MitController, ActivationHoldsTheMeasuredPoseWithItsGains)
{
  measure({0.3, -0.2});
  ASSERT_EQ(activate(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_THAT(commanded(), ::testing::ElementsAre(SameTuple(tuple(0, 0.3, 0.0)),
    SameTuple(tuple(1, -0.2, 0.0))));
}

TEST_F(MitController, AReferenceReplacesTheHold)
{
  measure({0.3, -0.2});
  ASSERT_EQ(activate(), State::PRIMARY_STATE_ACTIVE);
  send(kJoints, {0.1, 0.2}, {0.5, 0.6});
  EXPECT_THAT(commanded(), ::testing::ElementsAre(SameTuple(tuple(0, 0.1, 0.5)),
    SameTuple(tuple(1, 0.2, 0.6))));
}

TEST_F(MitController, AReferenceIsMatchedToJointsByName)
{
  measure({0.3, -0.2});
  ASSERT_EQ(activate(), State::PRIMARY_STATE_ACTIVE);
  send({"knee", "hip"}, {0.2, 0.1}, {0.6, 0.5});
  EXPECT_THAT(commanded(), ::testing::ElementsAre(SameTuple(tuple(0, 0.1, 0.5)),
    SameTuple(tuple(1, 0.2, 0.6))));
}

// A whole-robot JointState may name joints this controller does not command. JointState lets it
// leave the velocity out, which is then zero.
TEST_F(MitController, AReferenceIgnoresOtherJoints)
{
  measure({0.3, -0.2});
  ASSERT_EQ(activate(), State::PRIMARY_STATE_ACTIVE);
  send({"hip", "ankle", "knee"}, {0.1, 9.0, 0.2});
  EXPECT_THAT(commanded(), ::testing::ElementsAre(SameTuple(tuple(0, 0.1, 0.0)),
    SameTuple(tuple(1, 0.2, 0.0))));
}

// A reference from before activation may be long stale; the robot may have moved since.
TEST_F(MitController, ActivationDropsAnEarlierReference)
{
  send(kJoints, {0.1, 0.2});
  measure({0.3, -0.2});
  ASSERT_EQ(activate(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_THAT(commanded(), ::testing::ElementsAre(SameTuple(tuple(0, 0.3, 0.0)),
    SameTuple(tuple(1, -0.2, 0.0))));
}

TEST_F(MitController, ActivationFailsWithoutAFiniteMeasuredPosition)
{
  measure({0.3, std::numeric_limits<double>::quiet_NaN()});
  EXPECT_NE(activate(), State::PRIMARY_STATE_ACTIVE);
}

// Cleanup clears what the reference callback reads, and a failed transition leaves the controller
// unconfigured too, for a configure that rewrites it. Neither may leave the callback subscribed.
TEST_F(MitController, CleanupUnsubscribesFromReferences)
{
  ASSERT_EQ(publisher_->get_intra_process_subscription_count(), 1U);
  ASSERT_EQ(controller_.get_node()->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(publisher_->get_intra_process_subscription_count(), 0U);
}

TEST_F(MitController, AFailedActivationUnsubscribesFromReferences)
{
  ASSERT_EQ(publisher_->get_intra_process_subscription_count(), 1U);
  measure({0.3, std::numeric_limits<double>::quiet_NaN()});
  ASSERT_EQ(activate(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(publisher_->get_intra_process_subscription_count(), 0U);
}

// The gains have no default: a policy is trained against specific ones.
TEST(MitControllerGains, AJointWithoutGainsIsNotLoaded)
{
  auto without = parameters();
  std::erase_if(without, [](const auto & p) {return p.get_name() == "gains.knee.kd";});
  MitImpedanceController controller;
  EXPECT_EQ(init(controller, without), controller_interface::return_type::ERROR);
}

TEST(MitControllerGains, ANegativeOrNonFiniteGainIsNotConfigured)
{
  for (const double gain : {-1.0, std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()})
  {
    auto with = parameters();
    std::ranges::replace_if(
      with, [](const auto & p) {return p.get_name() == "gains.knee.kp";},
      rclcpp::Parameter{"gains.knee.kp", gain});
    MitImpedanceController controller;
    ASSERT_EQ(init(controller, with), controller_interface::return_type::OK);
    EXPECT_EQ(controller.configure().id(), State::PRIMARY_STATE_UNCONFIGURED) << gain;
  }
}

struct MalformedReference
{
  const char * name;
  std::vector<std::string> joints;
  std::vector<double> position;
};

class AMalformedReference
  : public MitController, public ::testing::WithParamInterface<MalformedReference> {};

// Applied, each would command some joint to a pose nobody asked for, or leave it limp.
TEST_P(AMalformedReference, LeavesThePreviousOneInForce)
{
  measure({0.3, -0.2});
  ASSERT_EQ(activate(), State::PRIMARY_STATE_ACTIVE);
  send(kJoints, {0.1, 0.2}, {0.5, 0.6});
  send(GetParam().joints, GetParam().position);
  EXPECT_THAT(commanded(), ::testing::ElementsAre(SameTuple(tuple(0, 0.1, 0.5)),
    SameTuple(tuple(1, 0.2, 0.6))));
}

INSTANTIATE_TEST_SUITE_P(
  EveryFlaw, AMalformedReference, ::testing::Values(
    MalformedReference{"MissingJoint", {"hip"}, {0.7}},
    MalformedReference{"ShortPosition", {"hip", "knee"}, {0.7}},
    MalformedReference{"NoPosition", {"hip", "knee"}, {}},
    MalformedReference{"JointNamedTwice", {"hip", "knee", "hip"}, {0.7, 0.8, 0.9}}),
  [](const auto & row) {return std::string{row.param.name};});

}  // namespace

// rclcpp is initialised once per process: under rmw_zenoh every init waits for a router.
int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
