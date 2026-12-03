// Copyright 2026 UTRA-RoboSoccer

#include <mujoco/mujoco.h>
#include <gtest/gtest.h>

#include <string_view>

#include "humanoid_test_support/mujoco_model.hpp"
#include "humanoid_transport_mujoco/mujoco_disturbance.hpp"

namespace
{

using humanoid::test_support::DataPtr;
using humanoid::test_support::load_model_xml;
using humanoid::test_support::make_data;
using humanoid::test_support::ModelPtr;
using humanoid::transport_mujoco::MujocoDisturbance;
using humanoid::transport_mujoco::PushConfig;

// One free body, so the push logic is tested without a robot.
constexpr std::string_view kModel =
  "<mujoco><worldbody><body name='box'><freejoint/>"
  "<geom type='box' size='0.1 0.1 0.1'/></body></worldbody></mujoco>";

/// A lateral (+y) push on the box.
PushConfig lateral_push(double force_n)
{
  return {
    .force_n = force_n, .start_time_s = 0.0, .duration_s = 0.2, .body = "box",
    .direction = {0.0, 1.0, 0.0}};
}

class DisturbanceTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    model_ = load_model_xml(kModel);
    ASSERT_NE(model_, nullptr);
    data_ = make_data(*model_);
    body_ = mj_name2id(model_.get(), mjtObj::mjOBJ_BODY, "box");
    ASSERT_GE(body_, 0);
  }

  double force_y() const {return data_->xfrc_applied[6 * body_ + 1];}

  ModelPtr model_;
  DataPtr data_;
  int body_{-1};
};

TEST_F(DisturbanceTest, AppliesForceOnlyInsideWindow)
{
  MujocoDisturbance disturbance;
  auto config = lateral_push(30.0);
  config.start_time_s = 1.0;
  ASSERT_FALSE(disturbance.configure(*model_, config).has_value());

  data_->time = 0.5;
  disturbance.apply(*data_);
  EXPECT_DOUBLE_EQ(force_y(), 0.0);

  data_->time = 1.1;
  disturbance.apply(*data_);
  EXPECT_DOUBLE_EQ(force_y(), 30.0);

  data_->time = 1.2;  // end is exclusive
  disturbance.apply(*data_);
  EXPECT_DOUBLE_EQ(force_y(), 0.0);

  data_->time = 1.1;  // simulation reset re-arms the pulse
  disturbance.apply(*data_);
  EXPECT_DOUBLE_EQ(force_y(), 30.0);
}

TEST_F(DisturbanceTest, NormalisesDirection)
{
  MujocoDisturbance disturbance;
  auto config = lateral_push(10.0);
  config.direction = {0.0, 3.0, 4.0};
  ASSERT_FALSE(disturbance.configure(*model_, config).has_value());
  disturbance.apply(*data_);
  EXPECT_NEAR(data_->xfrc_applied[6 * body_ + 1], 6.0, 1e-12);
  EXPECT_NEAR(data_->xfrc_applied[6 * body_ + 2], 8.0, 1e-12);
}

TEST_F(DisturbanceTest, ZeroForceIsDisabledAndTouchesNothing)
{
  MujocoDisturbance disturbance;
  auto config = lateral_push(0.0);
  config.body = "no_such_body";
  ASSERT_FALSE(disturbance.configure(*model_, config).has_value());
  data_->xfrc_applied[6 * body_ + 1] = 7.0;
  disturbance.apply(*data_);
  EXPECT_DOUBLE_EQ(force_y(), 7.0);
}

TEST_F(DisturbanceTest, RejectsInvalidConfig)
{
  MujocoDisturbance disturbance;
  auto no_body = lateral_push(1.0);
  no_body.body = "no_such_body";
  auto no_direction = lateral_push(1.0);
  no_direction.direction = {0.0, 0.0, 0.0};
  auto no_duration = lateral_push(1.0);
  no_duration.duration_s = 0.0;
  EXPECT_TRUE(disturbance.configure(*model_, no_body).has_value());
  EXPECT_TRUE(disturbance.configure(*model_, no_direction).has_value());
  EXPECT_TRUE(disturbance.configure(*model_, no_duration).has_value());
  EXPECT_TRUE(disturbance.configure(*model_, lateral_push(-5.0)).has_value());
}

}  // namespace
