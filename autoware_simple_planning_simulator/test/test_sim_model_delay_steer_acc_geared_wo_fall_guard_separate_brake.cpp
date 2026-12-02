// Copyright 2026 The Autoware Foundation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "autoware/simple_planning_simulator/vehicle_model/sim_model_delay_steer_acc_geared_wo_fall_guard_separate_brake.hpp"

#include <autoware_vehicle_msgs/msg/gear_command.hpp>

#include <gtest/gtest.h>

#include <cstddef>

namespace autoware::simulator::simple_planning_simulator
{
namespace
{
constexpr double vx_lim = 50.0;
constexpr double steer_lim = 0.6;
constexpr double vx_rate_lim = 7.0;
constexpr double steer_rate_lim = 5.0;
constexpr double wheelbase = 2.79;
constexpr double dt = 0.025;
constexpr double acc_delay = 0.1;
constexpr double acc_time_constant = 0.1;
constexpr double steer_delay = 0.1;
constexpr double steer_time_constant = 0.1;
constexpr double steer_dead_band = 0.0;
constexpr double steer_bias = 0.0;
constexpr double debug_acc_scaling_factor = 1.0;
constexpr double debug_steer_scaling_factor = 1.0;
constexpr double k_us = 0.0;

constexpr double initial_vx = 5.0;
constexpr double brake_cmd = -3.0;

constexpr double late_brake_delay = 0.3;
// 0.2 s is past the accel dead time but short of the brake one
constexpr size_t short_run = 8;
static_assert(short_run * dt > acc_delay && short_run * dt < late_brake_delay);
constexpr size_t long_run = 20;

SimModelDelaySteerAccGearedWoFallGuardSeparateBrake make_model(
  const double brake_delay, const double brake_time_constant,
  const double debug_brake_scaling_factor)
{
  return SimModelDelaySteerAccGearedWoFallGuardSeparateBrake(
    vx_lim, steer_lim, vx_rate_lim, steer_rate_lim, wheelbase, dt, acc_delay, acc_time_constant,
    steer_delay, steer_time_constant, steer_dead_band, steer_bias, debug_acc_scaling_factor,
    debug_steer_scaling_factor, k_us, brake_delay, brake_time_constant, debug_brake_scaling_factor);
}

// The reference brakes with the accel parameters, which is what every unset brake parameter falls
// back to.
SimModelDelaySteerAccGearedWoFallGuardSeparateBrake make_reference_model()
{
  return make_model(acc_delay, acc_time_constant, debug_acc_scaling_factor);
}

// Drive forward at `initial_vx`, hold the brake command, and return the velocity.
double velocity_after_braking(SimModelInterface & model, const size_t steps)
{
  Eigen::VectorXd state = Eigen::VectorXd::Zero(model.getDimX());
  state(3) = initial_vx;  // IDX::VX
  model.setState(state);
  Eigen::VectorXd input(4);
  input << brake_cmd, autoware_vehicle_msgs::msg::GearCommand::DRIVE, 0.0, 0.0;
  model.setInput(input);
  for (size_t i = 0; i < steps; ++i) {
    model.update(dt);
  }
  return model.getVx();
}
}  // namespace

// The brake channel carries its own dead time, time constant and scaling factor. The accel
// parameters are held at their defaults throughout, so each test varies one brake parameter.

TEST(SimModelDelaySteerAccGearedWoFallGuardSeparateBrake, BrakeCommandWaitsForBrakeTimeDelay)
{
  auto reference = make_reference_model();
  auto late = make_model(late_brake_delay, acc_time_constant, debug_acc_scaling_factor);

  const double reference_vx = velocity_after_braking(reference, short_run);
  const double late_vx = velocity_after_braking(late, short_run);

  // the brake follows its own dead time, not the accel one
  EXPECT_LT(reference_vx, initial_vx);
  EXPECT_DOUBLE_EQ(late_vx, initial_vx);
}

TEST(
  SimModelDelaySteerAccGearedWoFallGuardSeparateBrake,
  LargerBrakeTimeConstantBuildsUpDecelerationMoreSlowly)
{
  auto reference = make_reference_model();
  auto sluggish = make_model(acc_delay, 0.5, debug_acc_scaling_factor);

  const double reference_vx = velocity_after_braking(reference, long_run);
  const double sluggish_vx = velocity_after_braking(sluggish, long_run);

  EXPECT_GT(sluggish_vx, reference_vx);
}

TEST(SimModelDelaySteerAccGearedWoFallGuardSeparateBrake, SmallerBrakeScalingFactorBrakesLess)
{
  auto reference = make_reference_model();
  auto weak = make_model(acc_delay, acc_time_constant, 0.5);

  const double reference_vx = velocity_after_braking(reference, long_run);
  const double weak_vx = velocity_after_braking(weak, long_run);

  EXPECT_GT(weak_vx, reference_vx);
}

}  // namespace autoware::simulator::simple_planning_simulator
