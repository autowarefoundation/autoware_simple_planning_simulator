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

SimModelDelaySteerAccGearedWoFallGuardSeparateBrake make_model(
  const double brake_delay, const double brake_time_constant,
  const double debug_brake_scaling_factor)
{
  return SimModelDelaySteerAccGearedWoFallGuardSeparateBrake(
    vx_lim, steer_lim, vx_rate_lim, steer_rate_lim, wheelbase, dt, acc_delay, acc_time_constant,
    steer_delay, steer_time_constant, steer_dead_band, steer_bias, debug_acc_scaling_factor,
    debug_steer_scaling_factor, k_us, brake_delay, brake_time_constant, debug_brake_scaling_factor);
}

// Drive forward at `initial_vx`, hold the given pedal command, and return the velocity.
double velocity_after(SimModelInterface & model, const double cmd, const size_t steps)
{
  Eigen::VectorXd state = Eigen::VectorXd::Zero(model.getDimX());
  state(3) = initial_vx;  // IDX::VX
  model.setState(state);
  Eigen::VectorXd input(4);
  input << cmd, autoware_vehicle_msgs::msg::GearCommand::DRIVE, 0.0, 0.0;
  model.setInput(input);
  for (size_t i = 0; i < steps; ++i) {
    model.update(dt);
  }
  return model.getVx();
}
}  // namespace

// The brake channel carries its own dead time, time constant and scaling factor. The accel
// parameters are held at their defaults throughout, so each case varies one brake parameter.
TEST(SimModelDelaySteerAccGearedWoFallGuardSeparateBrake, BrakeChannelHasItsOwnParameters)
{
  // the reference brakes with the accel parameters, which is what every unset one falls back to
  auto reference = make_model(acc_delay, acc_time_constant, debug_acc_scaling_factor);

  // dead time: 0.2 s is past the accel dead time but short of the brake one, so the longer dead
  // time holds the command back while the reference is already slowing down
  constexpr size_t short_run = 8;
  static_assert(short_run * dt > acc_delay && short_run * dt < 0.3);
  auto late = make_model(0.3, acc_time_constant, debug_acc_scaling_factor);
  EXPECT_LT(velocity_after(reference, brake_cmd, short_run), initial_vx);
  EXPECT_DOUBLE_EQ(velocity_after(late, brake_cmd, short_run), initial_vx);

  // time constant: a smaller one builds the deceleration up faster
  constexpr size_t long_run = 20;
  auto sluggish = make_model(acc_delay, 0.5, debug_acc_scaling_factor);
  EXPECT_GT(
    velocity_after(sluggish, brake_cmd, long_run), velocity_after(reference, brake_cmd, long_run));

  // scaling factor: a smaller one brakes less
  auto weak = make_model(acc_delay, acc_time_constant, 0.5);
  EXPECT_GT(
    velocity_after(weak, brake_cmd, long_run), velocity_after(reference, brake_cmd, long_run));
}

}  // namespace autoware::simulator::simple_planning_simulator
