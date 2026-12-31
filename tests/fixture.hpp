// SPDX-License-Identifier: Apache-2.0
// Adapted from FHU-RoboMaster/SynergeticGimbal. Changes described in NOTICE.
#pragma once

#include "../AutoSynergeticGimbal.hpp"

inline AutoSynergeticControlParam Calibration()
{
  AutoSynergeticControlParam p;
  p.calibrated = true;
  p.small_min = -0.5f;
  p.small_max = 0.6f;
  p.pit_min = -0.2f;
  p.pit_max = 0.4f;
  p.big_ratio = 4;
  p.big_unlimited = true;
  p.pid_pit_angle = {1, 8, 0, 0, 0, 10, false};
  p.pid_yaw_angle = {1, 12, 0, 0, 0, 10, true};
  p.pid_yaw_omega = p.pid_pit_omega = {1, 1, 1, 0, 0.5f, 2, false};
  p.pid_big_follow = {1, 4, 0, 0, 0, 1, false};
  p.pid_big_omega = {1, 1.4f, 0, 0, 0, 0.5f, false};
  return p;
}

inline AutoSynergetic::Sample Ready(uint64_t now = 200000)
{
  AutoSynergetic::Sample s{};
  s.now = s.head_gyro_stamp = s.head_euler_stamp = s.big_gyro_stamp = s.big_euler_stamp =
      s.command_stamp = s.small_stamp = s.pit_stamp = s.big_stamp = now;
  s.period = 1000;
  s.small_state = s.big_state = s.pit_state = 1;
  s.manual_online = s.small_ok = s.pit_ok = s.big_ok = true;
  return s;
}

// Host-only values. Use the sentry PID limits, with simple joint coordinates.
inline AutoSynergeticControlParam AutoCalibration()
{
  auto p = Calibration();
  p.auto_enabled = true;
  p.auto_timeout_us = 5000;
  p.big_unlimited = false;
  p.big_min = -4;
  p.big_max = 4;
  p.patrol_yaw_rate = 0.5f;
  p.patrol_range = 0.08f;
  p.patrol_omega = LibXR::TWO_PI;
  p.j_yaw = p.j_pit = 0.1f;
  p.pid_big_hold = {1, 3, 0, 0, 0, 1, false};
  p.pid_yaw_angle = {1, 12, 0, 0.004f, 0, 10, false};
  p.pid_yaw_omega = {1, 0.32f, 1.6f, 0, 0.25f, 0.8f, false};
  p.pid_pit_omega = {1, 0.35f, 1.5f, 0, 0.357f, 2.5f, false};
  p.pid_big_omega = {1, 0.75f, 0, 0, 0, 0.45f, false};
  return p;
}

// Synthetic plant, never used as firmware calibration. Bit 0/1/2 selects
// pitch/small yaw/big yaw respectively.
inline AutoSynergeticControlParam Mixed(unsigned mask, bool automatic = true)
{
  auto p = automatic ? AutoCalibration() : Calibration();
  auto& m = p.mbc;
  m.enable_pit = mask & 1;
  m.enable_small_yaw = mask & 2;
  m.enable_big_yaw = mask & 4;
  m.j_pit = 0.1f;
  m.j_yaw0 = 0.08f;
  m.j_big = 0.25f;
  m.pit_kp = 80;
  m.yaw_kp = 120;
  m.pit_kd = m.yaw_kd = 10;
  m.big_kd = 3;
  m.pit_wo = m.yaw_wo = m.big_wo = 30;
  m.pit_wmax = m.yaw_wmax = 10;
  m.pit_torque_max = 2.5f;
  m.yaw_torque_max = 0.8f;
  m.big_torque_max = 0.45f;
  return p;
}
