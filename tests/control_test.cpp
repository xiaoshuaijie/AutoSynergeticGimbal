// SPDX-License-Identifier: Apache-2.0
// Adapted from FHU-RoboMaster/SynergeticGimbal. Changes described in NOTICE.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

#include "fixture.hpp"

using namespace AutoSynergetic;

static void Near(float a, float b, int line = __builtin_LINE())
{
  if (!(std::abs(a - b) < 1e-5f)) std::fprintf(stderr, "line %d: %g != %g\n", line, a, b);
  assert(std::abs(a - b) < 1e-5f);
}

static void Off(const Output& out)
{
  assert(out.state != State::ACTIVE);
  assert(out.yaw_torque == 0 && out.pit_torque == 0 && out.big_torque == 0);
}

static void Pending(const Output& out)
{
  Off(out);
  assert(out.state == State::ENABLING && out.fault == Fault::NONE);
}

static Output Activate(Controller& c, const Sample& s, Mode mode = Mode::FOLLOW)
{
  Pending(c.Step(mode, Ready(s.now - 1000)));
  const auto out = c.Step(mode, s);
  assert(out.state == State::ACTIVE);
  return out;
}

static void ExpectFault(Sample bad, Fault expected)
{
  Controller c(Calibration());
  Activate(c, Ready(bad.now - 1000));
  const auto out = c.Step(Mode::FOLLOW, bad);
  Off(out);
  assert(out.state == State::FAULT && out.fault == expected);
  assert(c.Step(Mode::FOLLOW, Ready()).fault == expected);
  Off(c.Step(Mode::RELAX, Ready()));
  auto next = Ready(202000);
  next.yaw = -1.8f;
  const auto resumed = Activate(c, next);
  Near(resumed.yaw_target, next.yaw);
  Near(resumed.yaw_torque, 0);
}

static void Safety()
{
  auto p = Calibration();
  auto s = Ready();
  assert(Controller({}).Step(Mode::FOLLOW, s).fault == Fault::CONFIG);
  p.calibrated = false;
  assert(Controller(p).Step(Mode::FOLLOW, s).fault == Fault::CONFIG);
  p = Calibration();
  p.big_ratio = 0;
  assert(Controller(p).Step(Mode::FOLLOW, s).fault == Fault::CONFIG);
  p = Calibration();
  p.pid_big_omega.out_limit = 0;
  assert(Controller(p).Step(Mode::FOLLOW, s).fault == Fault::CONFIG);
  p = Calibration();
  assert(Controller(p).Step(Mode::CONTINUOUS, s).fault == Fault::CONTINUOUS_BLOCKED);
  p.allow_continuous = true;
  Controller continuous(p);
  Activate(continuous, s, Mode::CONTINUOUS);
  p.big_unlimited = false;
  p.big_min = -3.2f;
  p.big_max = 3.2f;
  assert(Controller(p).Step(Mode::CONTINUOUS, s).fault == Fault::CONTINUOUS_BLOCKED);
  s.big_position = 3.3f;
  assert(Controller(p).Step(Mode::FOLLOW, s).fault == Fault::TRAVEL);
  for (auto stamp : {&Sample::head_euler_stamp, &Sample::head_gyro_stamp,
                     &Sample::big_euler_stamp, &Sample::big_gyro_stamp})
  {
    s = Ready();
    s.*stamp -= 50001;
    ExpectFault(s, Fault::IMU);
  }
  for (auto stamp : {&Sample::small_stamp, &Sample::pit_stamp, &Sample::big_stamp})
  {
    s = Ready();
    s.*stamp = 0;
    ExpectFault(s, Fault::MOTOR);
    s.*stamp = s.now - 50001;
    ExpectFault(s, Fault::MOTOR);
    s.*stamp = s.now + 1;
    ExpectFault(s, Fault::MOTOR);
  }
  s = Ready();
  s.command_stamp -= 100001;
  ExpectFault(s, Fault::COMMAND);
  s = Ready();
  s.manual_online = false;
  ExpectFault(s, Fault::COMMAND);
  s = Ready();
  s.period = 11000;
  ExpectFault(s, Fault::TIMING);
  s = Ready();
  s.big_rate = std::numeric_limits<float>::quiet_NaN();
  ExpectFault(s, Fault::IMU);
  s = Ready();
  s.small_temp = 76;
  ExpectFault(s, Fault::TEMPERATURE);
  s = Ready();
  s.pit_state = 8;
  ExpectFault(s, Fault::MOTOR);
  s = Ready();
  s.big_state = 0;
  ExpectFault(s, Fault::MOTOR);
  s = Ready();
  s.small_position = -0.56f;
  ExpectFault(s, Fault::TRAVEL);
}

static void TimingBoundaries()
{
  Controller c(Calibration());
  Activate(c, Ready());

  // 各数据源恰好达到允许的最大年龄。 / Each sample is exactly at its age limit.
  auto s = Ready(210000);
  s.period = 10000;
  s.command_stamp -= 100000;
  s.head_gyro_stamp -= 50000;
  s.big_stamp -= 50000;
  assert(c.Step(Mode::FOLLOW, s).state == State::ACTIVE);

  s = Ready();
  s.command_stamp = 0;
  ExpectFault(s, Fault::COMMAND);
  s.command_stamp = s.now + 1;
  ExpectFault(s, Fault::COMMAND);
  s = Ready();
  s.big_gyro_stamp = s.now + 1;
  ExpectFault(s, Fault::IMU);

  // 多项异常同时出现时，周期故障优先。 / Timing takes priority over input faults.
  s.period = 10001;
  s.manual_online = false;
  ExpectFault(s, Fault::TIMING);
}

// 用 STM32 的回绕上界检查使能和反馈时效。
// Exercise arming and freshness with the STM32 clock's wrap range.
static void ClockWrap()
{
  struct TestClock : LibXR::Timebase
  {
    using Timebase::ConfigureWrapRange;
    using Timebase::GetConfiguredWrapRangeUs;
  };
  constexpr uint64_t WRAP = (uint64_t{1} << 32) * 1000;
  const auto original = TestClock::GetConfiguredWrapRangeUs();
  TestClock::ConfigureWrapRange(WRAP - 1, UINT32_MAX);
  assert(Fresh(500, WRAP - 500, 1000));
  assert(!Fresh(500, WRAP - 501, 1000));
  assert(!Fresh(500, 501, 50000));
  assert(!Fresh(500, 0, 50000));
  assert(!Fresh(500, UINT64_MAX, 50000));

  auto p = Calibration();
  p.big_period = 4;
  Controller c(p);
  Pending(c.Step(Mode::FOLLOW, Ready(WRAP - 1500)));
  auto s = Ready(500);
  s.command_stamp = WRAP - 2000;
  s.pit_stamp = WRAP - 1500;
  Pending(c.Step(Mode::FOLLOW, s));
  s = Ready(1500);
  s.pit_stamp = WRAP - 500;
  assert(c.Step(Mode::FOLLOW, s).state == State::ACTIVE);

  // 使能后跨回绕收到的第一帧也算新反馈。
  // The first post-wrap frame also counts as a new frame for arming.
  Controller crossing(p);
  Pending(crossing.Step(Mode::FOLLOW, Ready(WRAP - 500)));
  assert(crossing.Step(Mode::FOLLOW, Ready(500)).state == State::ACTIVE);

  Controller timeout(p);
  Pending(timeout.Step(Mode::FOLLOW, Ready(WRAP - 50000)));
  assert(timeout.Step(Mode::FOLLOW, Ready(50000)).fault == Fault::ENABLE_TIMEOUT);
  TestClock::ConfigureWrapRange(original, UINT32_MAX);
}

static void FeedbackGap()
{
  auto p = Calibration();
  p.big_period = 4;
  for (uint64_t gap : {50000U, 51000U})
  {
    Controller c(p);
    Activate(c, Ready());
    for (uint64_t t = 1000; t < gap; t += 1000)
    {
      auto cached = Ready(200000 + t);
      cached.big_stamp = 200000;
      assert(c.Step(Mode::FOLLOW, cached).state == State::ACTIVE);
    }
    auto s = Ready(200000 + gap);
    s.big_position = 0.8f;
    const auto out = c.Step(Mode::FOLLOW, s);
    if (gap == 50000)
    {
      assert(out.state == State::ACTIVE);
      Near(out.big, 0.2f);
    }
    else
    {
      Off(out);
      assert(out.fault == Fault::DATUM_LOST);
      Near(out.big, 0);
      Off(c.Step(Mode::RELAX, Ready(252000)));
      assert(c.Step(Mode::FOLLOW, Ready(253000)).fault == Fault::DATUM_LOST);
    }
  }

  // 放松期间也检查丢圈，连续位置反馈则可以重新定位。
  // Track gaps in RELAX too. A continuous encoder supplies an absolute position.
  for (float period : {0.0f, 4.0f})
  {
    p.big_period = period;
    Controller c(p);
    Off(c.Step(Mode::RELAX, Ready()));
    Off(c.Step(Mode::RELAX, Ready(251000)));
    const auto out = c.Step(Mode::FOLLOW, Ready(252000));
    if (period == 0)
      Pending(out);
    else
      assert(out.fault == Fault::DATUM_LOST);
  }
}

static void DerivedOverflow()
{
  Controller c(Calibration());
  auto s = Ready();
  s.yaw_stick = 1;
  assert(Activate(c, s).yaw_torque > 0);
  s = Ready(201000);
  s.gyro_z = std::numeric_limits<float>::max();
  s.pitch = 1.5f;
  const auto out = c.Step(Mode::FOLLOW, s);
  Off(out);
  assert(out.fault == Fault::OUTPUT);
  assert(c.Step(Mode::FOLLOW, Ready(202000)).fault == Fault::OUTPUT);
  Off(c.Step(Mode::RELAX, Ready(203000)));
  Near(Activate(c, Ready(205000)).yaw_torque, 0);

  Controller pitch(Calibration());
  s = Ready();
  s.pitch = std::numeric_limits<float>::max();
  Activate(pitch, s);
  s = Ready(201000);
  s.pitch = -std::numeric_limits<float>::max();
  assert(pitch.Step(Mode::FOLLOW, s).fault == Fault::OUTPUT);
}

static void HalfTurnDirection()
{
  for (bool cycle : {false, true})
  {
    for (float sign : {-1.0f, 1.0f})
    {
      auto p = Calibration();
      p.small_min = -1.9f;
      p.small_max = 1.9f;
      p.pid_yaw_angle.cycle = cycle;
      Controller c(p);
      Activate(c, Ready());
      auto s = Ready(201000);
      s.small_position = -sign * 1.899f;
      s.yaw = -sign * static_cast<float>(LibXR::PI);
      const auto out = c.Step(Mode::FOLLOW, s);
      assert(out.state == State::ACTIVE && sign * out.yaw_torque > 0);
    }
  }
}

static void Arming()
{
  // 第 100 个间隔结束时已等待 99900 µs。 / Last pending tick at 99,900 µs.
  for (uint64_t elapsed : {99999U, 100000U, 100899U})
  {
    Controller c(Calibration());
    for (uint64_t i = 0; i <= 100; ++i)
    {
      auto s = Ready(200000 + 999 * i);
      s.period = 999;
      s.big_state = 0;
      Pending(c.Step(Mode::FOLLOW, s));
    }
    auto ready = Ready(200000 + elapsed);
    ready.period = elapsed - 99900;
    ready.yaw_stick = 1;
    const auto out = c.Step(Mode::FOLLOW, ready);
    if (elapsed < 100000)
      assert(out.state == State::ACTIVE && out.yaw_torque > 0);
    else
    {
      Off(out);
      assert(out.state == State::FAULT && out.fault == Fault::ENABLE_TIMEOUT);
      assert(c.Step(Mode::FOLLOW, Ready(302000)).fault == Fault::ENABLE_TIMEOUT);
      Off(c.Step(Mode::RELAX, Ready(303000)));
      Activate(c, Ready(305000));
    }
  }

  Controller c(Calibration());
  auto s = Ready();
  s.big_state = s.pit_state = 0;
  Pending(c.Step(Mode::FOLLOW, s));
  s = Ready(300000);
  s.pit_state = 0;
  assert(c.Step(Mode::FOLLOW, s).fault == Fault::ENABLE_TIMEOUT);
}

static void Rearming()
{
  for (auto stamp : {&Sample::pit_stamp, &Sample::big_stamp, &Sample::small_stamp})
  {
    Controller c(Calibration());
    Activate(c, Ready());
    Off(c.Step(Mode::RELAX, Ready(201000)));

    auto cached = Ready(202000);
    cached.yaw_stick = 1;
    cached.pit_stamp = cached.big_stamp = cached.small_stamp = 200000;
    Pending(c.Step(Mode::FOLLOW, cached));
    auto partial = Ready(203000);
    partial.*stamp = 200000;
    Pending(c.Step(Mode::FOLLOW, partial));
    partial = Ready(204000);
    partial.*stamp = cached.now;
    Pending(c.Step(Mode::FOLLOW, partial));

    // 失能回包迟到时仍在使能中。 / A delayed disable reply must not trip MOTOR.
    auto disabled = Ready(205000);
    disabled.pit_state = disabled.big_state = 0;
    Pending(c.Step(Mode::FOLLOW, disabled));
    disabled = Ready(206000);
    disabled.big_state = 0;
    Pending(c.Step(Mode::FOLLOW, disabled));
    auto ready = Ready(207000);
    ready.pit_stamp = 206000;
    ready.yaw_stick = 1;
    const auto out = c.Step(Mode::FOLLOW, ready);
    assert(out.state == State::ACTIVE && out.yaw_torque > 0);
  }
}

static void Tracking()
{
  auto p = Calibration();
  auto s = Ready();
  s.big_position = 1.2f;
  s.small_position = 0.2f;
  Controller c(p);
  auto out = Activate(c, s);
  Near(out.big, 0.3f);
  Near(out.big_rate_target, 0.8f);
  Near(out.big_torque, 0.5f);
  Near(out.yaw_torque, 0);
  s.small_position = -0.4f;
  out = c.Step(Mode::FOLLOW, s);
  Near(out.big_rate_target, -1);
  Near(out.big_torque, -0.5f);
  p.follow_sign = -1;
  Controller reverse(p);
  Near(Activate(reverse, s).big_rate_target, 1);
  s.small_position = p.deadband;
  s.big_rate = 0.1f;
  out = reverse.Step(Mode::FOLLOW, s);
  Near(out.big_rate_target, 0);
  Near(out.big_torque, -0.14f);

  p = Calibration();
  p.big_period = static_cast<float>(LibXR::TWO_PI);
  p.big_zero = 3.1f;
  Controller geared(p);
  s = Ready();
  s.big_position = 3.12f;
  Near(geared.Step(Mode::RELAX, s).big, 0.005f);
  s = Ready(201000);
  s.big_position = -3.12f;
  Near(geared.Step(Mode::FOLLOW, s).big, (p.big_period - 6.22f) / 4);
  s.big_ok = false;
  Off(geared.Step(Mode::RELAX, s));
  s.big_ok = true;
  assert(geared.Step(Mode::FOLLOW, s).fault == Fault::DATUM_LOST);
}

static void WrapBoundaries()
{
  const float pi = static_cast<float>(LibXR::PI);
  for (float sign : {-1.0f, 1.0f})
  {
    // 恰好半圈时保留方向。 / Preserve the direction of an exact half turn.
    assert(Wrap(sign * pi) == sign * pi);
    auto p = Calibration();
    p.big_period = 4.0f;
    Controller c(p);
    auto s = Ready();
    s.big_position = sign * 2.0f;
    Near(c.Step(Mode::RELAX, s).big, sign * 0.5f);
    s = Ready(201000);
    s.big_position = -sign * 1.0f;
    Near(c.Step(Mode::FOLLOW, s).big, sign * 0.75f);
  }

  // 行程检查用累积角，不能用发布给底盘的单圈角。
  // Check travel with the accumulated angle, even after the reported angle wraps.
  auto p = Calibration();
  p.big_period = 4.0f;
  p.big_ratio = 1.0f;
  p.big_unlimited = false;
  p.big_limits_unwrapped = true;
  p.big_min = -5.0f;
  p.big_max = 4.0f;
  Controller c(p);
  auto s = Ready();
  s.big_position = 1.5f;
  Near(Activate(c, s).big, 1.5f);
  s = Ready(201000);
  s.big_position = -1.0f;
  Near(c.Step(Mode::FOLLOW, s).big, 3.0f);
  const auto out = c.Step(Mode::FOLLOW, Ready(202000));
  Near(out.big, Wrap(4.0f));
  Off(out);
  assert(out.fault == Fault::TRAVEL);
}

static void AbsoluteStops()
{
  auto p = Calibration();
  p.small_zero = 3.2581754f;
  p.small_min = 2.8881754f;
  p.small_max = 3.7681754f;
  p.pit_zero = 5.718816f;
  p.pit_min = 5.687f;
  p.pit_max = 6.066f;
  p.big_zero = 1.4283972f;
  p.big_ratio = 1;
  p.big_period = static_cast<float>(LibXR::TWO_PI);
  p.big_unlimited = false;
  auto s = Ready();
  s.small_position = p.small_zero;
  s.pit_position = p.pit_zero;
  s.big_position = p.big_zero;
  // The sentry's pending platform calibration must block even a manual enable.
  assert(Controller(p).Step(Mode::FOLLOW, s).fault == Fault::CONFIG);
  p.big_min = 0.0f;  // Zero itself is a valid absolute reading at one stop.
  p.big_max = -2.8f;
  const Kinematics k(p);
  Near(k.SmallMin(), -0.37f);
  Near(k.SmallMax(), 0.51f);
  Near(k.PitMin(), -0.031816f);
  Near(k.PitMax(), 0.347184f);
  Near(k.BigMin(), -p.big_zero);
  Near(k.BigMax(), p.big_period - 2.8f - p.big_zero);
  Controller c(p);
  Pending(c.Step(Mode::FOLLOW, s));
  s.small_position = p.small_max + 0.06f;
  assert(c.Step(Mode::FOLLOW, s).fault == Fault::TRAVEL);

  for (auto bad :
       {&AutoSynergeticControlParam::small_min, &AutoSynergeticControlParam::small_max,
        &AutoSynergeticControlParam::big_min, &AutoSynergeticControlParam::big_max,
        &AutoSynergeticControlParam::pit_min, &AutoSynergeticControlParam::pit_max})
  {
    auto invalid = p;
    invalid.*bad = std::numeric_limits<float>::quiet_NaN();
    assert(Controller(invalid).Step(Mode::FOLLOW, s).fault == Fault::CONFIG);
  }
  p.big_unlimited = true;
  assert(Controller(p).Step(Mode::FOLLOW, s).fault == Fault::CONFIG);
  p.big_unlimited = false;
  std::swap(p.big_min, p.big_max);
  assert(Controller(p).Step(Mode::FOLLOW, s).fault == Fault::CONFIG);

  // Signed encoder seam, asymmetric stops and a non-unit gear ratio.
  p = Calibration();
  p.big_unlimited = false;
  p.big_period = 4;
  p.big_zero = 1.75f;
  p.big_min = 0.75f;
  p.big_max = -1.75f;
  Near(Kinematics(p).BigMin(), -0.25f);
  Near(Kinematics(p).BigMax(), 0.125f);
  for (float end : {p.big_min, p.big_max})
  {
    Controller bounded(p);
    auto start = Ready(199000);
    start.big_position = p.big_zero;
    Pending(bounded.Step(Mode::FOLLOW, start));
    s = Ready();
    s.big_position = end == p.big_min ? 0.76f : -1.76f;
    assert(bounded.Step(Mode::FOLLOW, s).state == State::ACTIVE);
    s = Ready(201000);
    s.big_position = end;
    auto out = bounded.Step(Mode::FOLLOW, s);
    Off(out);
    assert(out.fault == Fault::TRAVEL);
  }
}

static void OppositePitchFeedback()
{
  auto p = Calibration();
  p.pit_zero = 5.718816f;
  p.pit_min = 5.687f;
  p.pit_max = 6.066f;
  p.pit_sign = -1.0f;
  p.pid_pit_omega = {1, 0.35f, 1.5f, 0, 0.357f, 2.5f, false};
  Controller c(p);
  // Neutral stick trace: decreasing encoder angle accompanies increasing IMU pitch.
  auto s = Ready(199000);
  s.pit_position = 6.055f;
  s.pitch = -0.373f;
  Pending(c.Step(Mode::FOLLOW, s));
  s = Ready();
  s.pit_position = 6.055f;
  s.pitch = -0.373f;
  Near(c.Step(Mode::FOLLOW, s).pit_torque, 0);
  s = Ready(201000);
  s.pit_position = 6.027f;
  s.pitch = -0.3704f;
  s.gyro_y = 0.5909f;
  auto out = c.Step(Mode::FOLLOW, s);
  assert(out.state == State::ACTIVE && out.pit_torque > 0);
  s = Ready(202000);
  s.pit_position = 5.866f;
  s.pitch = -0.270f;
  s.gyro_y = 2.863f;
  out = c.Step(Mode::FOLLOW, s);
  assert(out.state == State::ACTIVE && out.pit_torque > 0);
}

static void PlatformSoftStops()
{
  auto p = Calibration();
  p.big_unlimited = false;
  p.big_ratio = 1;
  p.big_zero = 1.4283972f;
  p.big_min = 0.231395f;
  p.big_max = 2.0744047f;
  p.big_period = static_cast<float>(LibXR::TWO_PI);
  for (float sign : {-1.0f, 1.0f})
  {
    const float end = sign < 0 ? p.big_min : p.big_max;
    Controller c(p);
    auto start = Ready(199000);
    start.big_position = p.big_zero;
    Pending(c.Step(Mode::FOLLOW, start));
    auto s = Ready();
    s.small_position = 0.25f * sign;
    s.big_position = end - 0.10f * sign;
    auto out = c.Step(Mode::FOLLOW, s);
    assert(out.state == State::ACTIVE);
    Near(out.big_rate_target, sign * 0.2f);

    // An outward request must not disarm the chassis at the software stop.
    for (int i = 0; i < 100; ++i)
    {
      s = Ready(201000 + 1000 * i);
      s.big_position = end - 0.01f * sign;
      s.small_position = 0.25f * sign;
      s.yaw_stick = sign;
      s.big_rate = -0.1f * sign;
      out = c.Step(Mode::FOLLOW, s);
      assert(out.state == State::ACTIVE && out.fault == Fault::NONE);
      Near(out.big_rate_target, 0);
      Near(out.big_torque, 0);
    }
    s.big_rate = 0.1f * sign;
    out = c.Step(Mode::FOLLOW, s);
    assert(out.big_torque * sign < 0);  // Braking is still allowed.
    s.yaw_stick = -sign;
    s.big_rate = 0;
    s.small_position = -0.1f * sign;
    out = c.Step(Mode::FOLLOW, s);
    assert(out.state == State::ACTIVE && out.big_torque * sign < 0);
    Near(out.big_rate_target, -0.4f * sign);

    // Reaching the original hard boundary still latches the fault.
    s.big_position = end + sign * 0.001f;
    ++s.big_stamp;
    ++s.now;
    out = c.Step(Mode::FOLLOW, s);
    Off(out);
    assert(out.fault == Fault::TRAVEL);
    assert(c.Step(Mode::FOLLOW, Ready(301000)).fault == Fault::TRAVEL);
  }
}

static void Limits(float angle_i)
{
  for (float sign : {-1.0f, 1.0f})
  {
    auto p = Calibration();
    // Both single-turn axes straddle the encoder seam at 0 / 2π.
    p.small_zero = 0.1f;
    p.small_min = static_cast<float>(LibXR::TWO_PI) - 0.4f;
    p.small_max = 0.7f;
    p.pit_zero = 0.1f;
    p.pit_min = static_cast<float>(LibXR::TWO_PI) - 0.1f;
    p.pit_max = 0.5f;
    p.pid_yaw_angle.i = p.pid_pit_angle.i = angle_i;
    p.pid_yaw_angle.i_limit = p.pid_pit_angle.i_limit = 0.5f;
    Controller c(p);
    Pending(c.Step(Mode::FOLLOW, Ready(199000)));
    auto s = Ready();
    s.yaw = sign * 3.14f;
    s.yaw_stick = s.pit_stick = sign;
    s.small_position = (sign > 0 ? p.small_max : p.small_min) - sign * 0.01f;
    s.pit_position = (sign > 0 ? p.pit_min : p.pit_max) + sign * 0.02f;
    Output out{};
    for (int i = 0; i < 100; ++i) out = c.Step(Mode::FOLLOW, s);
    Near(Wrap(out.yaw_target - s.yaw), sign * 0.01f);
    Near(out.pit_target, sign * 0.02f);
    s.small_position = sign > 0 ? p.small_max : p.small_min;
    s.pit_position = sign > 0 ? p.pit_min : p.pit_max;
    out = c.Step(Mode::FOLLOW, s);
    Near(out.yaw_torque, 0);
    Near(out.pit_torque, 0);
    s.yaw_stick = s.pit_stick = -sign;
    out = c.Step(Mode::FOLLOW, s);
    assert(sign * out.yaw_torque < 0 && sign * out.pit_torque > 0);
  }
}

static void InertialHold()
{
  // 平台向头部靠拢，头部保持世界方向。 / Platform catches up with a fixed head.
  Controller c(Calibration());
  Pending(c.Step(Mode::FOLLOW, Ready(199000)));
  for (int i = 0; i <= 20; ++i)
  {
    auto s = Ready(200000 + 1000 * i);
    s.yaw = 0.20f;
    s.big_yaw = i * 0.01f;
    s.big_position = s.big_yaw * 4;
    s.small_position = s.yaw - s.big_yaw;
    const auto out = c.Step(Mode::FOLLOW, s);
    assert(out.state == State::ACTIVE);
    Near(out.big, s.big_yaw);
    Near(out.yaw_target, s.yaw);
    Near(out.yaw_torque, 0);
    Near(out.big_rate_target, s.small_position > 0.03f ? 4 * s.small_position : 0);
  }

  // 头部航向穿过 ±π 后仍应沿短路径返回。 / Shortest path across the yaw seam.
  auto s = Ready();
  s.yaw = 3.14f;
  Controller crossing(Calibration());
  Activate(crossing, s);
  s.yaw = -3.14f;
  auto out = crossing.Step(Mode::FOLLOW, s);
  assert(out.yaw_torque < 0 && out.yaw_torque > -0.1f);
  s = Ready();
  s.big_temp = 91;
  ExpectFault(s, Fault::TEMPERATURE);
  s = Ready();
  s.small_state = 0;
  ExpectFault(s, Fault::MOTOR);
}

static Sample Local(uint64_t now, bool target = true)
{
  auto s = Ready(now);
  auto& in = s.input;
  in.local = in.new_rc = true;
  in.left_edge = now == 200000;
  in.rc_stamp = now;
  in.rc_seq = static_cast<uint32_t>(now);
  in.left = 2;
  in.right = 3;
  in.neutral = true;
  in.admission = Reason::NONE;
  in.meta = {now - 1, 1, static_cast<uint32_t>(now), true, target};
  return s;
}

static void StartAuto(Controller& c, bool target = true, Mode mode = Mode::AUTOPATROL)
{
  auto s = Local(200000, target);
  if (mode == Mode::FOLLOW) s.input.left = 3;
  Pending(c.Step(mode, s));
}

static void AutomaticTargets()
{
  const auto mode = Mode::AUTOPATROL;
  Controller disabled(Calibration());
  auto request = Local(200000);
  auto denied = disabled.Step(mode, request);
  assert(denied.state == State::RELAX && denied.reason == Reason::DISABLED);
  request.input.left = 3;
  request.input.right = 1;
  Pending(disabled.Step(Mode::FOLLOW, request));
  request = Local(201000);
  request.input.left = 3;
  request.input.right = 1;
  assert(disabled.Step(Mode::FOLLOW, request).chassis_allowed);
  request.input.stop = true;
  Off(disabled.Step(Mode::FOLLOW, request));
  auto p = AutoCalibration();
  Controller a(p), b(p);
  StartAuto(a, false, Mode::FOLLOW);
  Pending(b.Step(Mode::FOLLOW, Ready()));
  for (int i = 1; i < 600; i++)
  {
    auto s = Local(200000 + 1000 * i, false);
    s.input.left = 3;
    s.yaw_stick = i < 300 ? 1.2f : -0.7f;
    s.pit_stick = 0.9f;
    auto fallback = a.Step(Mode::FOLLOW, s);
    s.input = {};
    auto manual = b.Step(Mode::FOLLOW, s);
    assert(fallback.automatic && fallback.behavior == Behavior::MANUAL);
    Near(fallback.yaw_target, manual.yaw_target);
    Near(fallback.pit_torque, manual.pit_torque);
    Near(fallback.yaw_torque, manual.yaw_torque);
  }
  for (float sign : {-1.f, 1.f})
  {
    p.pit_sign = sign;
    Controller c(p);
    StartAuto(c);
    auto s = Local(201000);
    s.yaw = 3.13f;
    auto& f = s.input.target;
    f.yaw = -3.13f;
    f.pit = sign * 90;
    auto o = c.Step(mode, s);
    assert(o.yaw_torque > 0 && o.pit_torque > 0);
    Near(o.yaw_target, -3.13f);
    Near(o.pit_target, sign * p.pit_max);
    for (float dir : {-1.f, 1.f})
    {
      s.yaw = 0;
      s.small_position = dir > 0 ? p.small_max : p.small_min;
      s.pit_position = dir > 0 ? p.pit_max : p.pit_min;
      f.yaw = dir * 2;
      f.pit = sign * dir * 9;
      f.yaw_dot = f.yaw_ddot = dir * 100;
      f.pit_dot = f.pit_ddot = sign * dir * 100;
      o = c.Step(mode, s);
      Near(o.yaw_ff, 0);
      Near(o.pit_ff, 0);
      Near(o.yaw_torque_ff, 0);
      Near(o.pit_torque_ff, 0);
      assert(o.yaw_torque * dir <= 0 && o.pit_torque * dir <= 0);
      const float yaw_i = o.yaw_i, pit_i = o.pit_i;
      f.yaw_dot = f.yaw_ddot = -dir * 100;
      f.pit_dot = f.pit_ddot = -sign * dir * 100;
      o = c.Step(mode, s);
      Near(o.yaw_rate_target, -dir * 10);
      Near(o.pit_rate_target, -dir * sign * 10);
      Near(o.yaw_torque, -dir * 0.8f);
      Near(o.pit_torque, -dir * 2.5f);
      assert(std::abs(o.big_torque) <= 0.45f);
      Near(o.yaw_i, yaw_i);
      Near(o.pit_i, pit_i);
    }
    f.yaw = NAN;
    assert(c.Step(mode, s).fault == Fault::COMMAND);
  }
  for (float j : {0.f, 2.f})
  {
    p.j_yaw = j;
    p.pit_max_torque = 0.4f;
    p.big_max_torque = 0.2f;
    Controller c(p);
    StartAuto(c);
    auto s = Local(201000);
    s.small_position = 0.3f;
    s.input.target.yaw_ddot = std::numeric_limits<float>::max();
    s.input.target.pit_dot = 10;
    auto o = c.Step(mode, s);
    if (j)
    {
      Off(o);
      assert(o.fault == Fault::OUTPUT);
    }
    else
    {
      Near(o.yaw_torque_ff, 0);
      Near(std::abs(o.pit_torque), 0.4f);
      Near(o.big_torque, 0.2f);
    }
  }
  std::puts("C01 C02 C03 passed");
}

static void Patrol()
{
  const auto mode = Mode::AUTOPATROL;
  for (bool unlimited : {false, true})
    for (bool allow : {false, true})
    {
      auto p = AutoCalibration();
      p.big_unlimited = unlimited;
      p.allow_continuous = allow;
      if (unlimited) p.big_min = p.big_max = 0;
      Controller c(p);
      StartAuto(c, false);
      float prev = 0;
      for (int i = 0; i <= 3000; i++)
      {
        auto s = Local(201000 + 1000 * i, false);
        s.big_position = (i < 1500 ? 1.f : -1.f) *
                         (i == 0 || i == 1500 ? 3.81f : 3.60f + (i % 2 ? 0.01f : -0.01f));
        s.pit_position = p.pit_min + 0.0318f;
        auto o = c.Step(mode, s);
        assert(o.behavior == Behavior::PATROL && !o.chassis_allowed);
        Near(o.pit_target, 0.0318f * std::sin(i * 0.001f * p.patrol_omega));
        if (!unlimited)
          assert(i < 1500 ? o.yaw_target <= prev : o.yaw_target >= prev);
        else if (!allow)
          Near(o.yaw_target, 0);
        else
          assert(o.yaw_target >= prev && o.yaw_target > 0);
        prev = o.yaw_target;
      }
      assert(c.Step(mode, Local(3202000)).behavior == Behavior::TRACK);
      Near(c.Step(mode, Local(3203000, false)).pit_target, 0);
    }
  for (int i = 0; i < 3; i++)
  {
    auto p = AutoCalibration();
    if (i == 0) p.patrol_range = 0;
    if (i == 1) p.patrol_omega = 0;
    Controller c(p);
    StartAuto(c, false);
    for (int k = 1; k <= 251; k++)
    {
      auto s = Local(200000 + k * 1000, false);
      if (i == 2) s.pit_position = p.pit_min;
      Near(c.Step(mode, s).pit_target, 0);
    }
  }
  auto invalid = [](auto change)
  {
    auto p = AutoCalibration();
    change(p);
    assert(Controller(p).Step(Mode::FOLLOW, Ready()).fault == Fault::CONFIG);
  };
  invalid([](auto& p) { p.pid_big_hold.p = 0; });
  invalid([](auto& p) { p.auto_timeout_us = 0; });
  invalid([](auto& p) { p.patrol_omega = 15; });
  invalid([](auto& p) { p.patrol_yaw_rate = 2; });
  invalid([](auto& p) { p.j_yaw = NAN; });
  invalid([](auto& p) { p.j_pit = -1; });
  invalid([](auto& p) { p.patrol_range = 1; });
  std::puts("C04 C05 passed");
}

static void HoldSafety()
{
  const auto mode = Mode::AUTOPATROL;
  auto check = [&](auto change, Fault expected)
  {
    auto p = AutoCalibration();
    p.big_period = 10;
    Controller c(p);
    StartAuto(c);
    assert(c.Step(mode, Local(201000)).behavior == Behavior::TRACK);
    auto s = Local(207000);
    s.input.meta.rx_us = 201000;
    assert(c.Step(mode, s).big_hold);
    s = Local(208000);
    change(s);
    auto o = c.Step(mode, s);
    Off(o);
    assert(!o.chassis_allowed && o.fault == expected);
    assert(c.Step(mode, Local(209000)).fault == expected);
  };
  check([](auto& s) { s.manual_online = false; }, Fault::COMMAND);
  check([](auto& s) { s.big_euler_stamp = 0; }, Fault::IMU);
  check([](auto& s) { s.pit_ok = false; }, Fault::MOTOR);
  check([](auto& s) { s.big_temp = 91; }, Fault::TEMPERATURE);
  check([](auto& s) { s.small_position = 1; }, Fault::TRAVEL);
  check([](auto& s) { s.period = 0; }, Fault::TIMING);
  check([](auto& s) { s.big_stamp = 200000; }, Fault::DATUM_LOST);
  std::puts("C06 passed");
}

static void ControllerSelection()
{
  auto rejected = [](const AutoSynergeticControlParam& p)
  {
    for (bool local : {false, true})
    {
      Controller c(p);
      auto request = [&]()
      {
        return local ? c.Step(Mode::AUTOPATROL, Local(200000))
                     : c.Step(Mode::FOLLOW, Ready());
      };
      for (int retry = 0; retry < 2; ++retry)
      {
        auto o = request();
        Off(o);
        assert(o.state == State::FAULT && o.fault == Fault::CONFIG && !o.chassis_allowed);
        assert(c.Step(Mode::CONTINUOUS, Ready()).fault == Fault::CONFIG);
        assert(c.Step(Mode::RELAX, Ready()).fault == Fault::NONE);
      }
    }
  };

  for (unsigned mask = 0; mask < 8; ++mask)
  {
    auto p = Mixed(mask);
    const auto& m = p.mbc;
    if (m.enable_pit) p.pid_pit_angle = p.pid_pit_omega = {};
    if (m.enable_small_yaw) p.pid_yaw_angle = p.pid_yaw_omega = {};
    if (m.enable_big_yaw) p.pid_big_omega = {};
    Controller c(p);
    auto s = Ready();
    s.yaw_stick = s.pit_stick = 1;
    s.small_position = 0.12f;
    auto o = Activate(c, s);
    assert(o.mbc_mask == mask && o.pit_torque < 0 && o.yaw_torque > 0 &&
           o.big_torque > 0);
    assert((o.mbc_terms.fb_pit != 0) == m.enable_pit);
    assert((o.mbc_terms.fb_yaw != 0) == m.enable_small_yaw);
    assert((o.mbc_terms.fb_big != 0) == m.enable_big_yaw);
    Off(c.Step(Mode::RELAX, s));
    const auto resumed = Activate(c, Ready());
    Near(resumed.yaw_torque, 0);
    Near(resumed.pit_torque, 0);
    Near(resumed.big_torque, 0);
    auto invalid = p;
    invalid.pid_big_follow.k = 0;
    rejected(invalid);
    invalid = p;
    invalid.pid_big_hold.p = 0;
    rejected(invalid);
    if (mask)
    {
      invalid = p;
      invalid.mbc.fric_eps = 0;
      rejected(invalid);
      invalid = p;
      invalid.mbc.base_tau = NAN;
      rejected(invalid);
    }
    for (auto field : {&AutoSynergeticControlParam::big_max_torque,
                       &AutoSynergeticControlParam::pit_max_torque})
    {
      const float eps = LibXR::PID_SIGMA;
      for (float limit : {eps / 2, eps, std::nextafter(eps, 1.f)})
      {
        auto limited = p;
        limited.*field = limit;
        if (limit <= eps)
          rejected(limited);
        else
        {
          Controller test(limited);
          auto output = Activate(test, s);
          assert(std::abs(field == &AutoSynergeticControlParam::pit_max_torque
                              ? output.pit_torque
                              : output.big_torque) == limit);
        }
      }
    }
  }
  for (auto field :
       {&Mbc::Param::j_pit, &Mbc::Param::j_yaw0, &Mbc::Param::j_big, &Mbc::Param::pit_kd,
        &Mbc::Param::yaw_kd, &Mbc::Param::big_kd, &Mbc::Param::pit_torque_max,
        &Mbc::Param::yaw_torque_max, &Mbc::Param::big_torque_max, &Mbc::Param::pit_wmax,
        &Mbc::Param::yaw_wmax})
  {
    auto p = Mixed(7);
    p.mbc.*field = 0;
    rejected(p);
  }
  for (auto field : {&Mbc::Param::pit_wo, &Mbc::Param::yaw_wo, &Mbc::Param::big_wo})
    for (float bad : {-1.f, 120.f, NAN})
    {
      auto p = Mixed(7);
      p.mbc.*field = bad;
      rejected(p);
    }
  auto p = Mixed(1);
  p.mbc.j_yaw_c2 = p.mbc.j_yaw0;
  p.mbc.coupling = true;
  rejected(p);
  p.mbc.coupling = false;
  p.mbc.pit_yaw_acc = 0.5f;
  rejected(p);
  p.mbc.j_yaw_c2 = 0;
  p.mbc.yaw_b = NAN;
  rejected(p);
  p.mbc.j_yaw0 = 0;
  p.mbc.pit_yaw_acc = 0;
  Controller recovered(p);
  Activate(recovered, Ready());
  p = Mixed(2);
  p.mbc.yaw_torque_max = 2.224f;
  rejected(p);
  p = Mixed(2);
  p.mbc.yaw_wmax = 0.4f;
  rejected(p);
  p = Mixed(1);
  p.mbc.pit_wmax = 0.5f;
  rejected(p);
}

static void EulerAndFeedforward()
{
  const auto zero = ComputeEulerRates(0, 0, 2, 3);
  Near(zero.pitch, 2);
  Near(zero.yaw, 3);
  const float roll = 0.7f, pitch = 0.35f;
  const float gy = std::sin(roll) * std::cos(pitch);
  const float gz = std::cos(roll) * std::cos(pitch);
  const auto pure = ComputeEulerRates(roll, pitch, gy, gz);
  Near(pure.pitch, 0);
  Near(pure.yaw, 1);
  Near(ComputeEulerRates(0, 1.5707963f, 0, 1).yaw, 5);
  auto bad = Ready();
  bad.roll = NAN;
  ExpectFault(bad, Fault::IMU);
  for (auto field : {&Sample::small_omega, &Sample::pit_omega, &Sample::big_omega})
  {
    bad = Ready();
    bad.*field = NAN;
    ExpectFault(bad, Fault::MOTOR);
  }

  for (unsigned mask = 0; mask < 8; ++mask)
  {
    auto p = Mixed(mask);
    Controller rates(p);
    auto s = Ready();
    s.roll = roll;
    s.pitch = pitch;
    s.gyro_y = gy;
    s.gyro_z = gz;
    auto o = Activate(rates, s);
    Near(o.pit_rate, 0);
    Near(o.yaw_rate, 1);
    Near(o.pit_torque, 0);
    assert(o.yaw_torque < 0);

    for (float sign : {-1.f, 1.f})
    {
      p.pit_sign = sign;
      p.pit_lc = 0.2f;
      p.pit_theta = 0.5f;
      p.yaw_k = 0.025f;
      p.big_k = 0.02f;
      p.j_big = 0.001f;
      Controller c(p);
      StartAuto(c);
      s = Local(201000);
      s.small_omega = 2;
      s.big_omega = 4;
      s.input.target = {1, 0, 0, 4, 0, 0, 7, 0.3f, 0.5f};
      o = c.Step(Mode::AUTOPATROL, s);
      const float gravity = -0.2f * std::sin(0.5f);
      Near(o.pit_torque, sign * (gravity + 0.03f));
      Near(o.yaw_torque, mask & 2 ? 0.04f : 0.10f);
      Near(o.big_torque, mask & 4 ? 0.f : 0.02f);
      Near(o.mbc_terms.ff_pit + o.pit_torque_ff, gravity + 0.03f);
      Near(o.mbc_terms.ff_yaw + o.yaw_torque_ff, o.yaw_torque);
      auto& t = s.input.target;
      t.pit = sign * 0.7f;
      t.yaw = 0.8f;
      t.yaw_dot = t.yaw_ddot = 1;
      t.pit_dot = t.pit_ddot = sign;
      o = c.Step(Mode::AUTOPATROL, s);
      Near(o.pit_target, sign * p.pit_max);
      Near(o.yaw_target, p.small_max);
      Near(o.yaw_ff, 0);
      Near(o.pit_ff, 0);
      t.yaw_dot = t.yaw_ddot = -1;
      t.pit_dot = t.pit_ddot = -sign;
      o = c.Step(Mode::AUTOPATROL, s);
      Near(o.yaw_ff, -1);
      Near(o.pit_ff, -sign);
    }
  }
}

static void CouplingAndStops()
{
  for (unsigned mask : {1u, 3u})
  {
    auto p = Mixed(mask);
    p.mbc.pit_yaw_acc = 0.01f;
    p.mbc.coupling = true;
    p.mbc.j_yaw_s2 = 0.01f;
    Controller c(p);
    StartAuto(c);
    auto s = Local(201000);
    s.small_position = p.small_max;
    s.gyro_z = -1;
    auto o = c.Step(Mode::AUTOPATROL, s);
    // Outward small-yaw torque was blocked. Only -0.5*dJ*w^2 remains.
    Near(o.yaw_torque, 0);
    Near(o.mbc_terms.ff_pit, -0.01f);
    s.small_position = 0;
    o = c.Step(Mode::AUTOPATROL, s);
    Near(o.mbc_terms.ff_pit, -0.01f + 0.01f * o.yaw_torque / p.mbc.j_yaw0);
  }
  for (float sign : {-1.f, 1.f})
  {
    auto p = Mixed(4);
    Controller c(p);
    auto s = Ready();
    s.small_position = sign * 0.3f;
    s.big_position = sign * 3.76f;
    auto o = Activate(c, s);
    Near(o.big_rate_target, sign * 0.04f);
    s.big_position = sign * 3.84f;
    s.big_rate = -sign * 0.5f;
    o = c.Step(Mode::FOLLOW, s);
    Near(o.big_rate_target, 0);
    // Deceleration from the last target produces permissible inward torque.
    assert(o.big_torque * sign < 0);
    // Start at the stop with zero rate target. The feedback term tries to
    // brake outward, so the protected request must be zero for the ESO, too.
    Controller blocked(p);
    o = Activate(blocked, s);
    for (int i = 0; i < 5; ++i)
    {
      assert(o.mbc_terms.fb_big * sign > 0);
      Near(o.big_torque, 0);
      Near(o.mbc_terms.eso_big, 0);
      s.now += 1000;
      o = blocked.Step(Mode::FOLLOW, s);
    }
    s.small_position = -sign * 0.3f;
    s.big_rate = 0;
    o = blocked.Step(Mode::FOLLOW, s);
    assert(o.big_torque * sign < 0);
  }

  auto p = Mixed(7);
  p.mbc.big_b = p.mbc.yaw_b = p.mbc.pit_b = 0.1f;
  p.mbc.base_tau = 0.001f;
  p.mbc.big_wo = 119;
  Controller c(p);
  auto s = Ready();
  s.big_omega = 4;
  s.small_omega = 1;
  s.pit_omega = -1;
  auto o = Activate(c, s);
  Near(o.mbc_terms.ff_big, 0.05f);
  Near(o.mbc_terms.ff_yaw, 0.05f);
  Near(o.mbc_terms.ff_pit, 0.05f);
  s.period = 10000;
  s.big_rate = 50;
  o = c.Step(Mode::FOLLOW, s);
  assert(o.state == State::ACTIVE && std::abs(o.big_torque) <= 0.45f);
  assert(std::abs(o.mbc_terms.eso_big) <= 0.901f);
  p.mbc.big_kd = std::numeric_limits<float>::max();
  Controller overflow(p);
  Pending(overflow.Step(Mode::FOLLOW, Ready(s.now - 1000)));
  s.big_rate = 3;
  assert(overflow.Step(Mode::FOLLOW, s).fault == Fault::OUTPUT);
}

static void LinkBoundaries()
{
  for (unsigned mask = 0; mask < 8; ++mask)
    for (bool target : {false, true})
      for (auto mode : {Mode::FOLLOW, Mode::AUTOPATROL})
      {
        auto p = Mixed(mask);
        Controller c(p);
        StartAuto(c, target, mode);
        auto s = Local(201000, target);
        s.input.left = mode == Mode::FOLLOW ? 3 : 2;
        assert(c.Step(mode, s).automatic);
        for (uint64_t age : {4999, 5000, 5001})
        {
          s = Local(201000 + age, target);
          s.input.left = mode == Mode::FOLLOW ? 3 : 2;
          s.input.meta.rx_us = 201000;
          auto o = c.Step(mode, s);
          assert(o.auto_fresh == (age <= 5000));
          assert(o.big_hold == (age > 5000));
          if (o.big_hold) assert(!o.hold_stable && !o.chassis_allowed);
        }
        assert(c.Step(mode, Local(207000, target)).big_hold);
        Controller manual(p);
        StartAuto(manual, target, mode);
        s = Local(201000, target);
        s.input.right = 1;
        assert(!manual.Step(mode, s).automatic);
        s.input.meta.rx_us = 190000;
        assert(manual.Step(mode, s).behavior == Behavior::MANUAL);

        Controller enabling(p);
        StartAuto(enabling, target, mode);
        auto stopped = enabling.Step(mode, s);
        assert(stopped.state == State::RELAX && stopped.waiting_center);
      }
}

int main()
{
  ControllerSelection();
  EulerAndFeedforward();
  CouplingAndStops();
  LinkBoundaries();
  std::puts(
      "Eight controller masks, validation, ZYX, coupling, stops and link boundaries "
      "passed");
  AutomaticTargets();
  Patrol();
  HoldSafety();
  Safety();
  TimingBoundaries();
  ClockWrap();
  FeedbackGap();
  DerivedOverflow();
  HalfTurnDirection();
  Arming();
  Rearming();
  Tracking();
  WrapBoundaries();
  AbsoluteStops();
  OppositePitchFeedback();
  PlatformSoftStops();
  Limits(0);
  Limits(15);
  InertialHold();
  std::puts(
      "AutoSynergeticGimbal: safety, timing, arming, tracking, wrap, limits and hold "
      "passed");
}
