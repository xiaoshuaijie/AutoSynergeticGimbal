// SPDX-License-Identifier: Apache-2.0
// Adapted from FHU-RoboMaster/SynergeticGimbal. Changes described in NOTICE.
#include <array>
#include <bit>
#include <cassert>
#include <cstdio>
#include <cstdlib>

#include "thread.hpp"

// 手动推进控制周期，使用真实的 LibXR Topic、Event 和 CMD。
// Drive the control thread one tick at a time with real Topics, events and CMD.
class AutoSynergeticGimbal;
template <>
void LibXR::Thread::Create<AutoSynergeticGimbal*>(AutoSynergeticGimbal*,
                                                  void (*)(AutoSynergeticGimbal*),
                                                  const char*, size_t, Priority)
{
}

#include <string>

#include "EventBinder.hpp"
#include "fixture.hpp"

using namespace AutoSynergetic;
using Signal = AutoSynergeticGimbal::Signal;
static uint64_t now_us = 200000;

uint32_t LibXR::Thread::GetTime() { return now_us / 1000; }
void LibXR::Thread::Sleep(uint32_t) { std::abort(); }
void LibXR::Thread::SleepUntil(MillisecondTimestamp&, uint32_t) { std::abort(); }
LibXR::MicrosecondTimestamp LibXR::Timebase::GetMicroseconds() { return now_us; }
LibXR::MillisecondTimestamp LibXR::Timebase::GetMilliseconds()
{
  return static_cast<uint32_t>(now_us / 1000);
}
extern "C" void libxr_fatal_error(const char*, uint32_t, bool) { std::abort(); }

// 模拟电机调用期间的异步事件。 / Inject an event during a motor command.
struct TestMotor : Motor
{
  Feedback feedback{};
  LibXR::Event* stop = nullptr;
  int commands = 0;
  int enables = 0;
  bool relaxed = true;

  void Interrupt()
  {
    if (stop)
    {
      stop->Active(static_cast<uint32_t>(Mode::RELAX));
      stop = nullptr;
    }
  }

  void Enable() override
  {
    ++enables;
    relaxed = false;
    Interrupt();
  }
  void Disable() override { Relax(); }
  void Relax() override { relaxed = true; }
  LibXR::ErrorCode Update() override { return LibXR::ErrorCode::OK; }
  const Feedback& GetFeedback() override { return feedback; }
  void Control(const MotorCmd& cmd) override
  {
    if (cmd.torque != 0) ++commands;
    relaxed = false;
    Interrupt();
  }
  void ClearError() override {}
  void SaveZeroPoint() override {}
};

static void InputBoundaries()
{
  struct TestClock : LibXR::Timebase
  {
    using Timebase::ConfigureWrapRange;
    using Timebase::GetConfiguredWrapRangeUs;
  };
  const auto original = TestClock::GetConfiguredWrapRangeUs();
  constexpr uint64_t wrap = (uint64_t{1} << 32) * 1000;
  TestClock::ConfigureWrapRange(wrap - 1, UINT32_MAX);
  // Callback storage must outlive the registered Topic.
  static Inbox inbox(5000);
  inbox.Subscribe("boundary_target");
  const auto saved_time = now_us;
  auto receive = [&](const RxMeta& meta, uint64_t now)
  {
    now_us = now;
    return inbox.Submit({}, meta);
  };
  Sample sample{};
  RxMeta f{wrap - 3000, 3, UINT32_MAX, true, false};
  receive(f, f.rx_us);
  f.seq = 0;
  f.rx_us = wrap - 2000;
  receive(f, f.rx_us);
  assert(inbox.Take(false, sample).meta.seq == 0);
  f.source_epoch = 4;
  receive(f, wrap - 1000);
  assert(inbox.Take(false, sample).rejected == Reason::EPOCH);
  Controller controller(AutoCalibration());
  auto tick = [&](uint64_t t, bool start = false)
  {
    sample = Ready(t);
    sample.input = inbox.Take(false, sample);
    sample.input.left_edge = start;
    sample.input.rc_stamp = t;
    sample.input.rc_seq = 1;
    sample.input.left = 2;
    sample.input.right = 3;
    sample.input.neutral = true;
    sample.input.admission = Reason::NONE;
    return controller.Step(Mode::AUTOPATROL, sample);
  };
  assert(tick(wrap - 1000, true).state == State::ENABLING);
  assert(tick(2999).behavior == Behavior::PATROL);
  assert(tick(3000).auto_fresh);
  assert(tick(3001).big_hold);
  inbox.ResetSession(4);
  f.rx_us = 3100;
  receive(f, 3100);
  assert(tick(3200).big_hold);
  f.source_epoch = 3;
  f.seq = 1;
  receive(f, 3201);
  assert(inbox.Take(false, sample).meta.source_epoch == 4);
  TestClock::ConfigureWrapRange(original, UINT32_MAX);
  now_us = saved_time;

  DR16::Data raw{};
  raw.sw_l = raw.sw_r = 1;
  raw.ch_l_x = raw.ch_l_y = raw.ch_r_x = raw.ch_r_y = 1024;
  raw.ch_l_y = 1034;
  assert(Inbox::Neutral(raw));
  raw.ch_l_y = 1035;
  assert(!Inbox::Neutral(raw));
  raw.ch_l_y = 1024;
  raw.x = 1;
  assert(!Inbox::Neutral(raw));
  raw.x = 0;
  raw.ch_r_x = 1684;
  raw.ch_r_y = 364;
  inbox.Remote(raw, 1000, 1001);
  auto in = inbox.Take(false, sample);
  assert(in.rc_stamp == 1000 && in.rc_seq == 1 && !in.neutral);
  assert(std::abs(sample.yaw_stick + 1) < 1e-6f &&
         std::abs(sample.pit_stick - 1) < 1e-6f);
  raw.sw_l = 3;
  inbox.Remote(raw, 1000, 1002);
  inbox.Remote(raw, 999, 1002);
  in = inbox.Take(false, sample);
  assert(!in.new_rc && in.left == 1 && in.rc_seq == 1);
  inbox.Remote(raw, 101001, 101002);
  assert(inbox.Take(false, sample).stop);
}

static void TargetEulerLayout()
{
  static Inbox input(5000);
  input.Subscribe("layout_test");
  const std::array<float, 9> host{1, 2, 3, 4, 5, 6, 7, 8, 9};
  auto payload = std::bit_cast<TargetEuler>(host);
  Sample sample{};
  auto topic = LibXR::Topic::CreateTopic<TargetEuler>("layout_test");
  topic.Publish(payload, now_us);
  assert(!input.Take(false, sample).meta.valid);
  RxMeta meta{now_us, 5, 1, true, true};
  assert(input.Submit(payload, meta));
  auto got = input.Take(false, sample);
  const auto& t = got.target;
  assert(t.rol == 1 && t.rol_dot == 4 && t.rol_ddot == 7);
  assert(t.pit == 2 && t.pit_dot == 5 && t.pit_ddot == 8);
  assert(t.yaw == 3 && t.yaw_dot == 6 && t.yaw_ddot == 9);
  assert(!input.Submit(payload, meta));
  ++meta.seq;
  meta.has_target = false;
  assert(input.Submit(payload, meta));  // Different samples in the same microsecond.
  got = input.Take(false, sample);
  assert(!got.meta.has_target && got.meta.seq == 2);
  assert(got.target.yaw == 0 && got.target.pit == 0 && got.target.pit_dot == 0 &&
         got.target.yaw_ddot == 0);
  meta.valid = false;
  ++meta.seq;
  assert(!input.Submit(payload, meta));
  topic.Publish(payload, now_us);
  assert(input.Take(false, sample).meta.seq == 2);
  meta.valid = meta.has_target = true;
  ++now_us;
  input.Edge(false, 3, now_us);
  assert(input.Submit({}, meta));  // First receipt was earlier, completeness was late.
  assert(input.pending_ ==
         Reason::NONE);  // prior valid no-target sample authorized the edge
  assert(input.pending_version_ == 2 && input.version_ == 3);
  input.ResetSession(6);
  input.Edge(false, 3, now_us);
  meta.source_epoch = 6;
  assert(input.Submit({}, meta));
  assert(input.pending_ == Reason::NO_FRAME);
  input.Edge(false, 3, now_us);
  assert(input.pending_ == Reason::ORDER);
  ++now_us;
  input.Edge(false, 3, now_us);
  assert(input.pending_ == Reason::NONE);
  const auto snapshot = input.Take(false, sample);
  assert(snapshot.gap && snapshot.meta.has_target && snapshot.target.yaw == 0);
  assert(snapshot.received_us > snapshot.meta.rx_us);
  input.ResetSession(6);
  assert(!input.Submit({}, meta));
  meta.source_epoch = 5;
  assert(!input.Submit({}, meta));
  assert(input.Take(false, sample).rejected == Reason::EPOCH);

  // A subscriber that resets the session in the same dispatch must invalidate
  // both any pending pair and any already-copied sample, in either callback order.
  auto reset_on_receive = LibXR::Topic::Callback::Create(
      [](bool, Inbox* box, const TargetEuler&)
      {
        assert(!box->Submit({}, {now_us, 7, 1, true, true}));
        box->ResetSession(7);
      },
      &input);
  topic.RegisterCallback(reset_on_receive);
  input.Submit({}, {now_us, 6, 10, true, true});
  assert(!input.Take(false, sample).meta.valid);
  assert(input.Submit(payload, {now_us, 7, 1, true, true}));
  assert(input.Take(false, sample).target.yaw == 3);
}

int main(int argc, char** argv)
{
  assert(argc == 3);
  const unsigned mask = std::strtoul(argv[1], nullptr, 10);
  assert(mask <= 7);
  TargetEulerLayout();
  InputBoundaries();
  CMD cmd;
  CMD::Data rc{};
  rc.chassis_online = rc.gimbal_online = true;
  rc.gimbal.yaw = rc.gimbal.pit = 1;
  using Euler = LibXR::EulerAngle<float>;
  using Gyro = Eigen::Matrix<float, 3, 1>;
  auto head = LibXR::Topic::CreateTopic<Euler>("dmimu_euler");
  auto gyro = LibXR::Topic::CreateTopic<Gyro>("dmimu_gyro");
  auto base = LibXR::Topic::CreateTopic<Euler>("dmimu2_euler");
  auto rate = LibXR::Topic::CreateTopic<Gyro>("dmimu2_gyro");
  TestMotor pit, small, big;
  pit.feedback.state = small.feedback.state = big.feedback.state = 1;
  small.feedback.abs_angle = 0.1f;
  AutoSynergeticGimbal gimbal(cmd, pit, small, big, {.control = Mixed(mask, false)});
  assert(!gimbal.SubmitAuto({}, {now_us, 1, 1, true, true}));
  auto& events = gimbal.GetEvent();
  int ready_count = 0;
  auto on_ready = LibXR::Callback<uint32_t>::Create(
      [](bool, int* count, uint32_t) { ++*count; }, &ready_count);
  events.Register(static_cast<uint32_t>(Signal::FOLLOW_READY), on_ready);
  LibXR::Topic::ASyncSubscriber<Output> status("synergetic_status");
  LibXR::Topic::ASyncSubscriber<float> yaw("yawmotor_angle");
  yaw.StartWaiting();
  auto request = [&](Mode mode) { events.Active(static_cast<uint32_t>(mode)); };
  auto feed = [&]() { cmd.FeedRC(CMD::RCInputSource::RC_INPUT_DR16, rc); };
  // 每路保留最后一次发布的完整帧。空轮询不能延长时间戳。
  // Each input keeps the last complete publish, including its original timestamp.
  {
    const auto empty = gimbal.Update();
    assert(!empty.command_stamp && !empty.head_euler_stamp && !empty.head_gyro_stamp &&
           !empty.big_euler_stamp && !empty.big_gyro_stamp);
    Euler attitude{};
    Gyro omega = Gyro::Zero();
    feed();
    head.Publish(attitude);
    gyro.Publish(omega);
    base.Publish(attitude);
    rate.Publish(omega);
    now_us += 100;
    rc.gimbal.yaw = -0.5f;
    feed();
    attitude.Roll() = 0.35f;
    attitude.Pitch() = 0.1f;
    small.feedback.omega = 3;
    big.feedback.omega = 4;
    pit.feedback.omega = -5;
    attitude.Yaw() = 0.2f;
    omega = Gyro(0, 2, 3);
    head.Publish(attitude, now_us - 4);
    gyro.PublishFromCallback(omega, now_us - 3, true);
    attitude.Yaw() = -0.3f;
    omega.z() = -4;
    base.Publish(attitude, now_us - 2);
    rate.Publish(omega, now_us - 1);
    const auto stamp = now_us;
    for (int i = 0; i < 2; ++i)
    {
      now_us += 100;
      const auto s = gimbal.Update();
      assert(s.command_stamp == stamp && s.yaw_stick == -0.5f);
      assert(s.roll == 0.35f && s.small_omega == 3 && s.big_omega == 4 &&
             s.pit_omega == -5);
      assert(s.head_euler_stamp == stamp - 4 && s.yaw == 0.2f && s.pitch == 0.1f);
      assert(s.head_gyro_stamp == stamp - 3 && s.gyro_z == 3 && s.gyro_y == 2);
      assert(s.big_euler_stamp == stamp - 2 && s.big_yaw == -0.3f);
      assert(s.big_gyro_stamp == stamp - 1 && s.big_rate == -4);
    }
    small.feedback.omega = big.feedback.omega = pit.feedback.omega = 0;
    rc.gimbal.yaw = 1;
  }
  auto cycle = [&]()
  {
    Euler attitude{};
    Gyro omega = Gyro::Zero();
    head.Publish(attitude);
    base.Publish(attitude);
    gyro.Publish(omega);
    rate.Publish(omega);
    pit.feedback.rx_us = small.feedback.rx_us = big.feedback.rx_us = now_us;
    status.StartWaiting();
    gimbal.Control(gimbal.Update());
    assert(status.Available() && status.GetTimestamp() == now_us);
    return status.GetData();
  };
  auto tick = [&]()
  {
    now_us += 1000;
    feed();
    return cycle();
  };
  auto stopped = [&](const Output& out)
  {
    assert(out.state == State::RELAX && out.fault == Fault::NONE);
    assert(out.yaw_torque == 0 && out.pit_torque == 0 && out.big_torque == 0);
    assert(pit.relaxed && small.relaxed && big.relaxed);
  };

  stopped(tick());
  for (TestMotor* axis : {&pit, &small, &big})
  {
    request(Mode::FOLLOW);
    assert(tick().state == State::ENABLING);
    pit.commands = small.commands = big.commands = 0;
    axis->stop = &events;
    stopped(tick());
    assert(pit.commands == 1 && small.commands == (axis != &pit) &&
           big.commands == (axis == &big));
    assert(ready_count == 0 && !yaw.Available());
    stopped(tick());
  }

  // 发布角度时触发放松，不得再发出就绪信号。
  // A stop from an angle subscriber must suppress the subsequent ready event.
  LibXR::Event* angle_trigger = &events;
  auto on_angle = LibXR::Topic::Callback::Create(
      [](bool, LibXR::Event** trigger, const float&)
      {
        if (*trigger) (*trigger)->Active(static_cast<uint32_t>(Mode::RELAX));
      },
      &angle_trigger);
  LibXR::Topic::CreateTopic<float>("pitchmotor_angle").RegisterCallback(on_angle);
  request(Mode::FOLLOW);
  assert(tick().state == State::ENABLING);
  stopped(tick());
  angle_trigger = nullptr;
  assert(ready_count == 0 && yaw.Available());
  yaw.GetData();
  yaw.StartWaiting();
  stopped(tick());

  // 使能期间停机，后一台电机不能再收到使能请求。
  // A stop during arming must block the remaining enable request.
  pit.feedback.state = big.feedback.state = 0;
  pit.stop = &events;
  request(Mode::FOLLOW);
  stopped(tick());
  assert(pit.enables == 1 && big.enables == 0);
  pit.feedback.state = big.feedback.state = 1;

  // 同一拍内的后续模式不能覆盖放松请求。
  // A later mode request must not consume a pending stop.
  request(Mode::RELAX);
  request(Mode::FOLLOW);
  stopped(tick());
  assert(tick().state == State::ENABLING);
  assert(tick().state == State::ACTIVE);
  assert(yaw.Available() && ready_count == 1);
  assert(tick().state == State::ACTIVE && ready_count == 1);
  rc.chassis_online = rc.gimbal_online = false;
  stopped(tick());
  rc.chassis_online = rc.gimbal_online = true;
  stopped(tick());
  stopped(tick());
  std::puts(
      "AutoSynergeticGimbal: motor interleaving, arming, events and link loss passed");

  // Demonstrate the old mismatch without using this topic for automatic targets.
  LibXR::Topic::ASyncSubscriber<CMD::GimbalCMD> cached("gimbal_cmd");
  cached.StartWaiting();
  rc.gimbal.yaw = 0.7f;
  feed();
  CMD::Data ai = rc;
  ai.gimbal.yaw = 2.3f;
  ai.chassis.x = 0.9f;
  ai.launcher.isfire = true;
  cmd.SetCtrlMode(CMD::Mode::CMD_AUTO_CTRL);
  now_us += 9;
  cmd.FeedAI(ai);
  assert(cmd.GetAIGimbalStatus() && cached.Available() && cached.GetData().yaw == 0.7f);
  cmd.SetCtrlMode(CMD::Mode::CMD_OP_CTRL);

  using Source = AutoSynergeticGimbal::Source;
  using Sw = DR16::SwitchPos;
  enum Wheel
  {
    RELAX = 0,
    ROTOR = 2,
    FOLLOW = 3
  };
  LibXR::Event remote, wheels;
  auto remote_data = LibXR::Topic::CreateTopic<DR16::Data>("dr16_data");
  AutoSynergeticGimbal local(cmd, pit, small, big,
                             {.control = Mixed(mask), .dr16_topic = "dr16_data"});
  EventBinder bindings({{"dr16", &remote}, {"gimbal", local}, {"chassis", &wheels}},
                       {{{{"dr16", Sw::DR16_SW_L_POS_TOP, "chassis", RELAX},
                          {"dr16", Sw::DR16_SW_L_POS_TOP, "gimbal", Mode::RELAX},
                          {"dr16", Sw::DR16_SW_L_POS_MID, "gimbal", Mode::FOLLOW},
                          {"dr16", Sw::DR16_SW_L_POS_BOT, "gimbal", Mode::AUTOPATROL},
                          {"dr16", Sw::DR16_SW_R_POS_TOP, "gimbal", Source::MANUAL},
                          {"dr16", Sw::DR16_SW_R_POS_MID, "gimbal", Source::AUTO_MID},
                          {"dr16", Sw::DR16_SW_R_POS_BOT, "gimbal", Source::AUTO_BOT},
                          {"gimbal", Signal::CHASSIS_RELAX, "chassis", RELAX},
                          {"gimbal", Signal::CHASSIS_FOLLOW, "chassis", FOLLOW}}}});
  struct Recorder
  {
    std::string events;
    bool follow = false;
    LibXR::Event* interrupt_follow = nullptr;
  } recorder;
  auto record = LibXR::Callback<uint32_t>::Create(
      [](bool, Recorder* log, uint32_t id)
      {
        assert(id != ROTOR);
        log->follow = id == FOLLOW;
        log->events += log->follow ? 'F' : 'R';
        if (log->follow && log->interrupt_follow)
          log->interrupt_follow->Active(static_cast<uint32_t>(Mode::RELAX));
      },
      &recorder);
  for (auto id : {RELAX, FOLLOW, ROTOR}) wheels.Register(id, record);
  auto csv = std::fopen(argv[2], "w");
  assert(csv);
  std::fprintf(csv,
               "case,us,rc,left,right,seq,age,state,fault,behavior,reason,yaw,pit,big,wy,"
               "wp,wb,iy,ip,ib,ty,tp,tb,permit,events,epoch,rx_us,received_us,target,"
               "request,automatic,rejected,waiting_center\n");
  const char* scenario = "A06";
  uint32_t seq = 0;
  uint8_t left = 0, right = 0;
  constexpr uint8_t TOP = 1, BOT = 2, MID = 3;
  rc.gimbal = {};
  auto sticks = [&](uint8_t l, uint8_t r, int offset = 0, int key = 0)
  {
    now_us += 100;
    if (l != left) remote.Active(l - 1);
    if (r != right) remote.Active(3 + r - 1);
    left = l;
    right = r;
    DR16::Data raw{};
    raw.sw_l = l;
    raw.sw_r = r;
    raw.ch_l_y = raw.ch_l_x = raw.ch_r_y = 1024;
    raw.ch_r_x = 1024 + offset;
    raw.key = key;
    rc.gimbal = DR16::GimbalCommand(raw);
    feed();
    remote_data.Publish(raw, now_us);
  };
  Euler platform{};
  auto step = [&](int dt = 900)
  {
    now_us += dt;
    Euler attitude{};
    Gyro omega = Gyro::Zero();
    head.Publish(attitude);
    base.Publish(platform);
    gyro.Publish(omega);
    rate.Publish(omega);
    pit.feedback.rx_us = small.feedback.rx_us = big.feedback.rx_us = now_us;
    status.StartWaiting();
    local.Control(local.Update());
    assert(status.Available());
    auto o = status.GetData();
    std::fprintf(
        csv,
        "%s,%llu,%u,%u,%u,%u,%llu,%d,%d,%d,%d,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%"
        "g,%d,%s,%u,%llu,%llu,%d,%u,%d,%d,%d\n",
        scenario, (unsigned long long)now_us, o.rc_seq, left, right, o.auto_seq,
        (unsigned long long)o.auto_age_us, int(o.state), int(o.fault), int(o.behavior),
        int(o.reason), o.yaw_target, o.pit_target, o.big_target, o.yaw_rate_target,
        o.pit_rate_target, o.big_rate_target, o.yaw_i, o.pit_i, o.big_i, o.yaw_torque,
        o.pit_torque, o.big_torque, o.chassis_allowed, recorder.events.c_str(), o.epoch,
        (unsigned long long)o.rx_us, (unsigned long long)o.received_us, o.has_target,
        o.request_version, o.automatic, int(o.rejected), o.waiting_center);
    assert(o.mbc_mask == mask);
    std::fflush(csv);
    assert(o.chassis_allowed == recorder.follow && o.chassis_follow == recorder.follow);
    if (left != MID || o.state != State::ACTIVE || o.big_hold)
    {
      assert(!recorder.follow);
      if (recorder.interrupt_follow)
        assert(recorder.events == "FR" && !o.chassis_follow);
      else
        assert(recorder.events.find('F') == std::string::npos);
    }
    if (o.state != State::ACTIVE) assert(!o.yaw_torque && !o.pit_torque && !o.big_torque);
    recorder.events.clear();
    return o;
  };
  auto move = [&](uint8_t l, uint8_t r, int offset = 0, int key = 0)
  {
    sticks(l, r, offset, key);
    return step();
  };
  stopped(move(MID, MID));
  stopped(move(MID, MID));
  stopped(move(TOP, TOP));
  stopped(move(TOP, MID));
  stopped(move(TOP, TOP));
  scenario = "A01";
  auto o = move(BOT, MID);
  stopped(o);
  assert(o.reason == Reason::NO_FRAME);
  stopped(move(TOP, TOP));
  assert(move(MID, TOP).state == State::ENABLING);
  assert(step().chassis_follow);
  o = move(MID, MID);
  assert(o.reason == Reason::NO_FRAME && o.behavior == Behavior::MANUAL &&
         o.chassis_follow);
  scenario = "A02";
  auto auto_topic = LibXR::Topic::CreateTopic<TargetEuler>("synergetic_auto_cmd");
  auto send = [&](bool target)
  {
    RxMeta f{now_us, 1, ++seq, true, target};
    assert(local.SubmitAuto({}, f));
    return f;
  };
  send(true);
  assert(!step().automatic);
  move(MID, TOP);
  local.ResetAutoSession(2);
  sticks(MID, MID);
  RxMeta late{++now_us, 2, 1, true, true};
  assert(local.SubmitAuto({}, late));
  o = step();
  assert(!o.automatic && o.reason == Reason::NO_FRAME);
  local.ResetAutoSession(1);
  move(MID, TOP);
  now_us += 100;
  send(true);
  now_us -= 100;
  o = move(MID, MID);
  assert(o.reason == Reason::ORDER && !o.automatic);
  assert(!move(MID, BOT).automatic);
  move(MID, TOP);
  scenario = "A03";
  LibXR::Topic::ASyncSubscriber<CMD::ChassisCMD> ch("chassis_cmd");
  LibXR::Topic::ASyncSubscriber<CMD::LauncherCMD> fire("launcher_cmd");
  ch.StartWaiting();
  fire.StartWaiting();
  sticks(MID, TOP, 330);
  send(true);
  cmd.FeedAI(ai);
  assert(step().yaw_target < 0 && ch.Available() && ch.GetData().x == 0 &&
         fire.Available() && !fire.GetData().isfire);
  send(true);
  sticks(MID, MID, 330);
  cmd.FeedAI(ai);
  o = step();
  assert(o.automatic && o.yaw_target == 0 && o.chassis_follow &&
         cmd.GetCtrlMode() == CMD::Mode::CMD_OP_CTRL);
  scenario = "trajectory";
  TargetEuler trajectory{.rol = 1,
                         .pit = -0.04f,
                         .yaw = 0.12f,
                         .rol_dot = 4,
                         .pit_dot = -0.3f,
                         .yaw_dot = 0.4f,
                         .rol_ddot = 7,
                         .pit_ddot = -0.2f,
                         .yaw_ddot = 0.3f};
  assert(local.SubmitAuto(trajectory, {now_us, 1, ++seq, true, true}));
  o = step();
  assert(o.behavior == Behavior::TRACK && std::abs(o.yaw_target - 0.12f) < 1e-5f &&
         std::abs(o.pit_target + 0.04f) < 1e-5f && o.yaw_ff == 0.4f && o.pit_ff == -0.3f);
  assert(o.has_target && o.received_us == o.rx_us);
  send(false);
  o = step();
  assert(!o.has_target && o.automatic && o.behavior == Behavior::MANUAL &&
         o.yaw_ff == 0 && o.pit_ff == 0 && o.yaw_torque_ff == 0 && o.pit_torque_ff == 0);
  send(true);
  scenario = "B01";
  assert(move(BOT, MID).behavior == Behavior::TRACK);
  for (bool target : {false, true, false, true})
  {
    send(target);
    o = step();
    assert(o.behavior == (target ? Behavior::TRACK : Behavior::PATROL));
  }
  scenario = "A04-A05";
  auto f = send(false);
  const auto stamp = now_us;
  assert(step().behavior == Behavior::PATROL);
  TargetEuler unpaired{.yaw = 1};
  auto_topic.Publish(unpaired, now_us);
  f.rx_us = now_us;
  assert(!local.SubmitAuto({}, f));
  --f.seq;
  assert(!local.SubmitAuto({}, f));
  o = step();
  assert(o.auto_age_us == now_us - stamp && o.rejected == Reason::SEQUENCE);
  f.seq = seq + 1;
  f.rx_us = 0;
  assert(!local.SubmitAuto({}, f));
  f.rx_us = now_us + 1;
  assert(!local.SubmitAuto({}, f));
  f.rx_us = now_us;
  f.valid = false;
  assert(!local.SubmitAuto({}, f));
  sticks(BOT, MID);
  cmd.FeedAI(ai);
  o = step(4999 - (now_us - stamp));
  assert(o.auto_age_us == 4999 && o.auto_fresh && o.rejected == Reason::INVALID);
  assert(step(1).auto_fresh);
  scenario = "B02-B03";
  o = step(1);
  assert(o.big_hold && !o.hold_stable && !o.yaw_ff && !o.pit_torque_ff &&
         o.big_rate_target == 0);
  platform = Euler(0, 0, 0.1f);
  send(true);
  o = step();
  assert(o.big_target == 0 && o.big_torque < 0 && !o.hold_stable);
  platform = Euler();
  assert(step().hold_stable);
  scenario = "B04";
  assert(move(BOT, TOP, 120).waiting_center);
  assert(move(BOT, MID).waiting_center);
  assert(move(BOT, TOP, 0, 1).waiting_center);
  o = move(BOT, TOP, 5);
  assert(o.behavior == Behavior::MANUAL && o.yaw_target == 0);
  for (bool target : {true, false})
  {
    scenario = "B05";
    send(target);
    o = move(BOT, MID);
    assert(o.behavior == (target ? Behavior::TRACK : Behavior::PATROL));
    scenario = "B02";
    now_us += 4100;
    send(!target);
    o = step(100);
    assert(o.big_hold && !o.yaw_ff && !o.pit_ff && !o.yaw_torque_ff && !o.pit_torque_ff &&
           o.yaw_target == 0);
    assert(move(BOT, TOP).behavior == Behavior::MANUAL);
  }
  scenario = "B06";
  step(5000);
  assert(move(BOT, MID).reason == Reason::STALE);
  send(false);
  assert(!step().automatic);
  move(BOT, TOP);
  assert(move(BOT, MID).behavior == Behavior::PATROL);
  assert(step(5001).big_hold);
  scenario = "B07";
  assert(move(MID, TOP).behavior == Behavior::MANUAL && !recorder.follow);
  move(BOT, TOP);
  assert(!move(MID, TOP).chassis_allowed);
  sticks(TOP, TOP);
  sticks(MID, TOP);
  stopped(step());
  assert(step().state == State::ENABLING);
  assert(step().chassis_follow);
  scenario = "B01";
  send(false);
  assert(move(BOT, MID).behavior == Behavior::PATROL);
  scenario = "B07";
  assert(step(5001).big_hold);
  sticks(TOP, TOP);
  sticks(MID, TOP);
  stopped(step());
  stopped(step());
  rc.chassis_online = rc.gimbal_online = false;
  feed();
  stopped(step());
  rc.chassis_online = rc.gimbal_online = true;
  stopped(move(MID, TOP));
  stopped(move(MID, TOP));
  stopped(move(TOP, TOP));
  stopped(move(TOP, TOP));
  assert(move(MID, TOP).state == State::ENABLING);
  assert(step().chassis_follow);
  cmd.SetCtrlMode(CMD::Mode::CMD_AUTO_CTRL);
  cmd.FeedAI(ai);
  o = step();
  assert(o.fault == Fault::COMMAND && o.reason == Reason::CONFLICT);
  cmd.SetCtrlMode(CMD::Mode::CMD_OP_CTRL);
  stopped(move(TOP, TOP));
  scenario = "stop_in_follow";
  assert(move(MID, TOP).state == State::ENABLING);
  recorder.interrupt_follow = &local.GetEvent();
  stopped(step());
  recorder.interrupt_follow = nullptr;
  stopped(move(TOP, TOP));
  scenario = "stop_in_ready";
  LibXR::Event* ready_trigger = &local.GetEvent();
  local.GetEvent().Register(
      static_cast<uint32_t>(Signal::LOCAL_ACTIVE),
      LibXR::Callback<uint32_t>::Create(
          [](bool, LibXR::Event** trigger, uint32_t)
          {
            if (*trigger) (*trigger)->Active(static_cast<uint32_t>(Mode::RELAX));
          },
          &ready_trigger));
  assert(move(MID, TOP).state == State::ENABLING);
  stopped(step());
  ready_trigger = nullptr;
  stopped(move(TOP, TOP));
  scenario = "B08";
  for (TestMotor* axis : {&pit, &small, &big})
  {
    assert(move(MID, TOP).state == State::ENABLING);
    axis->stop = &local.GetEvent();
    stopped(step());
    stopped(move(TOP, TOP));
  }
  pit.feedback.state = 0;
  assert(move(MID, TOP).state == State::ENABLING);
  for (int i = 0; i < 9; i++) assert(step(10000).state == State::ENABLING);
  assert(step(10000).fault == Fault::ENABLE_TIMEOUT);
  stopped(move(TOP, TOP));
  pit.feedback.state = 1;
  assert(move(MID, TOP).state == State::ENABLING);
  assert(step().chassis_allowed);
  scenario = "C02";
  auto bad = send(true);
  bad.seq = ++seq;
  TargetEuler malformed{};
  malformed.yaw = NAN;
  assert(!local.SubmitAuto(malformed, bad));
  assert(step().behavior == Behavior::MANUAL);
  send(true);
  assert(move(MID, MID).automatic);
  bad.rx_us = now_us;
  bad.seq = ++seq;
  assert(!local.SubmitAuto(malformed, bad));
  send(true);  // A later good sample must not erase a malformed authorized one.
  assert(step().fault == Fault::COMMAND);
  stopped(move(TOP, TOP));
  scenario = "B02";
  assert(move(MID, TOP).state == State::ENABLING);
  assert(step().chassis_follow);
  send(false);
  o = move(MID, MID);
  assert(o.automatic && o.chassis_follow);
  assert(step(5001).big_hold);
  rc.chassis_online = rc.gimbal_online = false;
  feed();
  stopped(step());
  std::fclose(csv);
  // Invalid calibration never attempts a DM enable, even with valid backup PIDs.
  rc.chassis_online = rc.gimbal_online = true;
  feed();
  auto broken = Mixed(7);
  broken.mbc.j_big = 0;
  TestMotor disabled_pit, disabled_small, disabled_big;
  AutoSynergeticGimbal locked(
      cmd, disabled_pit, disabled_small, disabled_big,
      {.control = broken, .status_topic = "invalid_config_status"});
  LibXR::Topic::ASyncSubscriber<Output> failures("invalid_config_status");
  for (int trial = 0; trial < 2; ++trial)
  {
    locked.GetEvent().Active(static_cast<uint32_t>(Mode::FOLLOW));
    failures.StartWaiting();
    locked.Control(Ready());
    auto failed = failures.GetData();
    assert(failed.state == State::FAULT && failed.fault == Fault::CONFIG &&
           !failed.chassis_allowed);
    assert(!disabled_big.enables && !disabled_pit.enables && disabled_small.relaxed &&
           disabled_big.relaxed && disabled_pit.relaxed);
    locked.GetEvent().Active(static_cast<uint32_t>(Mode::RELAX));
    locked.Control(Ready());
  }
  std::printf("mask=%u A01-A06 B01-B08 passed\n", mask);
}
