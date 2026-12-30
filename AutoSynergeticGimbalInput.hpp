// SPDX-License-Identifier: Apache-2.0
// Adapted from FHU-RoboMaster/SynergeticGimbal. Changes described in NOTICE.
#pragma once

#include "AutoSynergeticGimbalGuard.hpp"
#include "DR16.hpp"
#include "message.hpp"
#include "mutex.hpp"
#include "timebase.hpp"

namespace AutoSynergetic
{
// Only thread-context publishers. No motor, event or Topic calls under this lock.
class Inbox
{
 public:
  explicit Inbox(uint32_t timeout) : timeout_(timeout) {}

  void Subscribe(const char* name)
  {
    topic_ = LibXR::Topic::CreateTopic<TargetEuler>(name);
    auto cb = LibXR::Topic::Callback::Create(
        [](bool isr, Inbox* self, LibXR::MicrosecondTimestamp stamp,
           const TargetEuler& payload)
        {
          if (!isr) self->OnTarget(payload, stamp);
        },
        this);
    topic_.RegisterCallback(cb);
    enabled_ = true;
  }

  // Thread context only. Publish synchronously dispatches the original object.
  // Never pair with "latest" metadata, even if two submissions share rx_us.
  bool Submit(const TargetEuler& target, const RxMeta& meta)
  {
    Submission current{target, meta};
    {
      LibXR::Mutex::LockGuard lock(mutex_);
      if (!enabled_ || publishing_) return false;
      publishing_ = true;
      submission_ = &current;
    }
    topic_.Publish(current.payload, current.meta.rx_us);
    LibXR::Mutex::LockGuard lock(mutex_);
    submission_ = nullptr;
    publishing_ = false;
    return current.accepted;
  }

  void ResetSession(uint32_t epoch)
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    if (session_ && epoch_ == epoch) return;
    data_.gap |= data_.meta.valid;
    submission_ = nullptr;
    data_.meta = {};
    data_.target = {};
    data_.received_us = 0;
    data_.request_version = pending_version_ = 0;
    session_ = true;
    epoch_ = epoch;
    data_.admission = pending_ = Reason::NO_FRAME;
  }

  void Reconnect()
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    ClearEdges();
    data_.rc_stamp = 0;
    data_.left = data_.right = 0;
    data_.neutral = false;
    sticks_ = {};
    top_seen_ = false;
    left_ = right_ = 0;
  }

  // Record proof at the switch event, before FeedRC and the validated DBUS frame.
  void Edge(bool left, uint8_t position, uint64_t now)
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    (left ? left_ : right_) = position;
    pending_ = Admission(now);
    pending_version_ = version_;
    event_rx_ = data_.received_us;
  }

  static bool Neutral(const DR16::Data& rc)
  {
    const auto centered = [](int channel)
    { return std::abs(channel - static_cast<int>(DR16_CH_VALUE_MID)) <= 10; };
    return centered(rc.ch_l_x) && centered(rc.ch_l_y) && centered(rc.ch_r_x) &&
           centered(rc.ch_r_y) && !rc.x && !rc.y && !(rc.key & 0x0f);  // W/S/A/D
  }

  void Remote(const DR16::Data& rc, uint64_t stamp, uint64_t now)
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    const auto previous = data_.rc_stamp;
    if (!Fresh(now, stamp, Guard::COMMAND_MAX_AGE_US) || !rc.sw_l || rc.sw_l > 3 ||
        !rc.sw_r || rc.sw_r > 3 ||
        (previous && (stamp == previous || ElapsedUs(stamp, previous) >
                                               LibXR::Detail::TimebaseMaxValidUs() / 2)))
      return;
    const auto prev_left = data_.left;
    const auto prev_right = data_.right;
    // A later centered frame cannot authorize an earlier displaced switch edge.
    if (!data_.neutral) data_.left_edge = false;
    data_.rc_stamp = stamp;
    ++data_.rc_seq;
    data_.left = rc.sw_l;
    data_.right = rc.sw_r;
    data_.neutral = Neutral(rc);
    sticks_ = DR16::GimbalCommand(rc);
    if (previous && !Fresh(stamp, previous, Guard::COMMAND_MAX_AGE_US))
    {
      ClearEdges();
      top_seen_ = false;
      data_.stop = true;
      left_ = right_ = 0;
      return;
    }
    data_.new_rc = true;
    const bool l = previous && prev_left != rc.sw_l;
    const bool r = previous && prev_right != rc.sw_r;
    if (l && rc.sw_l == 1)
    {
      top_seen_ = left_ == 1 && rc.sw_r == 1 && prev_right == 1;
      data_.top_seq = data_.rc_seq;
    }
    if (rc.sw_r != 1) top_seen_ = false;
    if (l || r)
    {
      if (l)
      {
        data_.left_edge = left_ == rc.sw_l;
        data_.from_top = top_seen_ && prev_left == 1 && prev_right == 1;
      }
      if (r)
      {
        data_.right_edge = right_ == rc.sw_r && ((prev_right == 1) != (rc.sw_r == 1));
        data_.right_was_top = prev_right == 1;
      }
      if (l || data_.right_edge)
      {
        data_.admission = pending_;
        data_.request_version = pending_version_;
        if (pending_ == Reason::NONE &&
            (event_rx_ == stamp || !Fresh(stamp, event_rx_, timeout_)))
          data_.admission = Reason::ORDER;
      }
    }
    left_ = right_ = 0;
  }

  OperatorInput Take(bool stop, Sample& sample)
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    sample.yaw_stick = sticks_.yaw;
    sample.pit_stick = sticks_.pit;
    auto result = data_;
    result.local = true;
    result.stop |= stop;
    data_.stop = false;
    data_.gap = data_.malformed = false;
    // Only a complete manual TOP -> MID can survive a pending stop for one tick.
    if (!stop || !data_.left_edge || !data_.from_top || data_.left != 3 ||
        data_.right != 1)
      ClearEdges();
    return result;
  }

 private:
  struct Submission
  {
    TargetEuler payload;
    RxMeta meta;
    bool accepted{};
  };

  void OnTarget(const TargetEuler& payload, uint64_t stamp)
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    auto* submission = submission_;
    if (!submission || &payload != &submission->payload ||
        stamp != submission->meta.rx_us)
      return Reject(Reason::INVALID);
    submission_ = nullptr;
    const auto& f = submission->meta;
    const auto& old = data_.meta;
    const uint64_t now = LibXR::Timebase::GetMicroseconds();
    if (session_ && f.source_epoch != epoch_) return Reject(Reason::EPOCH);
    if (!f.valid || !Fresh(now, f.rx_us, timeout_)) return Reject(Reason::INVALID);
    if (old.valid &&
        (!Forward(f.seq, old.seq) ||
         ElapsedUs(f.rx_us, old.rx_us) > LibXR::Detail::TimebaseMaxValidUs() / 2))
      return Reject(Reason::SEQUENCE);
    if (f.has_target && !Guard::FiniteTarget(payload))
    {
      data_.malformed = true;
      return Reject(Reason::INVALID);
    }
    if (old.valid && !Fresh(now, old.rx_us, timeout_))
    {
      data_.gap = true;
      data_.admission = pending_ = Reason::STALE;
    }
    session_ = true;
    epoch_ = f.source_epoch;
    data_.meta = f;
    data_.target = f.has_target ? payload : TargetEuler{};
    data_.received_us = now;
    ++version_;
    submission->accepted = true;
  }

  LibXR::Topic topic_;
  Submission* submission_{};
  bool enabled_{}, publishing_{};

  static bool Forward(uint32_t next, uint32_t prev)
  {
    return next != prev && next - prev < 0x80000000u;
  }
  void Reject(Reason reason) { data_.rejected = reason; }
  Reason Admission(uint64_t now) const
  {
    if (!data_.meta.valid) return Reason::NO_FRAME;
    if (data_.received_us == now || now == data_.meta.rx_us ||
        ElapsedUs(now, data_.received_us) > LibXR::Detail::TimebaseMaxValidUs() / 2)
      return Reason::ORDER;
    return Fresh(now, data_.meta.rx_us, timeout_) ? Reason::NONE : Reason::STALE;
  }
  void ClearEdges()
  {
    data_.left_edge = data_.right_edge = data_.new_rc = false;
    data_.from_top = data_.right_was_top = false;
  }
  LibXR::Mutex mutex_;
  const uint32_t timeout_;
  OperatorInput data_{};
  CMD::GimbalCMD sticks_{};
  Reason pending_ = Reason::NO_FRAME;
  uint32_t version_{}, pending_version_{}, epoch_{};
  uint64_t event_rx_{};
  uint8_t left_{}, right_{};
  bool session_{}, top_seen_{};
};
}  // namespace AutoSynergetic
