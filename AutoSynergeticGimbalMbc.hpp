// SPDX-License-Identifier: Apache-2.0
// Adapted from AutoGimbalMbc. Independent three-axis implementation, see NOTICE.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace AutoSynergetic
{
// All rates and angles here are Euler coordinates. Motor direction conversion
// stays at the controller boundary. Big yaw inertia is motor-command referred.
class Mbc
{
 public:
  struct Param
  {
    bool enable_pit = false, enable_small_yaw = false, enable_big_yaw = false;
    float j_pit = 0, j_yaw0 = 0, j_yaw_c2 = 0, j_yaw_s2 = 0, j_big = 0;
    float pit_kp = 0, pit_kd = 0, pit_wo = 0, pit_wmax = 0;
    float yaw_kp = 0, yaw_kd = 0, yaw_wo = 0, yaw_wmax = 0;
    float big_kd = 0, big_wo = 0;
    float pit_b = 0, pit_tc = 0, yaw_b = 0, yaw_tc = 0, big_b = 0, big_tc = 0;
    float pit_torque_max = 0, yaw_torque_max = 0, big_torque_max = 0;
    float fric_eps = 0.1f, base_tau = 0, pit_yaw_acc = 0;
    bool coupling = false;

    uint8_t Mask() const
    {
      return enable_pit | (enable_small_yaw << 1) | (enable_big_yaw << 2);
    }
    bool NeedsYawInertia() const
    {
      return enable_small_yaw || (enable_pit && (coupling || pit_yaw_acc != 0));
    }
  };

  struct Terms
  {
    float ff_pit{}, fb_pit{}, eso_pit{};
    float ff_yaw{}, fb_yaw{}, eso_yaw{};
    float ff_big{}, fb_big{}, eso_big{};
  };

  struct Reference
  {
    float pit_dot{}, pit_ddot{}, yaw_dot{}, yaw_ddot{}, big_rate_target{}, big_ddot{};
  };

  struct Feedback
  {
    float pitch, pit_rate, yaw_rate, big_rate;
    float pit_joint_rate, yaw_joint_rate, big_joint_rate;
  };

  static constexpr float MIN_DT = 0.0005f, MAX_DT = 0.01f, MAX_WO = 120.0f;

  static bool Valid(const Param& p)
  {
    if (!p.Mask()) return true;
    auto positive = [](float v) { return std::isfinite(v) && v > 0; };
    auto nonnegative = [](float v) { return std::isfinite(v) && v >= 0; };
    auto axis = [&](float kd, float wo, float b, float tc, float limit)
    {
      return positive(kd) && wo >= 0 && wo < MAX_WO && nonnegative(b) &&
             nonnegative(tc) && positive(limit);
    };
    if (!positive(p.fric_eps) || !nonnegative(p.base_tau)) return false;
    if (p.NeedsYawInertia())
    {
      const float span = std::hypot(p.j_yaw_c2, p.j_yaw_s2);
      if (!(p.j_yaw0 > span && std::isfinite(p.j_yaw0 + span))) return false;
    }
    if (p.enable_pit &&
        !(positive(p.j_pit) && std::isfinite(p.pit_yaw_acc) && nonnegative(p.pit_kp) &&
          positive(p.pit_wmax) &&
          axis(p.pit_kd, p.pit_wo, p.pit_b, p.pit_tc, p.pit_torque_max) &&
          (p.pit_yaw_acc == 0 || (nonnegative(p.yaw_b) && nonnegative(p.yaw_tc)))))
      return false;
    if (p.enable_small_yaw &&
        !(nonnegative(p.yaw_kp) && positive(p.yaw_wmax) &&
          axis(p.yaw_kd, p.yaw_wo, p.yaw_b, p.yaw_tc, p.yaw_torque_max)))
      return false;
    return !p.enable_big_yaw || (positive(p.j_big) && axis(p.big_kd, p.big_wo, p.big_b,
                                                           p.big_tc, p.big_torque_max));
  }

  Mbc(const Param& param, float pit_limit, float big_limit)
      : p_(param),
        pit_limit_(std::min(pit_limit, param.pit_torque_max)),
        big_limit_(std::min(big_limit, param.big_torque_max))
  {
  }

  const Param& GetParam() const { return p_; }
  const Terms& GetTerms() const { return terms_; }

  void Reset(float pit_rate, float yaw_rate, float big_rate)
  {
    pit_ = {pit_rate};
    yaw_ = {yaw_rate};
    big_ = {big_rate};
    terms_ = {};
  }

  // Bound the combined reference, including analytic feed-forward. Leave
  // non-finite intermediates visible so the caller can stop before saturation.
  static float TargetRate(float error, float dot, float kp, float kd, float wmax)
  {
    const float rate = (kp / kd) * error + dot;
    return std::isfinite(rate) ? std::clamp(rate, -wmax, wmax) : rate;
  }

  // A PID yaw request is already protected on entry. If yaw uses the model,
  // apply the same directional stop before using its acceleration for pitch.
  template <class ProtectYaw>
  bool Step(float dt, const Feedback& f, const Reference& r, float gravity, float& pit,
            float& yaw, float& big, ProtectYaw protect_yaw)
  {
    if (!p_.Mask()) return true;
    if (!(dt > 0 && dt <= MAX_DT)) return false;
    const float step = std::clamp(dt, MIN_DT, MAX_DT);
    const float k = p_.base_tau > 0 ? dt / (p_.base_tau + dt) : 0;
    float jy = 0, dj = 0;
    if (p_.NeedsYawInertia())
    {
      const float s = std::sin(2 * f.pitch), c = std::cos(2 * f.pitch);
      jy = p_.j_yaw0 + p_.j_yaw_c2 * c + p_.j_yaw_s2 * s;
      if (p_.coupling) dj = 2 * (p_.j_yaw_s2 * c - p_.j_yaw_c2 * s);
      if (!(jy > 0 && std::isfinite(jy) && std::isfinite(dj))) return false;
    }

    float yaw_acc = 0;
    const bool cross = p_.enable_pit && p_.pit_yaw_acc != 0;
    if (p_.enable_small_yaw || cross)
    {
      if (!yaw_.TrackBase(k, f.yaw_rate, f.yaw_joint_rate)) return false;
      const float rate = p_.enable_small_yaw ? r.yaw_dot : f.yaw_rate;
      const float extra =
          Friction(rate - yaw_.base, p_.yaw_b, p_.yaw_tc) + dj * f.pit_rate * f.yaw_rate;
      if (p_.enable_small_yaw)
      {
        if (!yaw_.Solve(step, jy, p_.yaw_torque_max, p_.yaw_wo, p_.yaw_kd, f.yaw_rate,
                        rate, r.yaw_ddot, extra, yaw, terms_.ff_yaw, terms_.fb_yaw,
                        terms_.eso_yaw))
          return false;
        protect_yaw();
      }
      if (cross)
      {
        yaw_acc = (yaw - extra) / jy;
        if (!std::isfinite(yaw_acc)) return false;
      }
    }
    if (p_.enable_pit)
    {
      if (!pit_.TrackBase(k, f.pit_rate, f.pit_joint_rate)) return false;
      const float extra = gravity + Friction(r.pit_dot - pit_.base, p_.pit_b, p_.pit_tc) -
                          0.5f * dj * f.yaw_rate * f.yaw_rate + p_.pit_yaw_acc * yaw_acc;
      if (!pit_.Solve(step, p_.j_pit, pit_limit_, p_.pit_wo, p_.pit_kd, f.pit_rate,
                      r.pit_dot, r.pit_ddot, extra, pit, terms_.ff_pit, terms_.fb_pit,
                      terms_.eso_pit))
        return false;
    }
    if (p_.enable_big_yaw)
    {
      if (!big_.TrackBase(k, f.big_rate, f.big_joint_rate)) return false;
      const float extra = Friction(r.big_rate_target - big_.base, p_.big_b, p_.big_tc);
      if (!big_.Solve(step, p_.j_big, big_limit_, p_.big_wo, p_.big_kd, f.big_rate,
                      r.big_rate_target, r.big_ddot, extra, big, terms_.ff_big,
                      terms_.fb_big, terms_.eso_big))
        return false;
    }
    return true;
  }

  // Check the final protected requests before sending any motor command.
  // Do not advance the ESO input until the entire dispatch has succeeded.
  bool Stage(float pit, float yaw, float big)
  {
    return (!p_.enable_pit || pit_.Stage(pit)) &&
           (!p_.enable_small_yaw || yaw_.Stage(yaw)) &&
           (!p_.enable_big_yaw || big_.Stage(big));
  }

  void Applied()
  {
    pit_.acceleration = pit_.next_acceleration;
    yaw_.acceleration = yaw_.next_acceleration;
    big_.acceleration = big_.next_acceleration;
  }

 private:
  float Friction(float speed, float b, float tc) const
  {
    const float scaled = speed / p_.fric_eps;
    return std::isfinite(scaled) ? b * speed + tc * std::tanh(scaled) : scaled;
  }

  struct Axis
  {
    float z1{}, z2{}, acceleration{}, next_acceleration{}, base{}, extra{}, inertia{};

    bool TrackBase(float k, float rate, float joint)
    {
      if (k > 0) base += k * (rate - joint - base);
      return std::isfinite(base);
    }
    bool Observe(float dt, float w, float wo, float bound)
    {
      if (wo == 0) return true;
      const float trial = z2 + dt * wo * wo * (w - z1);
      if (!std::isfinite(trial) || !std::isfinite(bound)) return false;
      const int n = wo * dt >= 1 && std::abs(trial) >= bound ? 2 : 1;
      const float h = dt / n;
      for (int i = 0; i < n; ++i)
      {
        const float e = w - z1;
        z1 += h * (acceleration + z2 + 2 * wo * e);
        const float next = z2 + h * wo * wo * e;
        if (!std::isfinite(z1) || !std::isfinite(next)) return false;
        z2 = std::clamp(next, -bound, bound);
      }
      return true;
    }
    bool Solve(float dt, float j, float limit, float wo, float kd, float w, float target,
               float ddot, float load, float& torque, float& ff, float& fb, float& eso)
    {
      if (!Observe(dt, w, wo, 2 * limit / j)) return false;
      inertia = j;
      extra = load;
      ff = j * ddot + load;
      fb = j * (kd * (target - w));
      eso = -j * z2;
      const float raw = ff + fb + eso;
      if (!std::isfinite(raw)) return false;
      torque = std::clamp(raw, -limit, limit);
      return true;
    }
    bool Stage(float request)
    {
      next_acceleration = (request - extra) / inertia;
      return std::isfinite(next_acceleration);
    }
  };

  const Param p_;
  const float pit_limit_, big_limit_;
  Axis pit_{}, yaw_{}, big_{};
  Terms terms_{};
};
}  // namespace AutoSynergetic
