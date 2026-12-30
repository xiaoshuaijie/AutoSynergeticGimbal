// SPDX-License-Identifier: Apache-2.0
// Adapted from FHU-RoboMaster/SynergeticGimbal. Changes described in NOTICE.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "AutoSynergeticGimbalMbc.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "pid.hpp"

/**
 * @brief 三轴关节标定、行程限制和串级 PID 参数。
 *        Joint calibration, travel limits and cascaded PID settings for all three axes.
 */
struct AutoSynergeticControlParam
{
  bool calibrated = false;  ///< 已确认三轴标定
  ///< All three axes have been calibrated
  bool allow_continuous = false;  ///< 允许大轴连续旋转
  ///< Allow continuous rotation of the platform
  float small_zero = 0;  ///< 小轴对中时的编码器角 (rad)
  ///< Small yaw encoder angle at center (rad)
  float small_min = 0;  ///< 小轴负向软限位的编码器绝对角 (rad)
  ///< Absolute encoder angle at the negative small yaw stop (rad)
  float small_max = 0;  ///< 小轴正向软限位的编码器绝对角 (rad)
  ///< Absolute encoder angle at the positive small yaw stop (rad)
  float big_zero = 0;  ///< 大轴关节零位对应的电机角 (rad)
  ///< Motor angle at the platform joint zero (rad)
  float big_min = 0;  ///< 大轴负向保护边界的电机绝对位置 (rad)
  ///< Absolute motor position at the negative platform stop (rad)
  float big_max = 0;  ///< 大轴正向保护边界的电机绝对位置 (rad)
  ///< Absolute motor position at the positive platform stop (rad)
  bool big_unlimited = false;  ///< 确认无限位时设为 true，两端均填 0
  ///< Explicitly allow unrestricted travel with both limits set to zero
  bool big_limits_unwrapped = false;  ///< 多圈限位使用已展开的电机绝对位置
  ///< Multi-turn limits use unwrapped absolute motor positions
  float big_ratio = 0;  ///< 大轴电机转角与关节转角之比
  ///< Motor rotation per unit of platform rotation
  float big_period = 0;  ///< 大轴电机反馈的回绕周期 (rad)，连续位置填 0
  ///< Platform motor feedback period (rad), 0 for continuous position
  float follow_sign = 1;  ///< 大轴随动方向，取 +1 或 -1
  ///< Platform follow direction, +1 or -1
  float deadband = 0.03f;  ///< 小轴偏角的随动死区半宽 (rad)
  ///< Half-width of the follow deadband about the small yaw center (rad)
  float pit_zero = 0;  ///< 俯仰中位的编码器角 (rad)
  ///< Pitch encoder angle at center (rad)
  float pit_min = 0;  ///< 俯仰下限的编码器角 (rad)
  ///< Pitch encoder angle at the lower stop (rad)
  float pit_max = 0;  ///< 俯仰上限的编码器角 (rad)
  ///< Pitch encoder angle at the upper stop (rad)
  float pit_sign = -1;  ///< 俯仰编码器与 IMU 同向取 +1，反向取 -1
  ///< +1 if the encoder and IMU pitch directions agree, -1 otherwise
  float yaw_rate = 1;  ///< 满杆偏航角速度 (rad/s)
  ///< Yaw rate at full stick deflection (rad/s)
  float pit_rate = 1;  ///< 满杆俯仰角速度 (rad/s)
  ///< Pitch rate at full stick deflection (rad/s)
  LibXR::PID<float>::Param pid_yaw_angle{};  ///< 头部偏航角度环 PID，忽略 cycle
  ///< Head yaw angle-loop PID, cycle ignored
  LibXR::PID<float>::Param pid_yaw_omega{};  ///< 小轴角速度环 PID
  ///< Small yaw rate-loop PID
  LibXR::PID<float>::Param pid_pit_angle{};  ///< 头部俯仰角度环 PID，忽略 cycle
  ///< Head pitch angle-loop PID, cycle ignored
  LibXR::PID<float>::Param pid_pit_omega{};  ///< 俯仰角速度环 PID
  ///< Pitch rate-loop PID
  LibXR::PID<float>::Param pid_big_follow{};  ///< 大轴随动环 PID，由小轴偏角给定转速
  ///< Platform follow PID that converts small yaw offset to a rate target
  LibXR::PID<float>::Param pid_big_omega{};  ///< 大轴角速度环 PID
  ///< Platform rate-loop PID
  bool auto_enabled = false;
  uint32_t auto_timeout_us = 0;
  float j_yaw = 0, j_pit = 0, j_big = 0;
  float yaw_k = 0, big_k = 0;  // PID joint-speed feed-forward (N m s/rad)
  float pit_lc = 0, pit_theta = 0;
  AutoSynergetic::Mbc::Param mbc{};
  float patrol_yaw_rate = 0, patrol_range = 0, patrol_omega = 0;
  LibXR::PID<float>::Param pid_big_hold{};
  float pit_max_torque = 10, big_max_torque = 10;  // DM MIT t_max (N m)
};

/**
 * @brief 双偏航与俯仰控制算法及其输入输出。
 *        Dual-yaw and pitch control algorithms, inputs and outputs.
 */
namespace AutoSynergetic
{
enum class Behavior : uint8_t
{
  IDLE,
  MANUAL,
  TRACK,
  PATROL,
  LINK_HOLD
};
enum class Reason : uint8_t
{
  NONE,
  DISABLED,
  NO_FRAME,
  STALE,
  INVALID,
  SEQUENCE,
  EPOCH,
  ORDER,
  UNAUTHORIZED,
  TIMEOUT,
  CONFLICT
};
// Exactly the Aimer host/target_euler layout. This is NOT CMD::GimbalCMD.
struct TargetEuler
{
  float rol{}, pit{}, yaw{};                 // FLU, rad
  float rol_dot{}, pit_dot{}, yaw_dot{};     // rad/s
  float rol_ddot{}, pit_ddot{}, yaw_ddot{};  // rad/s^2
};
static_assert(std::is_standard_layout_v<TargetEuler> &&
              std::is_trivially_copyable_v<TargetEuler>);
static_assert(sizeof(float) == 4 && sizeof(TargetEuler) == 36);
static_assert(offsetof(TargetEuler, rol) == 0 && offsetof(TargetEuler, pit) == 4 &&
              offsetof(TargetEuler, yaw) == 8 && offsetof(TargetEuler, rol_dot) == 12 &&
              offsetof(TargetEuler, pit_dot) == 16 &&
              offsetof(TargetEuler, yaw_dot) == 20 &&
              offsetof(TargetEuler, rol_ddot) == 24 &&
              offsetof(TargetEuler, pit_ddot) == 28 &&
              offsetof(TargetEuler, yaw_ddot) == 32);

// Separate local metadata. valid requires a known target state for THIS sample.
struct RxMeta
{
  uint64_t rx_us{};
  uint32_t source_epoch{}, seq{};
  bool valid{}, has_target{};
};

struct EulerRates
{
  float pitch, yaw;
};
inline EulerRates ComputeEulerRates(float roll, float pitch, float gyro_y, float gyro_z)
{
  const float s = std::sin(roll), c = std::cos(roll);
  return {gyro_y * c - gyro_z * s,
          (gyro_y * s + gyro_z * c) / std::max(std::cos(pitch), 0.2f)};
}

struct OperatorInput
{
  uint64_t rc_stamp{};
  uint32_t rc_seq{};
  uint8_t left{}, right{};
  bool neutral{};
  TargetEuler target{};
  RxMeta meta{};
  uint64_t received_us{};
  bool local{}, new_rc{}, left_edge{}, right_edge{}, from_top{}, right_was_top{};
  bool gap{}, malformed{}, conflict{}, stop{};
  uint32_t request_version{}, top_seq{};
  Reason admission = Reason::NO_FRAME, rejected = Reason::NONE;
};

/// 运行期只保留标定和限位，PID 各自持有参数副本。
/// Retain only joint settings at runtime. Each LibXR PID owns its parameters.
struct JointSettings
{
  explicit JointSettings(const AutoSynergeticControlParam& p)
      : small_zero(p.small_zero),
        big_zero(p.big_zero),
        big_ratio(p.big_ratio),
        big_period(p.big_period),
        follow_sign(p.follow_sign),
        deadband(p.deadband),
        pit_zero(p.pit_zero),
        pit_sign(p.pit_sign),
        yaw_rate(p.yaw_rate),
        pit_rate(p.pit_rate),
        allow_continuous(p.allow_continuous),
        auto_enabled(p.auto_enabled),
        auto_timeout_us(p.auto_timeout_us),
        j_yaw(p.j_yaw),
        j_pit(p.j_pit),
        j_big(p.j_big),
        yaw_k(p.yaw_k),
        big_k(p.big_k),
        pit_lc(p.pit_lc),
        pit_theta(p.pit_theta),
        patrol_yaw_rate(p.patrol_yaw_rate),
        patrol_range(p.patrol_range),
        patrol_omega(p.patrol_omega)
  {
  }

  float small_zero;
  float big_zero, big_ratio, big_period;
  float follow_sign, deadband, pit_zero, pit_sign;
  float yaw_rate, pit_rate;
  bool allow_continuous, auto_enabled;
  uint32_t auto_timeout_us;
  float j_yaw, j_pit, j_big, yaw_k, big_k, pit_lc, pit_theta;
  float patrol_yaw_rate, patrol_range, patrol_omega;
};

/// 按 LibXR 当前时基计算间隔。超出时基范围的输入不能参与回绕运算。
/// Use the configured LibXR wrap range and reject out-of-range timestamps first.
inline uint64_t ElapsedUs(uint64_t now, uint64_t stamp)
{
  const auto max_us = LibXR::Detail::TimebaseMaxValidUs();
  if (now > max_us || stamp > max_us) return UINT64_MAX;
  return (LibXR::MicrosecondTimestamp(now) - LibXR::MicrosecondTimestamp(stamp))
      .ToMicrosecond();
}

/**
 * @brief 一个控制周期内采集的命令、惯性测量值与电机反馈。
 *        Commands, inertial measurements and motor feedback for one control tick.
 *
 * @note 所有时间戳共用微秒时基，数据源时间戳为 0 表示尚未收到数据。
 *       All timestamps use the same microsecond clock. A source timestamp of zero means
 *       no sample has arrived.
 */
struct Sample
{
  uint64_t now{};  ///< 采样结束时间 (µs)
  ///< End of sampling (µs)
  uint64_t period{};  ///< 相邻采样间隔 (µs)
  ///< Tick interval (µs)
  uint64_t command_stamp{};  ///< 手动命令的发布时间
  ///< Manual command publication time
  uint64_t head_euler_stamp{};  ///< 头部欧拉角的发布时间
  ///< Head Euler angle publication time
  uint64_t head_gyro_stamp{};  ///< 头部角速度的发布时间
  ///< Head angular velocity publication time
  uint64_t big_euler_stamp{};  ///< 平台欧拉角的发布时间
  ///< Platform Euler angle publication time
  uint64_t big_gyro_stamp{};  ///< 平台角速度的发布时间
  ///< Platform angular velocity publication time
  uint64_t small_stamp{};  ///< 小轴反馈帧的接收时间
  ///< Small yaw feedback reception time
  uint64_t pit_stamp{};  ///< 俯仰反馈帧的接收时间
  ///< Pitch feedback reception time
  uint64_t big_stamp{};  ///< 大轴反馈帧的接收时间
  ///< Platform motor feedback reception time
  float yaw{};  ///< 头部惯性偏航角 (rad)
  ///< Head inertial yaw (rad)
  float roll{};
  float pitch{};
  float small_omega{}, pit_omega{}, big_omega{};  ///< 头部惯性俯仰角 (rad)
  ///< Head inertial pitch (rad)
  float gyro_z{};  ///< 头部 Z 轴角速度 (rad/s)
  ///< Head Z rate (rad/s)
  float gyro_y{};  ///< 头部 Y 轴角速度 (rad/s)
  ///< Head Y rate (rad/s)
  float big_yaw{};  ///< 平台惯性偏航角 (rad)，用于有效性检查
  ///< Platform inertial yaw used for validation (rad)
  float big_rate{};  ///< 平台 Z 轴角速度 (rad/s)
  ///< Platform Z rate (rad/s)
  float small_position{};  ///< 小轴单圈角 (rad)
  ///< Small yaw encoder angle (rad)
  float big_position{};  ///< 大轴电机位置 (rad)
  ///< Platform motor position (rad)
  float pit_position{};  ///< 俯仰单圈角 (rad)
  ///< Pitch encoder angle (rad)
  float small_temp{};  ///< 小轴温度 (°C)
  ///< Small yaw temperature (°C)
  float big_temp{};  ///< 大轴温度 (°C)
  ///< Platform motor temperature (°C)
  float pit_temp{};  ///< 俯仰温度 (°C)
  ///< Pitch motor temperature (°C)
  float yaw_stick{};  ///< 偏航杆量，按 [-1, 1] 限幅
  ///< Yaw stick input, clamped to [-1, 1]
  float pit_stick{};  ///< 俯仰杆量，按 [-1, 1] 限幅
  ///< Pitch stick input, clamped to [-1, 1]
  bool manual_online{};  ///< 命令源在线且处于手动模式
  ///< Command source online in operator control mode
  bool small_ok{};  ///< 小轴驱动更新成功
  ///< Small yaw Update returned OK
  bool pit_ok{};  ///< 俯仰驱动更新成功
  ///< Pitch Update returned OK
  bool big_ok{};  ///< 大轴驱动更新成功
  ///< Platform Update returned OK
  uint8_t small_state{};  ///< 小轴状态，1 表示正常
  ///< Small yaw motor state, 1 when ready
  uint8_t pit_state{};  ///< 俯仰电机状态，0 失能，1 使能，其他值表示故障
  ///< Pitch motor state, 0 disabled, 1 enabled, other values indicate a fault
  uint8_t big_state{};  ///< 大轴电机状态，0 失能，1 使能，其他值表示故障
  ///< Platform motor state, 0 disabled, 1 enabled, other values indicate a fault
  OperatorInput input{};
};

/**
 * @brief 将角度折算到以零为中心的单圈范围。
 *        Wrap an angle to one revolution centered on zero.
 *
 * @param angle 待折算的角度 (rad)。
 *              Input angle (rad).
 *
 * @return 与输入等价的有符号角度，范围为 [-π, π] (rad)。
 *         Equivalent signed angle in [-π, π] (rad).
 */
inline float Wrap(float angle)
{
  // 保留半圈角差的符号，避免在 ±π 处改变控制方向。
  // Preserve the sign of half-turn errors at the ±π boundary.
  return std::remainder(angle, static_cast<float>(LibXR::TWO_PI));
}

/**
 * @brief 三轴云台运动学，跟踪大轴圈数并将头部目标限制在机械行程内。
 *        Track platform turns and constrain head targets to the joint limits.
 */
class Kinematics
{
 public:
  /// 只在构造时将三轴绝对限位换算为控制环使用的相对关节角。
  /// Convert absolute stops to joint offsets once, before the control loop starts.
  explicit Kinematics(const AutoSynergeticControlParam& param)
      : small_min_(Wrap(param.small_min - param.small_zero)),
        small_max_(Wrap(param.small_max - param.small_zero)),
        big_min_(BigLimit(param, param.big_min)),
        big_max_(BigLimit(param, param.big_max)),
        pit_min_(Wrap(param.pit_min - param.pit_zero)),
        pit_max_(Wrap(param.pit_max - param.pit_zero)),
        big_unlimited_(param.big_unlimited)
  {
  }

  float SmallMin() const { return small_min_; }
  float SmallMax() const { return small_max_; }
  float BigMin() const { return big_min_; }
  float BigMax() const { return big_max_; }
  bool BigUnlimited() const { return big_unlimited_; }
  // 在硬保护线内留出制动余量。短行程每侧最多占用该侧的四分之一。
  // Reserve braking space inside each hard stop, capped for short travel.
  float BigSoftMin() const { return big_min_ + std::min(0.05f, -0.25f * big_min_); }
  float BigSoftMax() const { return big_max_ - std::min(0.05f, 0.25f * big_max_); }

  float LimitBigRate(float rate) const
  {
    if (big_unlimited_) return rate;
    // Only taper outward motion. Leave braking and inward travel available.
    constexpr float APPROACH_GAIN = 4.0f;  // s^-1
    const float lower = std::min(0.0f, BigSoftMin() - big_joint_angle_);
    const float upper = std::max(0.0f, BigSoftMax() - big_joint_angle_);
    return std::clamp(rate, APPROACH_GAIN * lower, APPROACH_GAIN * upper);
  }

  float PitMin() const { return pit_min_; }
  float PitMax() const { return pit_max_; }

  /// 有行程限制时保留大轴多圈角，发布给底盘时才折算到单圈。
  /// Keep the multi-turn angle for travel checks and wrap it for the chassis.
  float BigJointAngle() const { return big_joint_angle_; }

  /// 单圈输出只归一化一次。 / Wrap only if the stored angle is multi-turn.
  float ReportedBigYaw(const JointSettings& param) const
  {
    return param.big_period > 0 && big_unlimited_ ? big_joint_angle_
                                                  : Wrap(big_joint_angle_);
  }

  /// 大轴已建立参考位置且中途未丢圈。 / The platform reference is still valid.
  bool HasDatum() const { return have_big_position_ && !datum_lost_; }

  /**
   * @brief 按传动比将大轴电机位置换算为关节角，回绕反馈按相邻帧的最短角差累加。
   *        Convert motor position to platform angle using the gear ratio. For wrapping
   *        feedback, accumulate the shortest displacement between samples.
   *
   * @note 回绕反馈中断后，RELAX 也无法恢复丢失的圈数。
   *       After a gap in wrapping feedback, RELAX cannot recover the lost turn count.
   *
   * @param param 大轴标定参数。 / Platform calibration.
   * @param position 大轴电机位置 (rad)。 / Platform motor position (rad).
   * @param valid 反馈和采样间隔是否有效。 / Valid feedback and sampling interval.
   */
  void UpdateBigYaw(const AutoSynergeticControlParam& param, float position, bool valid)
  {
    AccumulateBigYaw(JointSettings(param), position, valid);
  }

  /// 仅在新帧到达时更新圈数。间隔过大时无法从最短角差恢复真实位移。
  /// Only integrate new frames. A long gap makes the shortest displacement ambiguous.
  void TrackBigYaw(const JointSettings& param, const Sample& sample, bool valid,
                   uint64_t max_gap_us)
  {
    if (valid && param.big_period > 0 && last_big_stamp_ != 0)
    {
      if (sample.big_stamp == last_big_stamp_) return;
      valid = ElapsedUs(sample.big_stamp, last_big_stamp_) <= max_gap_us;
    }
    if (valid) last_big_stamp_ = sample.big_stamp;
    AccumulateBigYaw(param, sample.big_position, valid);
  }

 private:
  static float BigLimit(const AutoSynergeticControlParam& param, float position)
  {
    // 未标定时传动比可能为零，由 ValidateConfig 拒绝。
    // The uncalibrated ratio can be zero. ValidateConfig rejects it.
    if (param.big_unlimited || !(param.big_ratio > 0)) return 0;
    float offset = position - param.big_zero;
    if (param.big_period > 0 && !param.big_limits_unwrapped)
    {
      offset = std::remainder(offset, param.big_period);
    }
    return offset / param.big_ratio;
  }

  void AccumulateBigYaw(const JointSettings& param, float position, bool valid)
  {
    // 只在上电时选取最近零点的圈。掉线后无法推断丢失的圈数。
    // Choose the nearest turn at boot. A gap can hide entire revolutions.
    if (datum_lost_) return;
    if (!valid)
    {
      if (have_big_position_ && param.big_period > 0)
      {
        datum_lost_ = true;
      }
      return;
    }

    if (param.big_period == 0)
    {
      big_joint_angle_ = (position - param.big_zero) / param.big_ratio;
    }
    else
    {
      const float previous = have_big_position_ ? last_big_position_ : param.big_zero;
      big_joint_angle_ +=
          std::remainder(position - previous, param.big_period) / param.big_ratio;
      if (big_unlimited_)
      {
        big_joint_angle_ = Wrap(big_joint_angle_);
      }
    }
    last_big_position_ = position;
    have_big_position_ = true;
  }

 public:
  /// 进入闭环时以当前姿态为目标，避免沿用上次使能的目标。
  /// Start each activation at the measured attitude.
  void AlignTargets(const Sample& sample)
  {
    yaw_target_ = sample.yaw;
    pit_target_ = sample.pitch;
  }

  /// 头部惯性角目标和限幅后的角度环误差 (rad)。
  /// Inertial head targets and constrained angle-loop errors (rad).
  struct Targets
  {
    float yaw;
    float pit;
    float yaw_error;
    float pit_error;
    // Requested encoder positions before clipping. Used to suppress only
    // derivatives which would drive a clipped target farther out of travel.
    float small_demand{}, pit_demand{};
  };

  /**
   * @brief 积分摇杆指令，按剩余行程限制头部偏航和俯仰目标。
   *        Integrate stick commands within the remaining yaw and pitch travel.
   *
   * @param param 关节标定和满杆转速。 / Joint calibration and full-stick rates.
   * @param sample 本拍输入。 / Inputs for this tick.
   * @param small 小轴相对中位偏角 (rad)。 / Small yaw offset (rad).
   * @param pit 俯仰相对中位偏角 (rad)。 / Pitch offset (rad).
   * @param dt 实测控制周期 (s)。 / Measured control period (s).
   */
  Targets UpdateTargets(const AutoSynergeticControlParam& param, const Sample& sample,
                        float small, float pit, float dt)
  {
    return CalculateTargets(JointSettings(param), sample, small, pit, dt);
  }

  /// 控制线程使用构造时保存的标定。 / Use the controller's cached joint settings.
  Targets CalculateTargets(const JointSettings& param, const Sample& sample, float small,
                           float pit, float dt)
  {
    return Resolve(
        param, sample, small, pit,
        yaw_target_ + std::clamp(sample.yaw_stick, -1.0f, 1.0f) * param.yaw_rate * dt,
        pit_target_ + std::clamp(sample.pit_stick, -1.0f, 1.0f) * param.pit_rate * dt);
  }

  Targets Motion(const JointSettings& p, const Sample& s, float small, float pit,
                 float dt, Behavior behavior, bool entering)
  {
    if (entering)
    {
      AlignTargets(s);
      reference_yaw_ = s.yaw;
      reference_pit_ = s.pitch;
      start_us_ = s.now;
      direction_ = 1;
      amplitude_ =
          std::max(0.0f, std::min({p.patrol_range, pit - pit_min_, pit_max_ - pit}));
    }
    if (behavior == Behavior::MANUAL) return CalculateTargets(p, s, small, pit, dt);
    if (behavior == Behavior::TRACK)
      return Resolve(p, s, small, pit, s.input.target.yaw, s.input.target.pit);
    if (behavior == Behavior::LINK_HOLD)
      return Resolve(p, s, small, pit, reference_yaw_, reference_pit_);

    if (!big_unlimited_)
    {
      const float margin = std::min(0.05f, (BigSoftMax() - BigSoftMin()) * 0.2f);
      if (direction_ > 0 && big_joint_angle_ >= BigSoftMax() - margin)
        direction_ = -1;
      else if (direction_ < 0 && big_joint_angle_ <= BigSoftMin() + margin)
        direction_ = 1;
    }
    // Use elapsed time, never integrate pitch steps into the center.
    const float phase =
        amplitude_ == 0
            ? 0
            : static_cast<float>(ElapsedUs(s.now, start_us_)) * 1e-6f * p.patrol_omega;
    const float step =
        big_unlimited_ && !p.allow_continuous ? 0 : direction_ * p.patrol_yaw_rate * dt;
    return Resolve(p, s, small, pit, yaw_target_ + step,
                   reference_pit_ + amplitude_ * std::sin(phase));
  }

  Targets Resolve(const JointSettings& param, const Sample& sample, float small,
                  float pit, float yaw, float pitch)
  {
    const float delta = Wrap(yaw - sample.yaw);
    const float yaw_error = std::clamp(delta, small_min_ - small, small_max_ - small);
    yaw_target_ = Wrap(sample.yaw + yaw_error);

    const float pit_demand = pit + (pitch - sample.pitch) * param.pit_sign;
    // 限幅会掩盖溢出，向保护逻辑传递原始非有限值。
    // Preserve overflow for the guard before clamping can hide it.
    if (!std::isfinite(pit_demand))
    {
      return {yaw_target_, pit_target_, yaw_error, pit_demand};
    }
    const float pit_error =
        (std::clamp(pit_demand, pit_min_, pit_max_) - pit) * param.pit_sign;
    pit_target_ = sample.pitch + pit_error;
    return {yaw_target_, pit_target_, yaw_error, pit_error, small + delta, pit_demand};
  }

  /// 俯仰接近 ±90° 时限制偏航角速度增益。
  /// Bound the yaw rate gain near ±90° pitch.
  static float YawRate(const Sample& sample)
  {
    return ComputeEulerRates(sample.roll, sample.pitch, sample.gyro_y, sample.gyro_z).yaw;
  }

 private:
  float reference_yaw_{}, reference_pit_{}, amplitude_{}, direction_{};
  uint64_t start_us_{};
  uint64_t last_big_stamp_ = 0;
  const float small_min_;
  const float small_max_;
  const float big_min_;
  const float big_max_;
  const float pit_min_;
  const float pit_max_;
  const bool big_unlimited_;
  float yaw_target_ = 0.0f;
  float pit_target_ = 0.0f;
  float big_joint_angle_ = 0.0f;
  float last_big_position_ = 0.0f;
  bool have_big_position_ = false;
  bool datum_lost_ = false;
};
}  // namespace AutoSynergetic
