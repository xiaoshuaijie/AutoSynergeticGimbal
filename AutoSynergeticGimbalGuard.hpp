// SPDX-License-Identifier: Apache-2.0
// Adapted from FHU-RoboMaster/SynergeticGimbal. Changes described in NOTICE.
#pragma once

#include <cmath>
#include <cstdint>

#include "AutoSynergeticGimbalKinematics.hpp"
#include "pid.hpp"

namespace AutoSynergetic
{
/**
 * @brief 通过云台事件请求的工作模式。
 *        Operating modes requested through gimbal events.
 */
enum class Mode : uint32_t
{
  RELAX,  ///< 三轴放松
  ///< Release all axes
  FOLLOW,  ///< 小轴稳向，大轴跟随小轴偏角
  ///< Stabilize the head and drive the platform to center the small yaw axis
  CONTINUOUS,  ///< 按随动方式控制，要求大轴允许连续旋转
  ///< Follow the head only if continuous platform rotation is permitted
  AUTOPATROL
};

/**
 * @brief 控制器在本拍结束时的状态。
 *        Controller state at the end of a control tick.
 */
enum class State : uint8_t
{
  RELAX,  ///< 三轴放松，复位闭环
  ///< Motors released, control loops reset
  ENABLING,  ///< 等待本轮使能后的三轴反馈，力矩请求为零
  ///< Await new feedback from all three motors with zero torque requests
  ACTIVE,  ///< 三轴闭环，允许输出力矩
  ///< All three axes are under closed-loop control and may request torque
  FAULT  ///< 锁存停机，需请求 RELAX 清除故障码
  ///< Stop and latch the fault code until RELAX is requested
};

/**
 * @brief 控制器锁存的停机原因。
 *        Shutdown reason latched by the controller.
 *
 * @note 排除故障后请求 RELAX。大轴丢圈时，须在已知零位重启。
 *       Request RELAX after correcting the fault. If the platform loses its turn count,
 *       restart at a known zero position.
 */
enum class Fault : uint8_t
{
  NONE,  ///< 无故障
  ///< No fault
  CONFIG,  ///< 未标定或参数无效
  ///< Uncalibrated or invalid settings
  CONTINUOUS_BLOCKED,  ///< 大轴禁止连续旋转
  ///< Continuous travel forbidden
  COMMAND,  ///< 非手动、离线或命令无效
  ///< Manual input missing or invalid
  IMU,  ///< 姿态或角速度无效或过期
  ///< Invalid or stale IMU data
  MOTOR,  ///< 电机反馈异常或运行中失能
  ///< Bad feedback or lost enable
  TEMPERATURE,  ///< 温度无效或过高
  ///< Invalid or excessive temperature
  TIMING,  ///< 控制周期为零或超过 10 ms
  ///< Zero period or over 10 ms
  DATUM_LOST,  ///< 大轴圈数不可信
  ///< Platform turn count unknown
  TRAVEL,  ///< 关节触发行程保护
  ///< Joint travel protection tripped
  ENABLE_TIMEOUT,  ///< 使能等待达到 100 ms
  ///< Arming reached the 100 ms deadline
  OUTPUT  ///< 运动学解算值、角速度目标或力矩请求为非有限值
  ///< Non-finite kinematics, rate target or torque request
};

/**
 * @brief 本拍的关节读数、控制目标、力矩请求和诊断信息。
 *        Joint readings, targets, torque requests and diagnostics for one tick.
 */
struct Output
{
  State state = State::RELAX;  ///< 本拍控制状态
  ///< Control state for this tick
  Fault fault = Fault::NONE;  ///< 锁存停机原因
  ///< Latched shutdown reason
  float raw_small{};  ///< 小轴编码器原始角度 (rad)
  ///< Raw small yaw encoder angle (rad)
  float raw_big{};  ///< 大轴电机原始位置 (rad)
  ///< Raw platform motor position (rad)
  float raw_pit{};  ///< 俯仰编码器原始角度 (rad)
  ///< Raw pitch encoder angle (rad)
  float small{};  ///< 小轴相对中位偏角 (rad)
  ///< Small yaw offset (rad)
  float big{};  ///< 大轴关节单圈角 (rad)
  ///< Wrapped platform joint angle (rad)
  float pit{};  ///< 俯仰相对中位偏角 (rad)
  ///< Pitch encoder offset (rad)
  float yaw_target{};  ///< 头部惯性偏航目标 (rad)
  ///< Inertial yaw target (rad)
  float pit_target{};  ///< 头部惯性俯仰目标 (rad)
  ///< Inertial pitch target (rad)
  float big_rate_target{};  ///< 平台角速度目标 (rad/s)
  ///< Platform rate target (rad/s)
  float yaw_torque{};  ///< 小轴力矩请求 (N·m)
  ///< Small yaw torque request (N·m)
  float pit_torque{};  ///< 俯仰力矩请求 (N·m)
  ///< Pitch torque request (N·m)
  float big_torque{};  ///< 大轴力矩请求 (N·m)
  ///< Platform torque request (N·m)
  Mode requested = Mode::RELAX;
  Behavior behavior = Behavior::IDLE;
  Reason reason = Reason::NONE, rejected = Reason::NONE;
  uint32_t rc_seq{}, auto_seq{}, epoch{}, request_version{};
  uint64_t auto_age_us = UINT64_MAX;
  bool auto_requested{}, auto_seen{}, auto_fresh{}, automatic{}, waiting_center{};
  bool big_hold{}, hold_stable{}, chassis_allowed{}, chassis_follow{};
  float big_target{}, yaw_rate_target{}, pit_rate_target{};
  float yaw_ff{}, pit_ff{}, yaw_torque_ff{}, pit_torque_ff{};
  float yaw_i{}, pit_i{}, big_i{};
  uint8_t mbc_mask{};
  bool has_target{};
  uint64_t rx_us{}, received_us{};
  Mbc::Terms mbc_terms{};
  float big_torque_ff{}, gravity{}, yaw_rate{}, pit_rate{};
};

/**
 * @brief 检查数据源时间戳是否有效且未超时。
 *        Check the validity and age of a source timestamp.
 *
 * @param now 本拍采样结束时间 (µs)。
 *            End of sampling for this tick (µs).
 * @param stamp 数据源时间戳 (µs)。
 *              Source timestamp (µs).
 * @param limit 允许的最大数据年龄 (µs)。
 *              Maximum sample age (µs).
 *
 * @return 时间戳非零且按当前时基计算的数据年龄不超过 limit 时返回 true。
 *         True for a nonzero timestamp within the age limit across clock wrap.
 */
inline bool Fresh(uint64_t now, uint64_t stamp, uint64_t limit)
{
  return stamp != 0 && ElapsedUs(now, stamp) <= limit;
}

/**
 * @brief 三轴控制的参数校验、反馈检查与输出保护。
 *        Validate calibration, feedback and outputs for the three control axes.
 *
 * @note 控制器按检查顺序锁存首个故障，仅在 RELAX 时清除。
 *       The controller latches the first fault until RELAX.
 */
class Guard
{
 public:
  /// 使能期限与同一拍到达的就绪反馈冲突时，优先报超时。
  /// The arming deadline takes precedence over readiness on the same tick.
  static constexpr uint64_t ENABLE_TIMEOUT_US = 100000;
  static constexpr uint64_t COMMAND_MAX_AGE_US = 100000;
  static constexpr uint64_t MOTOR_MAX_AGE_US = 50000;

  static bool FiniteTarget(const TargetEuler& f)
  {
    return std::isfinite(f.yaw) && std::isfinite(f.pit) && std::isfinite(f.yaw_dot) &&
           std::isfinite(f.pit_dot) && std::isfinite(f.yaw_ddot) &&
           std::isfinite(f.pit_ddot);
  }

  /// RELAX 期间也要检查大轴反馈，避免在恢复后误判圈数。
  /// Check platform feedback even in RELAX to detect gaps in turn tracking.
  static bool CanTrackBigYaw(const Sample& sample)
  {
    return sample.big_ok && Fresh(sample.now, sample.big_stamp, MOTOR_MAX_AGE_US) &&
           std::isfinite(sample.big_position) && sample.period <= MOTOR_MAX_AGE_US;
  }

  /**
   * @brief 检查三轴标定、行程、方向、满杆转速与分轴控制器配置。
   *        Validate calibration, travel, direction, full-stick rates and per-axis
   * settings.
   *
   * @param param 待检查的三轴控制参数。
   *              Three-axis control settings to check.
   * @param kinematics 三轴相对限位。 / Joint limits relative to each axis zero.
   *
   * @return 标定已确认且各项配置满足闭环要求时返回 true。
   *         True if calibration is confirmed and the settings permit closed-loop control.
   */
  static bool ValidateConfig(const AutoSynergeticControlParam& param,
                             const Kinematics& kinematics)
  {
    const float small_min = kinematics.SmallMin();
    const float small_max = kinematics.SmallMax();
    const float pit_min = kinematics.PitMin();
    const float pit_max = kinematics.PitMax();
    if (!param.calibrated || !std::isfinite(param.big_zero) ||
        !std::isfinite(param.small_zero) || !std::isfinite(param.big_ratio) ||
        param.big_ratio <= 0 || !std::isfinite(param.big_period) ||
        param.big_period < 0 || !std::isfinite(param.big_min) ||
        !std::isfinite(param.big_max))
    {
      return false;
    }

    // 零占位不能隐式取消保护。有限位时，换算后的负、正边界必须分居零位两侧。
    // Empty limits never imply unlimited motion. Bounded stops must straddle zero.
    const bool valid_big = param.big_unlimited
                               ? param.big_min == 0 && param.big_max == 0
                               : std::isfinite(kinematics.BigMin()) &&
                                     std::isfinite(kinematics.BigMax()) &&
                                     kinematics.BigMin() < 0 && kinematics.BigMax() > 0;
    const bool valid_travel = valid_big && std::abs(param.pit_sign) == 1 &&
                              std::abs(param.follow_sign) == 1 && param.deadband >= 0 &&
                              small_min < -param.deadband && small_max > param.deadband &&
                              small_min > -LibXR::PI && small_max < LibXR::PI &&
                              pit_min < 0 && pit_max > 0 && pit_max - pit_min < LibXR::PI;
    if (!valid_travel)
    {
      return false;
    }

    const auto& m = param.mbc;
    if (!Mbc::Valid(m)) return false;
    const float pit_rate_max = m.enable_pit ? m.pit_wmax : param.pid_pit_angle.out_limit;
    const float yaw_max = m.enable_small_yaw ? m.yaw_wmax : param.pid_yaw_angle.out_limit;
    const bool valid_rates = param.yaw_rate > 0 &&
                             param.yaw_rate <= param.pid_big_follow.out_limit &&
                             param.pit_rate > 0 && param.pit_rate <= pit_rate_max;
    if (!valid_rates)
    {
      return false;
    }

    if (!(std::isfinite(param.big_max_torque) &&
          param.big_max_torque > LibXR::PID_SIGMA &&
          std::isfinite(param.pit_max_torque) && param.pit_max_torque > LibXR::PID_SIGMA))
      return false;
    if (param.auto_enabled &&
        (!param.auto_timeout_us || !ValidatePid(param.pid_big_hold) ||
         param.pid_big_hold.cycle ||
         param.pid_big_hold.out_limit > param.pid_big_follow.out_limit ||
         !(param.patrol_yaw_rate > 0 && param.patrol_yaw_rate <= param.yaw_rate &&
           param.patrol_yaw_rate <= yaw_max && param.patrol_range >= 0 &&
           param.patrol_range <= (pit_max - pit_min) / 2 && param.patrol_omega >= 0 &&
           std::isfinite(param.patrol_omega) &&
           param.patrol_range * param.patrol_omega <= param.pit_rate)))
      return false;

    auto rate_pid = [](const auto& pid) { return ValidatePid(pid) && !pid.cycle; };
    auto inertia = [](float v) { return std::isfinite(v) && v >= 0; };
    if (!rate_pid(param.pid_big_follow) || !std::isfinite(param.pit_lc) ||
        !std::isfinite(param.pit_theta))
      return false;
    if (!m.enable_pit && !(ValidatePid(param.pid_pit_angle) &&
                           rate_pid(param.pid_pit_omega) && inertia(param.j_pit)))
      return false;
    if (!m.enable_small_yaw &&
        !(ValidatePid(param.pid_yaw_angle) && rate_pid(param.pid_yaw_omega) &&
          inertia(param.j_yaw) && std::isfinite(param.yaw_k)))
      return false;
    if (!m.enable_big_yaw && !(rate_pid(param.pid_big_omega) && inertia(param.j_big) &&
                               std::isfinite(param.big_k)))
      return false;
    return (m.enable_small_yaw ? m.yaw_torque_max : param.pid_yaw_omega.out_limit) <=
           SMALL_YAW_MAX_TORQUE_NM;
  }

  /**
   * @brief 检查运行条件，按检查顺序报告首个故障。
   *        Check the operating conditions and report the first fault encountered.
   *
   * @param param 已验证的控制参数。 / Validated control settings.
   * @param kinematics 本拍的关节跟踪状态。 / Joint tracking state for this tick.
   * @param mode 请求的随动或连续旋转模式。
   *             Requested follow or continuous mode.
   * @param sample 本拍的命令、传感器数据及采样时间。
   *               Commands, sensor readings and timing for this tick.
   * @param output 已换算关节角的本拍输出。
   *               Output containing the joint angles computed for this tick.
   *
   * @return 首个故障码，全部通过时返回 Fault::NONE。
   *         First fault code, or Fault::NONE if all checks pass.
   */
  static Fault CheckConditions(const AutoSynergeticControlParam& param,
                               const Kinematics& kinematics, Mode mode,
                               const Sample& sample, const Output& output)
  {
    return CheckInputs(JointSettings(param), kinematics, mode, sample, output,
                       CanTrackBigYaw(sample));
  }

  /// 位置跟踪与保护共用同一次大轴反馈检查，保留故障优先级。
  /// Reuse the platform feedback check without changing fault priority.
  static Fault CheckInputs(const JointSettings& param, const Kinematics& kinematics,
                           Mode mode, const Sample& sample, const Output& output,
                           bool big_valid)
  {
    if (mode == Mode::CONTINUOUS &&
        (!param.allow_continuous || !kinematics.BigUnlimited()))
    {
      return Fault::CONTINUOUS_BLOCKED;
    }
    if (sample.period == 0 || sample.period > MAX_PERIOD_US)
    {
      return Fault::TIMING;
    }

    if (!sample.manual_online || sample.input.conflict ||
        (sample.input.local &&
         !Fresh(sample.now, sample.input.rc_stamp, COMMAND_MAX_AGE_US)) ||
        !Fresh(sample.now, sample.command_stamp, COMMAND_MAX_AGE_US) ||
        !std::isfinite(sample.yaw_stick) || !std::isfinite(sample.pit_stick))
    {
      return Fault::COMMAND;
    }

    if (!Fresh(sample.now, sample.head_gyro_stamp, IMU_MAX_AGE_US) ||
        !Fresh(sample.now, sample.head_euler_stamp, IMU_MAX_AGE_US) ||
        !Fresh(sample.now, sample.big_gyro_stamp, IMU_MAX_AGE_US) ||
        !Fresh(sample.now, sample.big_euler_stamp, IMU_MAX_AGE_US) ||
        !std::isfinite(sample.roll) || !std::isfinite(sample.yaw) ||
        !std::isfinite(sample.pitch) || !std::isfinite(sample.gyro_z) ||
        !std::isfinite(sample.gyro_y) || !std::isfinite(sample.big_yaw) ||
        !std::isfinite(sample.big_rate))
    {
      return Fault::IMU;
    }

    if (!big_valid || !sample.pit_ok || !sample.small_ok ||
        !std::isfinite(sample.small_omega) || !std::isfinite(sample.pit_omega) ||
        !std::isfinite(sample.big_omega) ||
        !Fresh(sample.now, sample.small_stamp, MOTOR_MAX_AGE_US) ||
        !Fresh(sample.now, sample.pit_stamp, MOTOR_MAX_AGE_US) ||
        sample.small_state != 1 || sample.pit_state > 1 || sample.big_state > 1 ||
        !std::isfinite(output.small) || !std::isfinite(output.pit) ||
        !std::isfinite(output.big))
    {
      return Fault::MOTOR;
    }
    if (!std::isfinite(sample.big_temp) || !std::isfinite(sample.small_temp) ||
        !std::isfinite(sample.pit_temp) || sample.small_temp > SMALL_YAW_MAX_TEMP_C ||
        sample.big_temp > DM_MAX_TEMP_C || sample.pit_temp > DM_MAX_TEMP_C)
    {
      return Fault::TEMPERATURE;
    }

    if (!kinematics.HasDatum())
    {
      return Fault::DATUM_LOST;
    }
    if ((!kinematics.BigUnlimited() &&
         (kinematics.BigJointAngle() <= kinematics.BigMin() ||
          kinematics.BigJointAngle() >= kinematics.BigMax())) ||
        output.small < kinematics.SmallMin() - TRAVEL_MARGIN_RAD ||
        output.small > kinematics.SmallMax() + TRAVEL_MARGIN_RAD ||
        output.pit < kinematics.PitMin() - TRAVEL_MARGIN_RAD ||
        output.pit > kinematics.PitMax() + TRAVEL_MARGIN_RAD)
    {
      return Fault::TRAVEL;
    }

    return Fault::NONE;
  }

  /// LibXR PID 遇到非法输入会保留上次输出，解算值须在传入 PID 前检查。
  /// Reject non-finite inputs before LibXR PID can return its previous output.
  static bool CheckTargets(const Kinematics::Targets& targets, float yaw_omega)
  {
    return std::isfinite(yaw_omega) && std::isfinite(targets.yaw) &&
           std::isfinite(targets.pit) && std::isfinite(targets.yaw_error) &&
           std::isfinite(targets.pit_error);
  }

  static bool CheckRates(float yaw, float pit, float big)
  {
    return std::isfinite(yaw) && std::isfinite(pit) && std::isfinite(big);
  }

  static bool CheckTorques(const Output& output)
  {
    return std::isfinite(output.yaw_torque) && std::isfinite(output.pit_torque) &&
           std::isfinite(output.big_torque);
  }

  /// 三轴角速度目标和力矩请求须在限位保护前全部有效。
  /// Check all rate targets and torque requests before applying travel limits.
  static bool CheckOutput(float yaw_omega, float pit_omega, const Output& output)
  {
    return CheckRates(yaw_omega, pit_omega, output.big_rate_target) &&
           CheckTorques(output);
  }

  /**
   * @brief 到达软限位且力矩指向限位外时，将力矩和两级 PID 的积分清零。
   *        At a travel limit, block outward torque and clear both PID integrators.
   *
   * @param angle 相对中位的关节角 (rad)。
   *              Joint angle relative to center (rad).
   * @param min_angle 关节角下限 (rad)。
   *                  Lower joint limit (rad).
   * @param max_angle 关节角上限 (rad)。
   *                  Upper joint limit (rad).
   * @param torque 该轴的力矩请求 (N·m)，触发保护时原地清零。
   *               Torque request (N·m), set to zero in place when blocked.
   * @param position 该轴的角度环 PID。
   *                 Angle-loop PID for this axis.
   * @param rate 该轴的角速度环 PID。
   *             Rate-loop PID for this axis.
   */
  static void LimitTorque(float angle, float min_angle, float max_angle, float& torque,
                          LibXR::PID<float>& position, LibXR::PID<float>& rate)
  {
    if ((angle <= min_angle && torque < 0) || (angle >= max_angle && torque > 0))
    {
      torque = 0;
      position.SetIntegralError(0);
      rate.SetIntegralError(0);
    }
  }

 private:
  static constexpr uint64_t MAX_PERIOD_US = 10000;
  static constexpr uint64_t IMU_MAX_AGE_US = 50000;
  static constexpr float SMALL_YAW_MAX_TEMP_C = 75.0f;
  static constexpr float DM_MAX_TEMP_C = 90.0f;
  static constexpr float TRAVEL_MARGIN_RAD = 0.05f;
  static constexpr float SMALL_YAW_MAX_TORQUE_NM = 0.741f * 3.0f;

  /**
   * @brief 检查单个 PID 的增益和限幅。
   *        Validate the gains and limits of one PID loop.
   *
   * @param pid 待检查的 PID 参数。
   *            PID settings to check.
   *
   * @return 各参数有限且满足增益与限幅要求时返回 true。
   *         True if the gains and limits are finite and within the permitted ranges.
   */
  static bool ValidatePid(const LibXR::PID<float>::Param& pid)
  {
    return std::isfinite(pid.k) && pid.k > 0 && std::isfinite(pid.p) && pid.p > 0 &&
           std::isfinite(pid.i) && pid.i >= 0 && std::isfinite(pid.d) && pid.d >= 0 &&
           std::isfinite(pid.i_limit) && pid.i_limit >= 0 &&
           std::isfinite(pid.out_limit) && pid.out_limit > LibXR::PID_SIGMA;
  }
};
}  // namespace AutoSynergetic
