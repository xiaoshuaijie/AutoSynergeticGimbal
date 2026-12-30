# AutoSynergeticGimbal

独立的 XRobot 1.0.1 单板双偏航云台模块。头部使用小 Yaw 和 Pitch，平台使用大 Yaw。依赖 LibXR、FHU-RoboMaster 的 CMD、DR16 和 Motor。生产构建无需其他云台模块或视觉工程。

An independent XRobot 1.0.1 module for a single-board, dual-yaw gimbal. The head has small yaw and pitch, and the platform has big yaw. Production builds require LibXR, CMD, DR16 and Motor. See [English integration notes](#english-integration-notes).

## 接入和标定

在 helm 中选用 `User/sentry_auto.yaml`，原版配置为 `User/sentry.yaml`。一套固件只实例化一个云台。构造顺序为 CMD、DR16、两套 IMU 和三台电机、云台、底盘、EventBinder。构造参数顺序见 [主头文件](AutoSynergeticGimbal.hpp)。使用 C++20。

```yaml
# User/sentry_auto.yaml 中 param.control 的节选
calibrated: false
auto_enabled: false
auto_timeout_us: 0
mbc:
  enable_pit: false
  enable_small_yaw: false
  enable_big_yaw: false
```

**默认配置拒绝使能。** 先核对两套 IMU 轴向和零点、三轴编码器正方向、机械行程、大轴传动比和回绕周期、驱动器量程与控制参数。仅在完成标定后设置 `calibrated`。示例中的零模型参数不能用于 MBC。修改选型或参数后重新生成、编译并构造实例。

| 配置 | 作用与单位 |
| --- | --- |
| `small_zero/min/max`、`pit_zero/min/max` | 电机绝对角，rad。相对零位展开后下限为负，上限为正。小轴同向，俯仰用 `pit_sign` 换算。 |
| `big_zero/min/max`、`big_ratio`、`big_period` | 电机角、关节传动比、反馈周期。连续读数的周期填零。多圈限位用 `big_limits_unwrapped`。仅在已确认无机械限制时使用 `big_unlimited`，连续扫描还需 `allow_continuous`。 |
| `pid_big_follow`、`pid_big_hold` | 随动和断联保持的外环。闭环保持平台惯性角，两个外环共用减速和力矩方向保护。 |
| `j_pit/j_yaw/j_big`、`yaw_k/big_k`、`pit_lc/pit_theta` | PID 惯量与关节速度前馈，俯仰重力系数和偏角。重力项只加一次。大轴限速后差分的加速度上限为 200 rad/s²，仍需实机核对。 |
| `mbc.*` | 在构造时分轴选择模型控制和 ESO。角度、速度、加速度、力矩单位依次为 rad、rad/s、rad/s²、N·m。惯量单位为 kg·m²，大轴折算至电机指令侧。 |
| `pit_max_torque`、`big_max_torque` | 分别与两台 DM 驱动的 `t_max` 一致。抽象 Motor 接口不暴露量程，使用下方配置检查。控制器按两者中较小的上限输出，GM6020 不超过 2.223 N·m。 |

[模型校验](AutoSynergeticGimbalMbc.hpp) 仅检查实际使用的参数。ESO 带宽满足 `0 ≤ wo < 120`。小轴模型或俯仰耦合要求 `j_yaw0 > hypot(j_yaw_c2,j_yaw_s2)`。非零 `pit_yaw_acc` 还要求偏航摩擦参数有效，即使小轴使用 PID。大轴和头部都用保护后的指令更新 ESO。可从 `Output::mbc_terms` 读取模型前馈、反馈和扰动补偿，俯仰前馈包含重力。力矩为软件请求值。

## 板内输入与输出

默认订阅 `gimbal_cmd`、`dmimu_euler`、`dmimu_gyro`、`dmimu2_euler` 和 `dmimu2_gyro`。哨兵将头部陀螺仪设为 `gimbal_gyro`，并使用 `dr16_data` 授权。保持 CMD 为 `CMD_OP_CTRL`。两种控制器共用头部 ZYX 欧拉角速度。俯仰余弦下限为 0.2，横滚来自 IMU。

`AutoSynergetic::TargetEuler` 与 Aimer 的 `host/target_euler` 具有相同布局。九个 float 共 36 字节，字节偏移在 [Kinematics](AutoSynergeticGimbalKinematics.hpp) 中静态检查。

| 单位 / Unit | Roll | Pitch | Yaw |
| --- | --- | --- | --- |
| rad | `rol` | `pit` | `yaw` |
| rad/s | `rol_dot` | `pit_dot` | `yaw_dot` |
| rad/s² | `rol_ddot` | `pit_ddot` | `yaw_ddot` |

按 FLU 原样接收，左转为正、抬头为负。三个横滚字段保留但不用于控制。禁止按 `CMD::GimbalCMD` 的字段顺序解释。开启自动控制还需要正超时、合法的巡逻参数和保持环、有效的 DR16 和自动话题。固件不提供跨设备下行或模拟发布器。

```cpp
// Thread context. All metadata belongs to this exact sample.
AutoSynergetic::RxMeta meta{rx_us, epoch, seq, valid, has_target};
bool accepted = gimbal.SubmitAuto(target, meta);
```

- 单一线程调用 `SubmitAuto`。它通过板内 `synergetic_auto_cmd` 同步发布九个字段，并把独立状态与本次发布匹配。裸发、重入或仅有旧状态都不能刷新有效帧。禁止从中断调用。
- `rx_us` 使用下位机首次接收时间，重发保留原值。序号允许回绕。同一会话只接受向前推进的序号，切换前调用 `ResetAutoSession(epoch)`。本地生成的序号无法识别上游重放。
- 目标状态未知时令 `valid=false`。有目标时全零仍为合法目标。明确无目标时令 `valid=true, has_target=false`。不能从全零或发射许可推断目标状态。实机目标状态来源尚待通信端提供。
- 闭环发布 `yawmotor_angle` 和 `pitchmotor_angle`，依次为平台单圈关节角和零。每拍发布 `synergetic_status`，包含请求、实际行为、帧龄、会话、许可、力矩和故障。新旧模块的同名 Topic 类型不同。

## 授权、停机和故障

| 操作或输入 | 云台和底盘 |
| --- | --- |
| 左 TOP 或遥控断联 | 放松三轴并撤销底盘许可。重连首帧只记录档位。 |
| 右 TOP，左 TOP → MID | 新鲜回中帧确认手动使能。三台电机均有本次使能后的就绪反馈，且三轴下发成功后才允许底盘跟随。左 BOT 取消许可。 |
| 右 TOP → MID/BOT | 只有拨杆前已完整收到有效帧时才可能授权。目标有效时跟踪，明确无目标时左 MID 由手动杆量控制，左 BOT 巡逻。两种回退均继续检查自动超时。 |
| 自动授权后超时 | 使能中取消运行，闭环时保持三轴惯性角并撤销底盘许可。恢复发帧不自动恢复控制。 |
| 断联后右 TOP 并回中 | 新遥控帧确认接管。恢复底盘还需右 TOP 下单独完成左 TOP → MID 的放松与重新使能。 |

`rejected` 记录最近被拒绝的输入，`reason` 记录控制权判定，`fault` 锁存首个故障。`CONFIG` 表示标定或参数不合法，禁止降级。放松只清故障码，原配置重试仍会拒绝使能。`ENABLE_TIMEOUT` 的边界是 100 ms，控制周期须大于零且不超过 10 ms。命令和遥控帧龄上限为 100 ms，IMU 与电机为 50 ms。反馈、温度、行程、丢圈和非有限输出均受 [Guard](AutoSynergeticGimbalGuard.hpp) 检查，丢圈后须重新建立可信基准。

## English integration notes

Use one gimbal per firmware image. The constructor receives CMD, pitch motor, small yaw motor, big yaw motor and settings. Verify IMU directions, encoder reference positions, travel, ratio, wrap and both DM torque limits before enabling calibration. The supplied profile keeps calibration, automatic control and all model axes disabled. An invalid selected axis latches CONFIG for all motors. Releasing clears the code. Correcting the settings requires a fresh instance.

The three mask bits select pitch, small yaw and big yaw, in that order. A zero bit selects PID. Model axes use an ESO with the protected software request after successful dispatch. Both paths use ZYX feedback. Big yaw follows the head offset or holds the platform heading. The status reports the selected mask, rejected input, authorization reason, latched fault, chassis permission and model terms.

The table above defines the exact 36-byte FLU payload. Left yaw is positive and upward pitch is negative. Roll fields are reserved. Keep CMD in operator mode. Use one thread to submit the payload and matching local metadata together. A valid zero target tracks. Explicit no-target samples retain automatic authorization and select manual motion in left MID or patrol in left BOT. Unknown state cannot refresh the stream. Receiver time is local and sequence numbers advance modulo 2³². Reset the session before changing the epoch. The transport and target-state producer are outside this module.

Left TOP and remote loss release all axes. An automatic timeout cancels arming or holds all three inertial angles while active. A centered new RC sample with right TOP is required for takeover. To restore chassis follow, keep right TOP and perform a separate left TOP to MID transition. The motor handshake must complete in less than 100 ms. Use the per-tick status for diagnostics.

## 验证 / Verification

在含有锁定模块的 helm 工程根目录执行。Run from the helm BSP root with pinned dependencies, Bash, GCC 13 or later and Python with PyYAML.

```bash
M=Modules/xiaoshuaijie/AutoSynergeticGimbal
bash "$M/tests/run.sh"
python3 "$M/tests/check_sentry.py"
```

`tests/run.sh` compiles a standalone constructor probe, runs float and double control tests, and compares eight isolated LibXR event traces in `build/host_tests/auto_synergetic`. CI restores the exact revisions in [dependencies.lock](.github/dependencies.lock). The test-only mirrors contain the pinned CMD, DR16 and EventBinder sources. See [NOTICE](NOTICE) and [LICENSE](LICENSE).

使用 XRobot 分别生成 `User/sentry.yaml` 与 `User/sentry_auto.yaml`，每次生成后立即构建并归档。生成会改变当前产品选择，建议使用独立目录。Use separate BSP copies for generation and linking. Pass both generated headers to the optional profile check with `--sentry` and `--sentry-auto`. No host test establishes physical calibration or live communication.
