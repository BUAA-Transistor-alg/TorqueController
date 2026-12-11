#ifndef TCS_ROBOT_CONTROLLER_H
#define TCS_ROBOT_CONTROLLER_H

#include <vector>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include "tcs/communication/Communications.hpp"
#include "tcs/mpc/mcu_mpc_controller.h"

namespace tcs {

// ============================================================================
// RobotController — 一体化控制封装
//
// 内部完成：
//   - 通信接口建立（RobotCommunication：MCU + IMU 串口 + 融合滤波器）
//   - yaw MPC 控制封装建立（McuMpcController，含 YawMpcController 与
//     后台发送线程，周期由构造参数 mpc_loop_period 指定）
//
// 外部用法：实例化一个 RobotController 即可完全控制——
//   - getState()：统一获取一个按来源分组的结构体（mcu / imu 原始数据、
//     FusionFilter 输出、mpc 状态；mpc 额外含最新一次运算的目标位置序列
//     ref_sequence（N 个）与预测位置序列 pred_sequence（N 个，不含当前））
//   - set()：直通 McuMpcController::set（设置发送参数 + mpc 目标）
// ============================================================================
class RobotController {
public:
    // ── 按来源分组的数据结构 ──

    // MCU 原始数据（经 McuDataPreprocessor 预处理）
    struct McuData {
        bool   valid = false;
        float  bullet_velocity = 0.0f;
        float  pitch_angle = 0.0f;          // 已标定（imu_euler_pitch 语义）
        double yaw_angle = 0.0;             // 多圈连续
        float  yaw_omega = 0.0f;
        float  chassis_imu_yaw = 0.0f;
        float  chassis_imu_omega = 0.0f;
        uint8_t mark = 0, color = 0, auto_aim_switch = 0, yaw_temperature = 0;
        uint8_t fold = 0;                  // 0 表示云台折叠，1 表示云台升起；数据有效性由 valid 表示
        std::optional<McuReceiveSample> diagnostic_sample;
    };

    // IMU 安装补偿数据；diagnostic_sample 同时保存原始接收包。
    struct ImuData {
        bool   valid = false;
        float  gx = 0.0f, gy = 0.0f, gz = 0.0f;
        float  ax = 0.0f, ay = 0.0f, az = 0.0f;
        double euler_yaw = 0.0, euler_pitch = 0.0, euler_roll = 0.0;
        uint32_t dt_one_tenth_ms = 0;
        std::optional<ImuReceiveSample> diagnostic_sample;
    };

    // FusionFilter 输出（YawChassisFusion::Output）
    struct FusedData {
        bool   valid = false;
        double yaw_pos = 0.0;           // yaw 关节解卷绕位置（多圈）
        double yaw_rate = 0.0;          // yaw 关节速度（高频）
        double chassis_yaw = 0.0;       // 底盘 world 系 yaw（解卷绕）
        double chassis_pitch = 0.0;
        double chassis_roll = 0.0;
        double imu_yaw_unwrapped = 0.0;
    };

    // 严格反解数据包（独立输出，非 FusedData 子包）：
    // 所有角度 wrap 到 (-π, π]；始终有效，缺失数据以 0 参与；
    // 保证 R_imu = R_chassis·Rz(yaw_pos)·Rx(pitch_angle) 恒成立
    struct StrictPose {
        double imu_euler_yaw = 0.0, imu_euler_pitch = 0.0, imu_euler_roll = 0.0;
        double yaw_pos = 0.0;       // 反解所用的 yaw_pos（wrap 后）
        double pitch_angle = 0.0;   // 反解所用的 pitch_angle（wrap 后）
        double chassis_yaw = 0.0;   // 严格反解结果（wrap 后）
        double chassis_pitch = 0.0;
        double chassis_roll = 0.0;
    };

    // MPC 状态
    struct MpcData {
        /// 与本次 MPC 结果对应的参考来源和实际控制周期编号。
        ControlStamp stamp;
        double yaw_target_angle = 0.0;      // 最新预测位置
        double yaw_target_velocity = 0.0;   // 最新预测速度
        double yaw_torque = 0.0;            // 最新控制力矩
        double delayed_target = 0.0;        // 当前参考（延迟 dt*N 步的目标）
        double integral = 0.0;              // 当前积分值（积分补偿累积量）
        double loop_fps = 0.0;              // McuMpcController 后台 loop 真实帧率（帧/秒）
        uint64_t ticks_since_set = 0;       // 距上一次 mcu_mpc_.set() 已过去的后台 loop 次数（loop 每循环一次 +1）
        std::vector<double> ref_sequence;   // 最新一次运算的目标位置序列（N 个）
        std::vector<double> pred_sequence;  // 最新一次运算的预测位置序列（N 个，不含当前）
    };

    // 统一状态：按来源分组
    struct State {
        McuData  mcu;
        ImuData  imu;
        FusedData fused;
        MpcData  mpc;
        StrictPose strict;   // 严格反解数据包（独立）
    };

    // 控制模式：单目标（默认）/ 序列
    // 构造时选定模式后，调用另一种模式的 set 接口会抛出 std::runtime_error
    enum class Mode { SINGLE = 0, SEQUENCE = 1 };

    // 建立通信 + MPC 控制封装（dt_control 控制周期、N 预测步数、MPC 参数；
    // integral_gain：yaw 力矩积分补偿比例系数（必须传参）；
    // mpc_loop_period：McuMpcController 后台 loop 周期（秒，必须传参，无默认值）；
    // mcu_linear_params：MCU 数据线性映射标定参数（默认构造为当前标定值）；
    // sequence_mode=true 选择序列模式；
    // smooth_eps：位置跟踪误差平滑绝对值常数 a（代价 = Q*sqrt(err²+a)，默认 1e-6）
    // feedback_delay_s：融合反馈整体滞后的估计秒数，默认 0 关闭恒速外推
    // velocity_residual_scale：角速度残差系数，默认 0 关闭，代价权重为该系数的平方
    // imu_mount_flip：IMU 是否绕 Y 轴旋转 180° 反装，默认 false = 标准安装；
    //   true 时对 IMU 数据做安装补偿（gx/gz、ax/az 取反，euler_roll 加 π），
    //   融合/IMU/诊断数据均为补偿后的坐标系。该开关为运行时参数，无需重新编译。
    // pitch_limit：processSend 线性映射后的 pitch_target_angle 输出限幅参数
    //   （McuDataPreprocessor::PitchLimitParams；默认不启用，默认范围 -1.1 ~ 0）。
    RobotController(double dt_control, int N,
                    double J, double tau_c, double b, double tau_d,
                    double max_torque, double max_torque_rate,
                    double Q, double R, double Rd, int max_iter,
                    double integral_gain,
                    double mpc_loop_period,
                    const McuDataPreprocessor::LinearParams& mcu_linear_params,
                    bool sequence_mode = false,
                    double smooth_eps = 1e-6,
                    double feedback_delay_s = 0.0,
                    double velocity_residual_scale = 0.0,
                    bool imu_mount_flip = false,
                    const McuDataPreprocessor::PitchLimitParams& pitch_limit =
                        McuDataPreprocessor::PitchLimitParams{});
    ~RobotController();

    // 统一获取：mcu/imu 原始 + 融合输出 + mpc 状态（含参考/预测序列与积分值）
    State getState();

    /// 开启或关闭单 yaw 的逐周期调试记录，默认关闭；保留尚未取出的记录。
    void setControlRecordingEnabled(bool enabled);

    /// 取出当前全部控制调试记录及溢出数量，内部队列随之清空；不改变 getState()。
    ControlRecordBatch takeControlRecords();

    /// 原始 MCU 诊断采集独立于融合与 MPC。
    void setMcuRecordingEnabled(bool enabled);
    McuReceiveBatch takeMcuRecords();

    /// IMU 诊断采集保留逐包原始数据和安装补偿数据。
    void setImuRecordingEnabled(bool enabled);
    ImuReceiveBatch takeImuRecords();

    /// 设置单目标参考及积分补偿开关；后台线程按 mpc_loop_period 求解并发送。
    /// frame_id、plan_id 必须同时提供或同时省略；编号与本次参考共同保存。
    /// 序列模式下调用本接口抛出 std::runtime_error。
    void set(bool auto_aim_enable, bool yaw_torque_only_mode, double target_yaw,
             double pitch_target_angle, bool fire, bool integral_enable,
             std::optional<std::uint64_t> frame_id = std::nullopt,
             std::optional<std::uint64_t> plan_id = std::nullopt);

    /// 设置参考序列及积分补偿开关，转发到 McuMpcController。
    /// frame_id、plan_id 必须同时提供或同时省略；编号与本次序列共同保存。
    /// 单目标模式下调用本接口抛出 std::runtime_error。
    void set(bool auto_aim_enable, bool yaw_torque_only_mode,
             const std::vector<double>& target_yaw_seq,
             const std::vector<double>& pitch_seq,
             const std::vector<bool>& fire_seq,
             bool integral_enable,
             std::optional<std::uint64_t> frame_id = std::nullopt,
             std::optional<std::uint64_t> plan_id = std::nullopt);

    Mode mode() const { return sequence_mode_ ? Mode::SEQUENCE : Mode::SINGLE; }

private:
    bool sequence_mode_ = false;
    RobotCommunication comm_;
    McuMpcController   mcu_mpc_;
};


} // namespace tcs
#endif // TCS_ROBOT_CONTROLLER_H
