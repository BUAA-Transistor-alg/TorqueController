#ifndef TCS_YAW_MPC_CONTROLLER_H
#define TCS_YAW_MPC_CONTROLLER_H

#include <deque>
#include <vector>
#include "tcs/communication/Communications.hpp"
#include "tcs/mpc/mpc_controller.h"
#if IS_INFANTRY_2
#include "tcs/mpc/two_inertia_mpc.h"
#endif

namespace tcs {

// ============================================================================
// YawMpcController — 实车 yaw 轴 MPC 求解封装（参考序列 + 求解，不发送）
//
// - IS_INFANTRY_2：独立读取 MCU/IMU 观测并估计双侧状态，预测带输入延迟的弹性传动。
//   参考与跟踪预测采用头部关节坐标；发送角度、速度采用电机侧预测。
//   integral_enable 控制附加慢速扰动力矩估计，扰动参与预测，力矩统一受约束。
// - 其余编译配置采用单惯量模型与预测误差积分补偿。
// - 单目标模式维护 N 个历史目标，序列模式使用传入的未来目标。
// - 本类仅求解；实际发送由上层完成，并在双惯量分支回传提交的力矩与时间。
// ============================================================================
class YawMpcController {
public:
    struct Result {
#if IS_INFANTRY_2
        bool valid = false;
#endif
        double yaw_target_angle = 0.0;    // 预测位置 → 发送 yaw_target_angle (rad)
        double yaw_target_velocity = 0.0; // 预测速度 → 发送 yaw_target_velocity (rad/s)
        double yaw_torque = 0.0;          // 控制力矩 → 发送 yaw_torque (N·m)
        double delayed_target = 0.0;      // 当前参考（延迟 N 步的目标），供显示
        double pitch_correction = 0.0;    // 同一姿态快照的 pitch 修正，供发送编码器目标
        std::vector<double> ref_sequence;   // 本次参考（目标）序列（N 个）
        std::vector<double> pred_sequence;  // 跟踪预测；双惯量分支为头部位置（N 个）
    };

    // dt_control: 控制周期；模型内部积分按最多 1ms 和摩擦稳定条件细分。
    // N: 预测步数
    // integral_gain: 积分比例系数（默认 0.01）
    // smooth_eps: 位置跟踪误差平滑绝对值常数 a（代价 = Q*sqrt(err²+a)，默认 1e-6）
    // velocity_residual_scale: 角速度残差系数，代价权重为该系数的平方，0 关闭
    YawMpcController(RobotCommunication* comm, double dt_control, int N,
                     double J, double tau_c, double b, double tau_d,
                     double max_torque, double max_torque_rate,
                     double Q, double R, double Rd, int max_iter,
                     double integral_gain = 0.01,
                     double smooth_eps = 1e-6,
                     double velocity_residual_scale = 0.0
#if IS_INFANTRY_2
                     , const TwoInertiaParams& two_inertia = TwoInertiaParams{}
#endif
                     );

    // 每步读取状态并求解；integral_enable 在双惯量分支开启慢速扰动估计。
    Result step(double target_yaw, bool integral_enable = false);

    // 整序列 step：直接用传入的目标缓冲序列替换内部 target_buf_
    // （取前 N_ 个，不足用最后一个值填充到 N_ 个），后续处理与 step(target_yaw) 相同
    Result step(const std::vector<double>& target_buf, bool integral_enable = false);

    // 当前补偿力矩；双惯量分支为所估计附加扰动力矩的相反数。
    double integral() const { return integral_; }

#if IS_INFANTRY_2
    void setActuationEnabled(bool enabled) { actuation_enabled_=enabled; }
    void commandSent(double torque, std::chrono::steady_clock::time_point time) {
        two_inertia_.commandSent(torque,time);
    }
#endif

    // 将世界目标转换为头部关节参考，保持多圈连续。
    static std::vector<double> jointReference(const std::vector<double>& world_reference,
        const YawChassisFusion::StrictPose& pose, double chassis_rate,
        double measured_yaw, double dt, double chassis_acceleration = 0.0);

private:
    Result solve(bool integral_enable);   // 公共求解：读融合状态 + 参考序列 + MPC + 积分补偿

    RobotCommunication* comm_;
    double dt_;
    int    N_;
    double integral_gain_;        // 积分比例系数
#if IS_INFANTRY_2
    TwoInertiaMpcController two_inertia_;
    bool actuation_enabled_=true;
#else
    MPCController mpc_;
#endif
    std::deque<double> target_buf_;   // 延迟目标序列（最多 N 个，最旧在前）

    // 积分补偿状态
    double integral_ = 0.0;       // 积分值
    double prev_pred_pos_ = 0.0;  // 上一步预测的第一步后位置
    bool   has_prev_pred_ = false; // 是否已有上一步预测（第一次 step 不计算）
};


} // namespace tcs
#endif // TCS_YAW_MPC_CONTROLLER_H
