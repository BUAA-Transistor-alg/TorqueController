#ifndef TCS_YAW_MPC_CONTROLLER_H
#define TCS_YAW_MPC_CONTROLLER_H

#include <deque>
#include <vector>
#include "tcs/communication/Communications.hpp"
#include "tcs/mpc/mpc_controller.h"

namespace tcs {

// ============================================================================
// YawMpcController — 实车 yaw 轴双惯量 MPC 封装（参考序列 + 求解，不发送）
//
// 每步读取 MCU 电机观测及 gyro，估计两侧机械状态、gyro 偏置和附加扰动力矩。
// 世界目标减去由底盘 IMU 与低频航向修正得到的底盘参考，并外推到预测时刻；
// 单目标模式维护 N 个历史目标，序列模式直接使用未来目标序列。
// integral_enable 开启附加慢速扰动力矩估计；该扰动参与模型预测。
// 返回头部预测序列和电机侧发送目标；发送成功的力矩与时间由上层回传。
// ============================================================================
class YawMpcController {
public:
    struct Result {
        bool valid = false;
        double yaw_target_angle = 0.0;    // 电机侧第一步预测角度，rad
        double yaw_target_velocity = 0.0; // 电机侧第一步预测角速度，rad/s
        double yaw_torque = 0.0;
        double delayed_target = 0.0;
        double pitch_correction = 0.0;
        std::vector<double> ref_sequence;  // 头部关节目标，N 个
        std::vector<double> pred_sequence; // 头部预测角度，N 个
    };

    // integral_gain：附加扰动力矩估计的过程噪声尺度。
    // smooth_eps：头部位置误差平滑常数，代价为 Q*sqrt(err²+smooth_eps)。
    YawMpcController(RobotCommunication* comm, double dt_control, int N,
                     double max_torque, double max_torque_rate,
                     double Q, double R, double Rd, int max_iter,
                     double integral_gain = 0.01, double smooth_eps = 1e-4,
                     const MPCController::Parameters& parameters = MPCController::defaultParameters());

    Result step(double target_yaw, bool integral_enable = false);
    Result step(const std::vector<double>& target_buf, bool integral_enable = false);
    double integral() const { return integral_; }
    void setActuationEnabled(bool enabled) { actuation_enabled_ = enabled; }
    void commandSent(double torque, std::chrono::steady_clock::time_point time) {
        mpc_.commandSent(torque, time);
    }

    // MCU 底盘参考从 IMU 时刻外推到控制时刻及预测时刻，关节角保持连续等效圈数。
    static std::vector<double> jointReference(const std::vector<double>& world_reference,
        const YawChassisFusion::McuPoseAtImu& chassis_reference,
        std::chrono::steady_clock::time_point control_time, double chassis_rate,
        double measured_yaw, double dt, double chassis_acceleration = 0.0);

private:
    Result solve(bool integral_enable);
    RobotCommunication* comm_;
    double dt_;
    int N_;
    MPCController mpc_;
    bool actuation_enabled_ = true;
    std::deque<double> target_buf_;
    double integral_ = 0.0; // 附加扰动补偿力矩
};

} // namespace tcs
#endif // TCS_YAW_MPC_CONTROLLER_H
