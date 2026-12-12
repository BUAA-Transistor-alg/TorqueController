#include "tcs/mpc/yaw_mpc_controller.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace tcs {

YawMpcController::YawMpcController(RobotCommunication* comm, double dt_control, int N,
    double max_torque, double max_torque_rate, double Q, double R, double Rd, int max_iter,
    double integral_gain, double smooth_eps, const MPCController::Parameters& parameters)
    : comm_(comm), dt_(dt_control), N_(N),
      mpc_(dt_control, N, max_torque, max_torque_rate, Q, R, Rd, max_iter,
           smooth_eps, integral_gain, parameters) {}

// 单目标模式维护最近 N 个目标，预测窗口依次使用这些历史目标。
YawMpcController::Result YawMpcController::step(double target_yaw, bool integral_enable) {
    target_buf_.push_back(target_yaw);
    while (target_buf_.size() > static_cast<std::size_t>(N_)) target_buf_.pop_front();
    return solve(integral_enable);
}

YawMpcController::Result YawMpcController::step(const std::vector<double>& target_buf, bool integral_enable) {
    if (target_buf.empty()) throw std::invalid_argument("头部目标序列不能为空");
    target_buf_.assign(target_buf.begin(), target_buf.begin()+std::min(target_buf.size(), static_cast<std::size_t>(N_)));
    while (target_buf_.size() < static_cast<std::size_t>(N_)) target_buf_.push_back(target_buf_.back());
    return solve(integral_enable);
}

std::vector<double> YawMpcController::jointReference(
    const std::vector<double>& world_reference, const YawChassisFusion::McuPoseAtImu& chassis_reference,
    std::chrono::steady_clock::time_point control_time,
    double chassis_rate, double measured_yaw, double dt, double chassis_acceleration) {
    if (control_time < chassis_reference.imu_sampled_at || !std::isfinite(chassis_rate) ||
        !std::isfinite(measured_yaw) || !std::isfinite(dt) || dt <= 0 ||
        !std::isfinite(chassis_reference.chassis_yaw) || !std::isfinite(chassis_acceleration))
        throw std::invalid_argument("头部参考转换需要有效底盘参考、时间、角速度和控制周期");
    const double age = std::chrono::duration<double>(control_time-chassis_reference.imu_sampled_at).count();
    const double chassis_yaw = chassis_reference.chassis_yaw +
        chassis_rate*age-.5*chassis_acceleration*age*age;
    std::vector<double> reference;
    reference.reserve(world_reference.size());
    double previous = measured_yaw;
    for (std::size_t i = 0; i < world_reference.size(); ++i) {
        if (!std::isfinite(world_reference[i])) throw std::invalid_argument("世界参考角必须有限");
        const double time = (i+1)*dt;
        const double head_target = world_reference[i]-chassis_yaw -
            time*chassis_rate-.5*chassis_acceleration*time*time;
        previous += std::remainder(head_target-previous, 2*M_PI);
        reference.push_back(previous);
    }
    return reference;
}

YawMpcController::Result YawMpcController::solve(bool integral_enable) {
    Result result;
    if (!comm_) return result;
    const auto motor = comm_->getFused();
    const auto imu = comm_->getStrictPose();
    if (!motor.valid || !imu.imu_valid || !imu.mcu_at_imu) return result;
    const auto now = std::chrono::steady_clock::now();
    const auto state = mpc_.observe(motor, imu, now, integral_enable);

    // 角速度与机械状态使用同一 MCU 底盘测量，航向采用其低频修正参考。
    const double chassis_rate = motor.chassis_imu_omega + state.chassis_acceleration *
        std::chrono::duration<double>(now-motor.received_at).count();
    // 历史目标未填满预测窗口时，延续最近目标补足未来参考。
    std::vector<double> world_reference(target_buf_.begin(), target_buf_.end());
    while (world_reference.size() < static_cast<std::size_t>(N_)) world_reference.push_back(world_reference.back());
    auto reference = jointReference(world_reference,
        *imu.mcu_at_imu, now, chassis_rate, state.motion[2], dt_, state.chassis_acceleration);
    const auto prediction = actuation_enabled_ ? mpc_.step(state, reference) : mpc_.zeroCommand(state);
    result.valid = true;
    result.yaw_torque = prediction.torque;
    result.yaw_target_angle = prediction.next[0];
    result.yaw_target_velocity = prediction.next[1];
    result.pitch_correction = imu.pitch_correction;
    result.delayed_target = target_buf_.front();
    result.ref_sequence = std::move(reference);
    result.pred_sequence = prediction.head_prediction;
    integral_ = -state.disturbance;
    return result;
}

} // namespace tcs
