#include "tcs/mpc/yaw_mpc_controller.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace tcs {

YawMpcController::YawMpcController(RobotCommunication* comm, double dt_control, int N,
                                   double J, double tau_c, double b, double tau_d,
                                   double max_torque, double max_torque_rate,
                                   double Q, double R, double Rd, int max_iter,
                                   double integral_gain, double smooth_eps,
                                   double velocity_residual_scale
#if IS_INFANTRY_2
                                   , const TwoInertiaParams& two_inertia
#endif
                                   )
    : comm_(comm), dt_(dt_control), N_(N), integral_gain_(integral_gain),
#if IS_INFANTRY_2
      two_inertia_(dt_control,N,max_torque,max_torque_rate,Q,R,Rd,max_iter,smooth_eps,integral_gain,two_inertia)
#else
      // MPC 内部按最多 1ms 和摩擦稳定条件细分，预测点间隔仍为 dt_control。
      mpc_(dt_control, dt_control, J, tau_c, b, tau_d,
           max_torque, max_torque_rate, N, Q, R, Rd, max_iter, smooth_eps,
           velocity_residual_scale)
#endif
{
#if IS_INFANTRY_2
    (void)J; (void)tau_c; (void)b; (void)tau_d; (void)velocity_residual_scale;
#endif
}

// 单目标 step：目标延迟缓冲（最多 N 个，延迟 dt*N）后求解
YawMpcController::Result YawMpcController::step(double target_yaw, bool integral_enable) {
    target_buf_.push_back(target_yaw);
    while (target_buf_.size() > static_cast<size_t>(N_)) target_buf_.pop_front();
    return solve(integral_enable);
}

// 整序列 step：直接用传入序列替换自身 target_buf_
// （取前 N_ 个；不足 N_ 个时用最后一个值填充到 N_ 个），后续处理相同
YawMpcController::Result YawMpcController::step(const std::vector<double>& target_buf,
                                               bool integral_enable) {
    target_buf_.clear();
    size_t n = target_buf.size();
    double last_val = (n > 0) ? target_buf.back() : 0.0;
    size_t count = std::min<size_t>(n, static_cast<size_t>(N_));
    for (size_t i = 0; i < count; ++i) target_buf_.push_back(target_buf[i]);
    while (target_buf_.size() < static_cast<size_t>(N_)) target_buf_.push_back(last_val);
    return solve(integral_enable);
}

std::vector<double> YawMpcController::jointReference(
    const std::vector<double>& world_reference, const YawChassisFusion::StrictPose& pose,
    double chassis_rate, double measured_yaw, double dt, double chassis_acceleration) {
    if (!pose.mcu_at_imu || !std::isfinite(chassis_rate) || !std::isfinite(measured_yaw) ||
        !std::isfinite(dt) || dt <= 0 || !std::isfinite(pose.chassis_yaw) || !std::isfinite(chassis_acceleration))
        throw std::invalid_argument("头部参考转换需要有效姿态、角速度和控制周期");
#if !IS_INFANTRY_2
    if (!std::isfinite(pose.yaw_correction))
        throw std::invalid_argument("编码器参考转换需要有限关节修正");
#endif
    std::vector<double> reference;
    reference.reserve(world_reference.size());
    double previous = measured_yaw;
    for (std::size_t i = 0; i < world_reference.size(); ++i) {
        if (!std::isfinite(world_reference[i])) throw std::invalid_argument("世界参考角必须有限");
        const double head_target = world_reference[i] - pose.chassis_yaw -
            (i + 1) * dt * chassis_rate
#if !IS_INFANTRY_2
            - pose.yaw_correction
#else
            - .5*chassis_acceleration*std::pow((i+1)*dt,2)
#endif
            ;
        previous += std::remainder(head_target - previous, 2 * M_PI);
        reference.push_back(previous);
    }
    return reference;
}

// 公共求解：读取姿态参考与编码器反馈，构造参考序列并求解 MPC。
YawMpcController::Result YawMpcController::solve(bool integral_enable) {
    Result r;
    if (!comm_) return r;

#if IS_INFANTRY_2
    const auto motor=comm_->getMCU();
    const auto imu=comm_->getIMU();
    if (!motor.valid || !imu.imu_valid || !imu.mcu_at_imu) return r;
    const auto now=std::chrono::steady_clock::now();
    const auto state=two_inertia_.observe(motor,imu,now,integral_enable);
    auto pose=imu;
    const double chassis_rate=motor.chassis_imu_omega+state.chassis_acceleration*
        std::chrono::duration<double>(now-motor.received_at).count();
    const double age=std::chrono::duration<double>(now-imu.imu_received_at).count();
    pose.chassis_yaw+=chassis_rate*age-.5*state.chassis_acceleration*age*age;
    auto reference=jointReference(std::vector<double>(target_buf_.begin(),target_buf_.end()),
        pose,chassis_rate,state.motion[2]+state.heading_bias,dt_,state.chassis_acceleration);
    for (auto& value:reference) value-=state.heading_bias;
    const auto result=actuation_enabled_?two_inertia_.step(state,reference):two_inertia_.zeroCommand(state);
    r.valid=true;
    r.yaw_torque=result.torque;
    r.yaw_target_angle=result.next[0];
    r.yaw_target_velocity=result.next[1];
    r.pitch_correction=imu.pitch_correction;
    r.delayed_target=target_buf_.front();
    r.ref_sequence=std::move(reference);
    r.pred_sequence=result.head_prediction;
    integral_=-state.disturbance;
    return r;
#else

    // ---- 1. 读取融合状态 ----
    auto fused = comm_->getFused();
    if (!fused.valid) return r;   // 融合未就绪

    double chassis_imu_omega = 0.0;
    {
        auto data = comm_->getLatestData();
        if (data.mcu_valid) chassis_imu_omega = data.mcu_packet.chassis_imu_omega;
    }

    const double theta = fused.yaw_pos;
    const double omega = fused.yaw_rate;
    const double chassis_yaw = fused.imu_yaw_unwrapped - theta;

    r.delayed_target = target_buf_.front();

    // ---- 2. 世界目标转换为关节参考序列 ----
    std::vector<double> ref;
    ref.reserve(N_);
    for (size_t i = 0; i < target_buf_.size(); ++i) {
        ref.push_back(target_buf_[i] -
                      (chassis_yaw + (i + 1) * dt_ * chassis_imu_omega));
    }
    while (ref.size() < static_cast<size_t>(N_)) ref.push_back(ref.back());

    // ---- 3. MPC 求解（返回发送所需值 + 参考/预测序列，不发送）----
    auto mres = mpc_.step(theta, omega, ref);
    r.yaw_target_angle    = mres.theta;
    r.yaw_target_velocity = mres.omega;
    r.yaw_torque          = mres.torque;
    r.ref_sequence        = mpc_.lastRef();     // 本次参考（目标）序列（N 个）
    r.pred_sequence       = mpc_.lastPred();    // 本次预测位置序列（N 个，不含当前）

    // ---- 4. 积分补偿 ----
    // 上一步预测的第一步后位置（mres.theta）vs 这一步实际角度（theta）
    if (integral_enable) {
        // 第一次 step 无上一步预测，不计算积分增量
        if (has_prev_pred_) {
            integral_ += integral_gain_ * (prev_pred_pos_ - theta);
        }
        prev_pred_pos_ = mres.theta;
        has_prev_pred_ = true;
        // yaw_torque += 积分值后限位到最大力矩范围内再返回
        r.yaw_torque = std::clamp(mres.torque + integral_,
                                  -mpc_.maxTorque(), mpc_.maxTorque());
    } else {
        // 未启用：积分值清空为 0，yaw_torque 保持 MPC 结果
        integral_ = 0.0;
        prev_pred_pos_ = mres.theta;
        has_prev_pred_ = true;
    }

    return r;
#endif
}

} // namespace tcs
