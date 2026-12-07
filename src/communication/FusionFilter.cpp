#include "tcs/communication/FusionFilter.h"

#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <Eigen/Geometry>
#include <cmath>
#include <chrono>
#include <algorithm>
#include <stdexcept>

namespace tcs {
namespace {

// 底盘参考局部 x/y/z 旋转的有效置信尺度，单位 rad；越小越信任该方向。
constexpr double kDegreesToRadians = M_PI / 180.0;
constexpr std::array<double, 3> kBasePoseSigma = {
    0.30 * kDegreesToRadians, 0.30 * kDegreesToRadians, 0.20 * kDegreesToRadians};

Eigen::Quaterniond rotation(double yaw, double pitch, double roll) {
    return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
           Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitX()) *
           Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitY());
}

struct JointPoseResidual {
    Eigen::Quaterniond target;
    double yaw;
    double pitch;

    template <typename T>
    bool operator()(const T* correction, T* residual) const {
        const T half_yaw = (T(yaw) + correction[0]) / T(2);
        const T half_pitch = (T(pitch) + correction[1]) / T(2);
        const T cy = cos(half_yaw), sy = sin(half_yaw);
        const T cp = cos(half_pitch), sp = sin(half_pitch);
        // Rz(yaw) Rx(pitch) 的逆四元数，Ceres 使用 wxyz 顺序。
        const T inverse_prediction[4] = {cy * cp, -cy * sp, -sy * sp, -sy * cp};
        const T observed[4] = {T(target.w()), T(target.x()), T(target.y()), T(target.z())};
        T difference[4];
        // R_base = R_head R_chain^T，残差表达在参考底盘坐标系中。
        ceres::QuaternionProduct(observed, inverse_prediction, difference);
        ceres::QuaternionToAngleAxis(difference, residual);
        for (int axis = 0; axis < 3; ++axis) residual[axis] /= T(kBasePoseSigma[axis]);
        return true;
    }
};

struct Mat3 { double m[3][3]; };

Mat3 eulerZXY(double yaw, double pitch, double roll) {
    double cy = std::cos(yaw), sy = std::sin(yaw);
    double cp = std::cos(pitch), sp = std::sin(pitch);
    double cr = std::cos(roll), sr = std::sin(roll);
    Mat3 R;
    R.m[0][0] = cy*cr - sy*sp*sr; R.m[0][1] = -sy*cp; R.m[0][2] = cy*sr + sy*sp*cr;
    R.m[1][0] = sy*cr + cy*sp*sr; R.m[1][1] = cy*cp; R.m[1][2] = sy*sr - cy*sp*cr;
    R.m[2][0] = -cp*sr; R.m[2][1] = sp; R.m[2][2] = cp*cr;
    return R;
}

Mat3 rotZ(double y) { return eulerZXY(y, 0, 0); }
Mat3 rotX(double p) { return eulerZXY(0, p, 0); }

Mat3 mul(const Mat3& A, const Mat3& B) {
    Mat3 R;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            R.m[i][j] = A.m[i][0]*B.m[0][j] + A.m[i][1]*B.m[1][j] + A.m[i][2]*B.m[2][j];
    return R;
}

Mat3 trans(const Mat3& A) {
    Mat3 R;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) R.m[i][j] = A.m[j][i];
    return R;
}

void matToEulerZXY(const Mat3& R, double& yaw, double& pitch, double& roll) {
    pitch = std::asin(std::clamp(R.m[2][1], -1.0, 1.0));
    if (std::fabs(std::cos(pitch)) > 1e-6) {
        yaw = std::atan2(-R.m[0][1], R.m[1][1]);
        roll = std::atan2(-R.m[2][0], R.m[2][2]);
    } else {
        roll = 0.0;
        yaw = std::atan2(R.m[1][0], R.m[0][0]);
    }
}
} // namespace

double YawChassisFusion::unwrapTo(double angle, double prev, double& corr) {
    double diff = angle + corr - prev;
    while (diff > M_PI) { corr -= 2.0 * M_PI; diff -= 2.0 * M_PI; }
    while (diff < -M_PI) { corr += 2.0 * M_PI; diff += 2.0 * M_PI; }
    return angle + corr;
}

void YawChassisFusion::reset() {
    std::lock_guard<std::mutex> lock(mtx_);
    mcu_primary_ = McuPrimaryState{};
}

YawChassisFusion::McuPrimaryOutput YawChassisFusion::mcuPrimaryOutput() const {
    std::lock_guard<std::mutex> lock(mtx_);
    return mcu_primary_.out_;
}

double YawChassisFusion::imuYawUnwrapped() const {
    std::lock_guard<std::mutex> lock(mtx_);
    return mcu_primary_.imu_yaw_unwrapped_;
}

YawChassisFusion::StrictPose YawChassisFusion::strictPose() const {
    std::unique_lock<std::mutex> lock(mtx_);
    const auto& state = mcu_primary_;
    StrictPose sp;
    sp.imu_valid = state.last_imu_t_ >= 0.0;
    sp.imu_received_at = state.last_imu_sampled_at_;
    sp.gx = state.last_gx_;
    sp.gy = state.last_gy_;
    sp.gz = state.last_gz_;
    sp.mcu_at_imu = state.mcu_at_imu_;
    const double yi = std::remainder(state.last_euler_yaw_, 2.0 * M_PI);
    const double pi = std::remainder(state.last_euler_pitch_, 2.0 * M_PI);
    const double ri = std::remainder(state.last_euler_roll_, 2.0 * M_PI);
    const double yp = state.have_yaw_angle_ ? std::remainder(state.yaw_pos_, 2.0 * M_PI) : 0.0;
    const double pa = std::remainder(state.pitch_joint_, 2.0 * M_PI);
    sp.imu_euler_yaw = yi;
    sp.imu_euler_pitch = pi;
    sp.imu_euler_roll = ri;
    sp.yaw_pos = yp;
    sp.pitch_angle = pa;
    if (sp.mcu_at_imu) {
        lock.unlock();
        return solveJointPose(sp, *sp.mcu_at_imu);
    }
    // 初始化期间提供直接反解结果；调用方根据 mcu_at_imu 判断联合姿态是否就绪。
    const Mat3 chassis = mul(eulerZXY(yi, pi, ri), trans(mul(rotZ(yp), rotX(pa))));
    matToEulerZXY(chassis, sp.chassis_yaw, sp.chassis_pitch, sp.chassis_roll);
    return sp;
}

double YawChassisFusion::StrictPose::worldYawReference() const {
    if (!mcu_at_imu) throw std::logic_error("世界 yaw 参考需要有效 MCU 姿态快照");
    return mcu_at_imu->yaw_pos + yaw_correction + chassis_yaw;
}

YawChassisFusion::StrictPose YawChassisFusion::solveJointPose(
    const StrictPose& pose, const McuPoseAtImu& reference) {
    const auto base = rotation(reference.chassis_yaw, reference.chassis_pitch, reference.chassis_roll);
    const auto head = rotation(pose.imu_euler_yaw, pose.imu_euler_pitch, pose.imu_euler_roll);
    const double yaw = std::remainder(reference.yaw_pos, 2 * M_PI);
    const double pitch = std::remainder(reference.pitch_angle, 2 * M_PI);
    const JointPoseResidual residual{(base.conjugate() * head).normalized(), yaw, pitch};
    double correction[2] = {0, 0};
    ceres::Problem problem;
    problem.AddResidualBlock(
        new ceres::AutoDiffCostFunction<JointPoseResidual, 3, 2>(new JointPoseResidual(residual)),
        nullptr, correction);
    // 编码器附近求解等效关节角，最小化加权底盘修正。
    for (int axis = 0; axis < 2; ++axis) {
        problem.SetParameterLowerBound(correction, axis, -M_PI);
        problem.SetParameterUpperBound(correction, axis, M_PI);
    }
    ceres::Solver::Options options;
    options.max_num_iterations = 30;
    options.linear_solver_type = ceres::DENSE_QR;
    options.function_tolerance = 0;
    options.gradient_tolerance = 1e-12;
    options.parameter_tolerance = 1e-14;
    options.num_threads = 1;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    if (!summary.IsSolutionUsable())
        throw std::runtime_error("Ceres 关节姿态求解失败: " + summary.BriefReport());
    StrictPose result = pose;
    result.yaw_correction = std::remainder(correction[0], 2 * M_PI);
    result.pitch_correction = std::remainder(correction[1], 2 * M_PI);
    result.yaw_pos = std::remainder(yaw + result.yaw_correction, 2 * M_PI);
    result.pitch_angle = std::remainder(pitch + result.pitch_correction, 2 * M_PI);
    const auto chain = rotation(result.yaw_pos, result.pitch_angle, 0);
    const Eigen::Quaterniond adjusted_base_quaternion = (head * chain.conjugate()).normalized();
    const Eigen::Matrix3d adjusted_base = adjusted_base_quaternion.toRotationMatrix();
    Mat3 adjusted;
    for (int row = 0; row < 3; ++row)
        for (int column = 0; column < 3; ++column) adjusted.m[row][column] = adjusted_base(row, column);
    matToEulerZXY(adjusted, result.chassis_yaw, result.chassis_pitch, result.chassis_roll);
    double weighted_residual[3];
    residual(correction, weighted_residual);
    for (int axis = 0; axis < 3; ++axis)
        result.base_correction[axis] = weighted_residual[axis] * kBasePoseSigma[axis];
    const Eigen::Quaterniond closure_error =
        ((adjusted_base_quaternion * chain).conjugate() * head).normalized();
    const double closure_quaternion[4] = {
        closure_error.w(), closure_error.x(), closure_error.y(), closure_error.z()};
    ceres::QuaternionToAngleAxis(closure_quaternion, result.rotation_residual.data());
    return result;
}

void YawChassisFusion::reanchorImuYaw() {
    std::lock_guard<std::mutex> lock(mtx_);
    auto& state = mcu_primary_;
    if (!state.have_yaw_angle_) return;
    state.imu_yaw_unwrapped_ = state.yaw_pos_ +
        std::remainder(state.imu_yaw_unwrapped_ - state.yaw_pos_, 2.0 * M_PI);
    state.imu_yaw_corr_ = state.imu_yaw_unwrapped_ - state.last_euler_yaw_;
}

void YawChassisFusion::onImu(double euler_yaw, double euler_pitch, double euler_roll,
                             double gx, double gy, double gz,
                             std::chrono::steady_clock::time_point sampled_at) {
    std::lock_guard<std::mutex> lock(mtx_);
    auto& state = mcu_primary_;
    const double now = std::chrono::duration<double>(sampled_at.time_since_epoch()).count();
    const bool have_imu = state.last_imu_t_ >= 0.0;
    if (have_imu && now <= state.last_imu_t_)
        throw std::invalid_argument("IMU 修正采样时间必须严格递增");
    const double dt = have_imu ? now - state.last_imu_t_ : 0.0;
    state.last_euler_yaw_ = euler_yaw;
    state.last_euler_pitch_ = euler_pitch;
    state.last_euler_roll_ = euler_roll;
    state.last_gx_ = gx;
    state.last_gy_ = gy;
    state.last_gz_ = gz;
    state.last_imu_sampled_at_ = sampled_at;
    if (!have_imu) {
        state.imu_yaw_unwrapped_ = euler_yaw;
        state.imu_yaw_corr_ = 0.0;
    } else {
        state.imu_yaw_unwrapped_ = unwrapTo(euler_yaw, state.imu_yaw_unwrapped_, state.imu_yaw_corr_);
    }
    state.last_imu_t_ = now;
    if (!state.have_yaw_angle_) return;
    // 将 MCU 参考外推到 IMU 采样时刻。
    const double age = now - state.last_mcu_t_;
    const double joint_yaw = state.yaw_angle_last_ + state.yaw_omega_last_ * age;
    const double base_yaw = state.chassis_imu_yaw_unw_ + state.chassis_imu_omega_ * age;
    const Mat3 head = eulerZXY(euler_yaw, euler_pitch, euler_roll);
    const Mat3 chain = mul(rotZ(joint_yaw), rotX(state.pitch_joint_));
    const Mat3 observed = mul(head, trans(chain));
    double yaw_c, pitch_c, roll_c;
    matToEulerZXY(observed, yaw_c, pitch_c, roll_c);
    const double bias_target = std::remainder(yaw_c - base_yaw, 2.0 * M_PI);
    if (!state.bias_init_) {
        state.bias_ = bias_target;
        state.chassis_pitch_ = pitch_c;
        state.chassis_roll_ = roll_c;
        state.bias_init_ = true;
    } else {
        const double alpha = -std::expm1(-2.0 * M_PI * IMU_CORRECTION_CUTOFF_HZ * dt);
        state.bias_ += alpha * std::remainder(bias_target - state.bias_, 2.0 * M_PI);
        state.chassis_pitch_ += alpha * std::remainder(pitch_c - state.chassis_pitch_, 2.0 * M_PI);
        state.chassis_roll_ += alpha * std::remainder(roll_c - state.chassis_roll_, 2.0 * M_PI);
    }
    state.mcu_at_imu_ = McuPoseAtImu{
        sampled_at, state.last_mcu_sampled_at_, joint_yaw, state.pitch_joint_,
        base_yaw + state.bias_, state.chassis_pitch_, state.chassis_roll_};
}

void YawChassisFusion::onMcuOnTime(double yaw_angle, double yaw_omega, double pitch_angle,
                                   double chassis_imu_yaw, double chassis_imu_omega,
                                   std::chrono::steady_clock::time_point sampled_at) {
    std::lock_guard<std::mutex> lock(mtx_);
    auto& state = mcu_primary_;
    const double now = std::chrono::duration<double>(sampled_at.time_since_epoch()).count();
    const bool first_mcu = !state.have_yaw_angle_;
    if (!first_mcu && now <= state.last_mcu_t_)
        throw std::invalid_argument("MCU 采样时间必须严格递增");
    if (first_mcu) {
        state.chassis_imu_yaw_unw_ = chassis_imu_yaw;
    } else {
        state.chassis_imu_yaw_unw_ = unwrapTo(chassis_imu_yaw,
            state.chassis_imu_yaw_unw_, state.chassis_imu_yaw_corr_);
    }
    state.have_yaw_angle_ = true;
    state.last_mcu_t_ = now;
    state.last_mcu_sampled_at_ = sampled_at;
    state.pitch_joint_ = pitch_angle;
    state.chassis_imu_omega_ = chassis_imu_omega;
    state.yaw_angle_last_ = yaw_angle;
    state.yaw_omega_last_ = yaw_omega;
    state.yaw_pos_ = yaw_angle;
    state.yaw_rate_ = yaw_omega;
    state.chassis_yaw_unwrapped_ = state.chassis_imu_yaw_unw_ + state.bias_;
    const Mat3 chassis = eulerZXY(state.chassis_yaw_unwrapped_, state.chassis_pitch_, state.chassis_roll_);
    const Mat3 head = mul(chassis, mul(rotZ(yaw_angle), rotX(pitch_angle)));
    double world_yaw, world_pitch, world_roll;
    matToEulerZXY(head, world_yaw, world_pitch, world_roll);
    if (first_mcu) state.out_.world_yaw = state.chassis_yaw_unwrapped_ + yaw_angle;
    state.out_.world_yaw += std::remainder(world_yaw - state.out_.world_yaw, 2.0 * M_PI);
    state.out_.valid = state.bias_init_;
    state.out_.received_at = sampled_at;
    state.out_.chassis_imu_omega = state.chassis_imu_omega_;
    state.out_.yaw_pos = state.yaw_pos_;
    state.out_.yaw_rate = state.yaw_rate_;
    state.out_.chassis_yaw = state.chassis_yaw_unwrapped_;
    state.out_.chassis_pitch = state.chassis_pitch_;
    state.out_.chassis_roll = state.chassis_roll_;
}

} // namespace tcs
