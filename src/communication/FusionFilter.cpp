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
// 头部姿态通过构造严格闭合，关节等效角选择编码器附近的一圈。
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
        // R_base = R_head R_chain^T，残差为参考底盘坐标系中的底盘修正。
        ceres::QuaternionProduct(observed, inverse_prediction, difference);
        ceres::QuaternionToAngleAxis(difference, residual);
        for (int axis = 0; axis < 3; ++axis) residual[axis] /= T(kBasePoseSigma[axis]);
        return true;
    }
};

// ============================================================================
// 3x3 旋转矩阵工具（ZXY 约定: R = Rz(yaw)·Rx(pitch)·Ry(roll)，与
// RobotTfTree/CoordinateTransform 矩阵一致，pitch 绕 x）
// ============================================================================
struct Mat3 {
    double m[3][3];
};

Mat3 eulerZXY(double yaw, double pitch, double roll) {
    double cy = std::cos(yaw), sy = std::sin(yaw);
    double cp = std::cos(pitch), sp = std::sin(pitch);
    double cr = std::cos(roll), sr = std::sin(roll);
    Mat3 R;
    R.m[0][0] = cy*cr - sy*sp*sr;  R.m[0][1] = -sy*cp;         R.m[0][2] = cy*sr + sy*sp*cr;
    R.m[1][0] = sy*cr + cy*sp*sr;  R.m[1][1] =  cy*cp;         R.m[1][2] = sy*sr - cy*sp*cr;
    R.m[2][0] = -cp*sr;            R.m[2][1] =  sp;            R.m[2][2] = cp*cr;
    return R;
}

Mat3 rotZ(double y) {
    double cy = std::cos(y), sy = std::sin(y);
    Mat3 R;
    R.m[0][0] = cy;  R.m[0][1] = -sy; R.m[0][2] = 0.0;
    R.m[1][0] = sy;  R.m[1][1] =  cy; R.m[1][2] = 0.0;
    R.m[2][0] = 0.0; R.m[2][1] = 0.0; R.m[2][2] = 1.0;
    return R;
}

// pitch 关节绕 x 轴（物理轴，用户确认）
Mat3 rotX(double p) {
    double cp = std::cos(p), sp = std::sin(p);
    Mat3 R;
    R.m[0][0] = 1.0; R.m[0][1] = 0.0; R.m[0][2] = 0.0;
    R.m[1][0] = 0.0; R.m[1][1] = cp;  R.m[1][2] = -sp;
    R.m[2][0] = 0.0; R.m[2][1] = sp;  R.m[2][2] = cp;
    return R;
}

Mat3 mul(const Mat3& A, const Mat3& B) {
    Mat3 R;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            R.m[i][j] = A.m[i][0]*B.m[0][j] + A.m[i][1]*B.m[1][j] + A.m[i][2]*B.m[2][j];
        }
    return R;
}

Mat3 trans(const Mat3& A) {
    Mat3 R;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            R.m[i][j] = A.m[j][i];
    return R;
}

// ZXY 欧拉角提取（R = Rz·Rx·Ry）:
//   pitch = asin(M21), yaw = atan2(-M01, M11), roll = atan2(-M20, M22)
void matToEulerZXY(const Mat3& R, double& yaw, double& pitch, double& roll) {
    pitch = std::asin(std::max(-1.0, std::min(1.0, R.m[2][1])));
    const double eps = 1e-6;
    if (std::fabs(std::cos(pitch)) > eps) {
        yaw = std::atan2(-R.m[0][1], R.m[1][1]);
        roll = std::atan2(-R.m[2][0], R.m[2][2]);
    } else {
        roll = 0.0;
        yaw = std::atan2(R.m[1][0], R.m[0][0]);
    }
}

} // namespace

double YawChassisFusion::nowSeconds() {
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

// imu_weight 越高 → 所有低频（MCU）校正强度越低（各增益 ÷ imu_weight）
YawChassisFusion::YawChassisFusion(double imu_weight) {
    imu_weight_ = (imu_weight > 0.0) ? imu_weight : 1.0;
    pos_corr_kp_eff_     = std::clamp(POS_CORR_KP   / imu_weight_, 0.01, 100.0);
    diff_lp_alpha_eff_   = std::clamp(DIFF_LP_ALPHA / imu_weight_, 0.0001, 1.0);
    bias_kp_still_eff_   = std::clamp(BIAS_KP_STILL / imu_weight_, 0.01, 10.0);
    bias_kp_moving_eff_  = std::clamp(BIAS_KP_MOVING/ imu_weight_, 0.001, 10.0);
}

double YawChassisFusion::unwrapTo(double angle, double prev, double& corr) {
    double val = angle + corr;
    double diff = val - prev;
    while (diff > M_PI)  { corr -= 2.0 * M_PI; diff -= 2.0 * M_PI; }
    while (diff < -M_PI) { corr += 2.0 * M_PI; diff += 2.0 * M_PI; }
    return angle + corr;
}

void YawChassisFusion::reset() {
    std::lock_guard<std::mutex> lock(mtx_);
    imu_primary_ = ImuPrimaryState{};
    mcu_primary_ = McuPrimaryState{};
}

YawChassisFusion::ImuPrimaryOutput YawChassisFusion::imuPrimaryOutput() const {
    std::lock_guard<std::mutex> lock(mtx_);
    return imu_primary_.out_;
}

YawChassisFusion::McuPrimaryOutput YawChassisFusion::mcuPrimaryOutput() const {
    std::lock_guard<std::mutex> lock(mtx_);
    return mcu_primary_.out_;
}

double YawChassisFusion::imuYawUnwrapped() const {
    std::lock_guard<std::mutex> lock(mtx_);
#if IS_INFANTRY_2
    return mcu_primary_.imu_yaw_unwrapped_;
#else
    return imu_primary_.imu_yaw_unwrapped_;
#endif
}

// 同一把锁内读取 IMU 与时间匹配参考，完成快照后执行关节角求解。
YawChassisFusion::StrictPose YawChassisFusion::strictPose() const {
    StrictPose pose;
    {
        std::lock_guard<std::mutex> lock(mtx_);
        pose = strictPoseInputLocked();
    }
    return resolveStrictPose(pose);
}

YawChassisFusion::StrictPose YawChassisFusion::strictPoseInputLocked() const {
#if IS_INFANTRY_2
    const auto& state = mcu_primary_;
#else
    const auto& state = imu_primary_;
#endif
    StrictPose sp;
#if IS_INFANTRY_2
    sp.imu_valid = state.last_imu_t_ >= 0.0;
    sp.imu_received_at = state.last_imu_sampled_at_;
    sp.gx = state.last_gx_;
    sp.gy = state.last_gy_;
    sp.gz = state.last_gz_;
    sp.mcu_at_imu = state.mcu_at_imu_;
#endif

    // ── 反解输入（wrap 到 (-π, π]）──
    double yi = std::remainder(state.last_euler_yaw_, 2.0 * M_PI);
    double pi = std::remainder(state.last_euler_pitch_, 2.0 * M_PI);
    double ri = std::remainder(state.last_euler_roll_, 2.0 * M_PI);
    // yaw_pos 仅在 MCU yaw_angle 基准到位后有效（有绝对多圈基准）；
    // MCU 数据缺失时视为缺失，用 0 参与计算（此时底盘欧拉角 = imu 欧拉角）
    double yp = state.have_yaw_angle_ ? std::remainder(state.yaw_pos_, 2.0 * M_PI) : 0.0;
    double pa = std::remainder(state.pitch_joint_, 2.0 * M_PI);
    sp.imu_euler_yaw = yi;
    sp.imu_euler_pitch = pi;
    sp.imu_euler_roll = ri;
    sp.yaw_pos = yp;
    sp.pitch_angle = pa;

    return sp;
}

YawChassisFusion::StrictPose YawChassisFusion::resolveStrictPose(StrictPose sp) {
#if IS_INFANTRY_2
    if (sp.mcu_at_imu) {
        return solveJointPose(sp, *sp.mcu_at_imu);
    }
#endif

    // ── 严格反解（wrap 不影响 sin/cos，结果等价）──
    Mat3 R_head = eulerZXY(sp.imu_euler_yaw, sp.imu_euler_pitch, sp.imu_euler_roll);
    Mat3 R_chain = mul(rotZ(sp.yaw_pos), rotX(sp.pitch_angle));
    Mat3 R_ch = mul(R_head, trans(R_chain));
    double cy, cp_, cr;
    matToEulerZXY(R_ch, cy, cp_, cr);
    sp.chassis_yaw   = std::remainder(cy, 2.0 * M_PI);
    sp.chassis_pitch = std::remainder(cp_, 2.0 * M_PI);
    sp.chassis_roll  = std::remainder(cr, 2.0 * M_PI);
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
    // 从编码器出发最小化底盘修正，并将等效关节解限制在最近的一圈。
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

// 重新锚定 imu_yaw_unwrapped 到与 yaw_pos 夹角最近的圈内（|差| ≤ π）。
// IMU 主导分支同时调整 bias_，保持 chassis_yaw 输出连续。
void YawChassisFusion::reanchorImuYaw() {
    std::lock_guard<std::mutex> lock(mtx_);
#if IS_INFANTRY_2
    auto& state = mcu_primary_;
#else
    auto& state = imu_primary_;
#endif
    if (!state.have_yaw_angle_) return;   // 尚无 yaw_pos 绝对基准

    double new_val = state.yaw_pos_ + std::remainder(state.imu_yaw_unwrapped_ - state.yaw_pos_, 2.0 * M_PI);
    double delta = new_val - state.imu_yaw_unwrapped_;   // 整圈数（2π 的整数倍）
    if (delta == 0.0) return;

    state.imu_yaw_unwrapped_ = new_val;
    state.imu_yaw_corr_ = state.imu_yaw_unwrapped_ - state.last_euler_yaw_;
#if !IS_INFANTRY_2
    state.bias_ += delta;   // 保持 IMU 主导分支的底盘 yaw 输出连续
#endif
}

// ============================================================================
// 高频路径（每个 IMU 包，~1kHz，本地时钟积分）
// ============================================================================
void YawChassisFusion::onImuOnTime(double euler_yaw, double euler_pitch, double euler_roll,
                                   double gx, double gy, double gz) {
    (void)gx;  // yaw 轴投影不依赖 gx（pitch 绕 x，yaw 轴在 IMU 系 = (0, sin p, cos p)）

    std::lock_guard<std::mutex> lock(mtx_);

    // 缓存最近 IMU 欧拉角（onMcu 反解用，时间错位 <1 帧）
    auto& state = imu_primary_;
    state.last_euler_yaw_ = euler_yaw;
    state.last_euler_pitch_ = euler_pitch;
    state.last_euler_roll_ = euler_roll;

    double now = nowSeconds();
    if (state.last_imu_t_ < 0.0) {
        state.last_imu_t_ = now;   // 首帧：建立时间基准
        return;
    }
    double dt = now - state.last_imu_t_;
    state.last_imu_t_ = now;
    if (dt <= 0.0 || dt > 0.1) {
        return;   // 异常间隔（丢包/暂停）
    }

    // ---- 1. IMU euler yaw 解卷绕（多圈连续）----
    state.imu_yaw_unwrapped_ = unwrapTo(euler_yaw, state.imu_yaw_unwrapped_, state.imu_yaw_corr_);

    // ---- 2. yaw 关节速度（互补滤波，无差分；显式利用底盘 IMU 角速度）----
    // yaw 关节轴在 IMU 本体系 = (0, sin p, cos p)（pitch 绕 x）；
    // 投影 = yaw_rate + chassis_imu_omega + gyro 偏置（水平假设下物理和）。
    // 显式减去底盘 IMU 角速度（低频），低通差分项仅吸收 gyro 偏置。
    double sp = std::sin(state.pitch_joint_), cp = std::cos(state.pitch_joint_);
    state.yaw_rate_proj_ = gy * sp + gz * cp;
    double inst_diff = state.yaw_rate_proj_ - state.yaw_omega_last_ - state.chassis_imu_omega_;
    state.diff_lp_ += diff_lp_alpha_eff_ * (inst_diff - state.diff_lp_);
    state.yaw_rate_ = state.yaw_rate_proj_ - state.chassis_imu_omega_ - state.diff_lp_;

    // ---- 3. 位置积分（多圈）+ 慢速位置校正 ----
    state.yaw_pos_ += state.yaw_rate_ * dt;
    if (state.have_yaw_angle_) {
        if (!state.pos_init_from_mcu_) {
            state.yaw_pos_ = state.yaw_angle_last_;
            state.pos_init_from_mcu_ = true;
        } else {
            state.yaw_pos_ += pos_corr_kp_eff_ * (state.yaw_angle_last_ - state.yaw_pos_) * dt;
        }
    }

    // ---- 4. 底盘姿态（高频输出）----
    // yaw：开环外推 imu_yaw_unw − yaw_pos − bias（bias 持续修正，
    //       无差分环节，yaw_pos 误差由位置校正限制，不会正反馈发散）
    // pitch/roll：MCU 更新时反解刷新（底盘俯仰/横滚变化慢）
    double chassis_yaw_hi = (state.bias_init_ && state.have_yaw_angle_)
        ? (state.imu_yaw_unwrapped_ - state.yaw_pos_ - state.bias_) : 0.0;

    state.out_.valid = state.have_yaw_angle_;
    state.out_.yaw_pos = state.yaw_pos_;
    state.out_.yaw_rate = state.yaw_rate_;
    state.out_.chassis_yaw = chassis_yaw_hi;
    state.out_.chassis_pitch = state.chassis_pitch_;
    state.out_.chassis_roll = state.chassis_roll_;
    state.out_.imu_yaw_unwrapped = state.imu_yaw_unwrapped_;
}

// ============================================================================
// 低频路径（每个 MCU 包；yaw 字段低频更新 <10Hz，pitch 实时）
// ============================================================================
void YawChassisFusion::onMcu(double yaw_angle, double yaw_omega, double pitch_angle,
                             double chassis_imu_yaw, double chassis_imu_omega) {
    std::lock_guard<std::mutex> lock(mtx_);
    auto& state = imu_primary_;

    state.pitch_joint_ = pitch_angle;
    state.chassis_imu_omega_ = chassis_imu_omega;

    // yaw 字段更新检测（重复包值完全相同）
    if (state.have_yaw_angle_ && std::fabs(yaw_angle - state.yaw_angle_last_) <= 1e-9) {
        return;   // 非新数据
    }

    // 首次收到 MCU yaw_angle：
    //   - imu_yaw_unwrapped 初始化到"与 yaw_angle 同一圈、角度为最近 IMU 的 yaw"
    //     （此后解卷绕基准与 MCU 多圈基准一致，而非从 0 开始累积）
    //   - yaw_pos 直接对齐到 yaw_angle（避免首次 bias 标定受未对齐积分值污染）
    if (!state.have_yaw_angle_) {
        double diff = std::remainder(state.last_euler_yaw_ - yaw_angle, 2.0 * M_PI);
        state.imu_yaw_unwrapped_ = yaw_angle + diff;
        state.imu_yaw_corr_ = state.imu_yaw_unwrapped_ - state.last_euler_yaw_;
        state.yaw_pos_ = yaw_angle;
        state.pos_init_from_mcu_ = true;
    }

    state.yaw_angle_last_ = yaw_angle;
    state.yaw_omega_last_ = yaw_omega;
    state.have_yaw_angle_ = true;

    // ---- 反解底盘姿态（用 MCU yaw_angle 绝对基准，避免依赖 yaw_pos 造成反馈）----
    // R_chassis = R_head(最近 IMU 欧拉角) · (Rz(yaw_angle)·Rx(pitch))ᵀ
    Mat3 R_head = eulerZXY(state.last_euler_yaw_, state.last_euler_pitch_, state.last_euler_roll_);
    Mat3 R_chain = mul(rotZ(yaw_angle), rotX(pitch_angle));
    Mat3 R_chassis = mul(R_head, trans(R_chain));

    double yaw_c, pitch_c, roll_c;
    matToEulerZXY(R_chassis, yaw_c, pitch_c, roll_c);
    double chassis_yaw_unw = unwrapTo(yaw_c, state.chassis_yaw_unwrapped_, state.chassis_yaw_corr_);
    state.chassis_yaw_unwrapped_ = chassis_yaw_unw;
    state.chassis_pitch_ = pitch_c;
    state.chassis_roll_ = roll_c;

    // ---- 底盘 IMU yaw 解卷绕（bias 修正的直接观测）----
    // chassis_imu_yaw 为 0~2π 卷绕值，连续化后代表底盘 yaw
    state.chassis_imu_yaw_unw_ = unwrapTo(chassis_imu_yaw, state.chassis_imu_yaw_unw_, state.chassis_imu_yaw_corr_);

    // ---- bias 持续修正 ----
    // bias_target = imu_yaw_unw − yaw_pos − chassis_imu_yaw_unw
    // （底盘 IMU 直接测量底盘 yaw，水平假设下无漂移；向它慢速收敛以
    //   补偿 yaw_pos 的缓慢漂移；静止时快速、运动时缓慢）
    // （仅当 yaw_pos 已有基准时修正才有意义；首次直接全量标定）
    if (state.have_yaw_angle_) {
        double bias_target = state.imu_yaw_unwrapped_ - state.yaw_pos_ - state.chassis_imu_yaw_unw_;
        bool still = (std::fabs(state.yaw_rate_proj_) < STILL_RATE) &&
                     (std::fabs(state.yaw_rate_) < STILL_RATE);
        double kb = !state.bias_init_ ? 1.0 : (still ? bias_kp_still_eff_ : bias_kp_moving_eff_);
        state.bias_ += kb * (bias_target - state.bias_);
        state.bias_init_ = true;
    }
}

// ============================================================================
// 每个 IMU 包更新姿态修正，低通截止频率为 0.5Hz。
// ============================================================================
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

    // 将 MCU 的 yaw 角度外推到 IMU 采样时刻，pitch 使用最近的关节角。
    const double age = now - state.last_mcu_t_;
    const double joint_yaw = state.yaw_angle_last_ + state.yaw_omega_last_ * age;
    const double base_yaw = state.chassis_imu_yaw_unw_ + state.chassis_imu_omega_ * age;
    const Mat3 head = eulerZXY(euler_yaw, euler_pitch, euler_roll);
    const Mat3 chain = mul(rotZ(joint_yaw), rotX(state.pitch_joint_));
    const Mat3 observed = mul(head, trans(chain));
    double yaw_c, pitch_c, roll_c;
    matToEulerZXY(observed, yaw_c, pitch_c, roll_c);
    const double bias_target = std::remainder(yaw_c - base_yaw, 2.0 * M_PI);
    // 首次观测建立世界航向参考，随后按实际采样间隔做低频修正。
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

    // 将 IMU 输入与同一时刻的 MCU 姿态参考一起缓存，后续 MCU 更新保持该快照。
    state.mcu_at_imu_ = McuPoseAtImu{
        sampled_at, state.last_mcu_sampled_at_, joint_yaw, state.pitch_joint_,
        base_yaw + state.bias_, state.chassis_pitch_, state.chassis_roll_};
}

// ============================================================================
// 高频路径（每个 MCU 包，约 500Hz，直接采用 MCU 测量）
// ============================================================================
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
    if (first_mcu) {
        state.out_.world_yaw = state.chassis_yaw_unwrapped_ + yaw_angle;
    }
    // 在已有世界角度附近选择等效圈数，保持多圈连续。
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
