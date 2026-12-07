#ifndef TCS_FUSION_FILTER_H
#define TCS_FUSION_FILTER_H

#include <mutex>
#include <chrono>
#include <optional>
#include <array>

namespace tcs {

// ============================================================================
// YawChassisFusion — MCU 主导的云台位姿重建与底盘姿态联合滤波器
//
// 输入：
//   - MCU（约 500Hz，按每个报文更新）：yaw_angle（编码器多圈角度）、
//     yaw_omega（编码器关节角速度）、pitch_angle（标定后的 pitch 关节角）、
//     chassis_imu_yaw/omega（底盘 IMU 航向与角速度）。
//   - 头部 IMU（约 1kHz，按每个报文更新）：euler_yaw/pitch/roll，
//     为完成安装补偿的世界姿态测量；gx/gy/gz 保留输入接口。
//   - sampled_at：steady_clock 接收时间；每类报文的时间必须严格递增。
//
// 坐标系（遵循 RobotTfTree，ZXY 约定：R = Rz(yaw) Rx(pitch) Ry(roll)）：
//   链：chassis → yaw 关节 Rz(yaw_joint) → pitch 关节 Rx(pitch_joint)
//       → head → imu（IMU 与 head 固连，安装旋转已由通信层补偿）。
//   R_head = R_chassis Rz(yaw_joint) Rx(pitch_joint)，物理 pitch 轴绕 x。
//
// 实时重建（onMcuOnTime，每个 MCU 报文发布 McuPrimaryOutput）：
//   - yaw_pos/yaw_rate 直接采用该报文的编码器角度与角速度。
//   - 底盘 yaw 为解卷绕后的 chassis_imu_yaw 加头部 IMU 低频偏差修正；
//     底盘 pitch/roll 使用最近一次低频姿态估计。
//   - 按姿态链重建头部 world_yaw，并选择连续等效圈数。
//   - 首次头部 IMU 修正完成后，后续 MCU 报文将 valid 置为 true。
//
// 底盘低频修正（onImu）：
//   - 使用 MCU yaw_omega 和 chassis_imu_omega 将关节 yaw 与底盘 yaw
//     外推到 IMU 采样时刻；pitch 保持最近一次编码器测量。
//   - 由 R_chassis_observed = R_head (Rz(yaw_joint) Rx(pitch_joint))^T
//     得到底盘姿态观测；首次观测建立航向偏差与 pitch/roll 基准。
//   - 后续修正的截止频率为 0.5Hz，alpha = 1-exp(-2π·0.5·dt)，
//     航向偏差与 pitch/roll 均按实际 IMU 时间间隔更新。
//   - 缓存原始头部姿态与同时刻 MCU 参考，后续 MCU 更新保持该参考快照。
//
// 底盘姿态与关节角联合优化（strictPose，使用 Ceres）：
//   - 在参考编码器附近求解 yaw/pitch 修正，修正范围为 [-π, π]。
//   - 根据头部测量与修正关节角构造底盘姿态，严格闭合整条姿态链。
//   - 最小化底盘参考坐标系中的加权旋转修正；局部 x/y/z 的置信尺度
//     分别为 0.30°、0.30°、0.20°，尺度越小越信任该方向的底盘参考。
//   - 复制状态快照后释放互斥锁执行求解，求解失败时抛出异常。
//
// 输出（角度单位 rad，角速度单位 rad/s）：
//   - McuPrimaryOutput：yaw_pos/yaw_rate、chassis_yaw/pitch/roll、
//     world_yaw、同一 MCU 报文的 chassis_imu_omega；yaw 保持多圈连续。
//   - StrictPose：原始 IMU 姿态、联合优化底盘姿态与关节角、mcu_at_imu、
//     yaw/pitch_correction、base_correction、rotation_residual。
//     欧拉角 wrap 到 (-π, π]；两类测量到齐后 mcu_at_imu 有效。
//   - worldYawReference()：参考编码器多圈 yaw + yaw_correction +
//     优化后的底盘 yaw，与弹道世界目标的表示约定一致。
//   - imuYawUnwrapped()：原始头部 IMU yaw 的连续测量，供诊断接口读取。
//
// 双惯量控制端同时使用电机反馈和修正后的头部观测，世界 yaw 目标减去
// 优化底盘 yaw 与底盘运动外推后得到头部参考；pitch 目标减去 pitch_correction。
// ============================================================================
class YawChassisFusion {
public:
    // IMU 采样时刻的 MCU 参考；yaw 按角速度推算，pitch 保持最近测量值。
    struct McuPoseAtImu {
        std::chrono::steady_clock::time_point imu_sampled_at;
        std::chrono::steady_clock::time_point mcu_sampled_at;
        double yaw_pos = 0.0;
        double pitch_angle = 0.0;
        double chassis_yaw = 0.0;
        double chassis_pitch = 0.0;
        double chassis_roll = 0.0;
    };

    // 按底盘置信尺度联合求解底盘与关节角，通过构造保证姿态链闭合。
    // 所有欧拉角 wrap 到 (-π, π]，原始头部 IMU 姿态保持完整。
    struct StrictPose {
        bool imu_valid = false;
        std::chrono::steady_clock::time_point imu_received_at{};
        double gx = 0.0, gy = 0.0, gz = 0.0; // 同一 IMU 报文的本体角速度，rad/s
        double imu_euler_yaw = 0.0;
        double imu_euler_pitch = 0.0;
        double imu_euler_roll = 0.0;
        double yaw_pos = 0.0;
        double pitch_angle = 0.0;
        double chassis_yaw = 0.0;
        double chassis_pitch = 0.0;
        double chassis_roll = 0.0;
        std::optional<McuPoseAtImu> mcu_at_imu;
        double yaw_correction = 0.0;   // 相对参考编码器 yaw 的修正量，rad
        double pitch_correction = 0.0; // 相对参考编码器 pitch 的修正量，rad
        // 相对 MCU 底盘参考的右乘旋转向量，表达在参考底盘坐标系，rad。
        std::array<double, 3> base_correction{};
        // 重建头部与原始 IMU 姿态之间的旋转残差，表达在预测头部坐标系。
        std::array<double, 3> rotation_residual{};

        double worldYawReference() const;
    };

    struct McuPrimaryOutput {
        bool valid = false;            // 首次 IMU 修正后，在 MCU 更新时就绪
        std::chrono::steady_clock::time_point received_at{};
        double yaw_pos = 0.0;           // MCU 编码器角度，rad，多圈连续
        double yaw_rate = 0.0;          // MCU 编码器角速度，rad/s
        double chassis_yaw = 0.0;       // 底盘世界 yaw，rad，多圈连续
        double chassis_pitch = 0.0;
        double chassis_roll = 0.0;
        double world_yaw = 0.0;         // 重建的头部世界 yaw，rad，多圈连续
        double chassis_imu_omega = 0.0; // 同一 MCU 报文中的底盘 yaw 角速度，rad/s
    };

    void onImu(double euler_yaw, double euler_pitch, double euler_roll,
               double gx, double gy, double gz,
               std::chrono::steady_clock::time_point sampled_at = std::chrono::steady_clock::now());
    void onMcuOnTime(double yaw_angle, double yaw_omega, double pitch_angle,
                     double chassis_imu_yaw, double chassis_imu_omega,
                     std::chrono::steady_clock::time_point sampled_at = std::chrono::steady_clock::now());

    McuPrimaryOutput mcuPrimaryOutput() const;
    double imuYawUnwrapped() const;
    // 同时复制 IMU 和对应的 MCU 快照，释放状态锁后执行求解。
    StrictPose strictPose() const;
    void reanchorImuYaw();
    void reset();

private:
    static StrictPose solveJointPose(const StrictPose& pose, const McuPoseAtImu& reference);
    static double unwrapTo(double angle, double prev, double& corr);

    mutable std::mutex mtx_;
    struct McuPrimaryState {
        McuPrimaryOutput out_;
        std::optional<McuPoseAtImu> mcu_at_imu_;
        std::chrono::steady_clock::time_point last_mcu_sampled_at_;
        double yaw_pos_ = 0.0;
        double yaw_rate_ = 0.0;
        double yaw_omega_last_ = 0.0;
        double chassis_imu_omega_ = 0.0;
        double pitch_joint_ = 0.0;
        double chassis_pitch_ = 0.0;
        double chassis_roll_ = 0.0;
        double bias_ = 0.0;
        bool bias_init_ = false;
        double imu_yaw_unwrapped_ = 0.0;
        double imu_yaw_corr_ = 0.0;
        double chassis_yaw_unwrapped_ = 0.0;
        double chassis_imu_yaw_unw_ = 0.0;
        double chassis_imu_yaw_corr_ = 0.0;
        double yaw_angle_last_ = 0.0;
        bool have_yaw_angle_ = false;
        double last_imu_t_ = -1.0;
        double last_mcu_t_ = -1.0;
        double last_euler_yaw_ = 0.0;
        double last_euler_pitch_ = 0.0;
        double last_euler_roll_ = 0.0;
        double last_gx_ = 0.0, last_gy_ = 0.0, last_gz_ = 0.0;
        std::chrono::steady_clock::time_point last_imu_sampled_at_{};
    } mcu_primary_;

    static constexpr double IMU_CORRECTION_CUTOFF_HZ = 0.5;
};

} // namespace tcs
#endif // TCS_FUSION_FILTER_H
