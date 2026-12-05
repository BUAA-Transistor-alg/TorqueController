#ifndef TCS_FUSION_FILTER_H
#define TCS_FUSION_FILTER_H

#include <mutex>
#include <chrono>
#include <optional>
#include <array>

namespace tcs {

// ============================================================================
// YawChassisFusion — 高频 yaw 轴与底盘姿态融合滤波器
//
// 输入（融合）:
//   - IMU（高频 ~1kHz）: euler_yaw/pitch/roll（world 系测量姿态）、
//     gx/gy/gz（绕 IMU 本体角速度）
//   - MCU（实时入口按报文接收频率更新，约 500Hz）: yaw_angle（yaw 关节编码器，
//     多圈绝对）、yaw_omega（关节速度，MCU 直接测量）、
//     pitch_angle（pitch 关节角）
//
// 坐标系（遵循 RobotTfTree，ZXY 约定: R = Rz(yaw)·Rx(pitch)·Ry(roll)）:
//   链: chassis(yaw_c,pitch_c,roll_c) → yaw 关节 Rz(yaw_joint) → pitch 关节
//       Rx(pitch_joint) → head → imu（imu 与 head 固连，仅平移）
//   R_head = R_chassis · Rz(yaw_joint) · Rx(pitch_joint)
//   （物理 pitch 轴绕 x，由用户确认）
//
// 输出（由所选实时分支发布）:
//   - yaw_pos    : yaw 关节解卷绕位置（rad，多圈连续）
//   - yaw_rate   : yaw 关节速度（rad/s）
//   - chassis_*  : 底盘 world 系欧拉角（yaw 解卷绕，pitch/roll 为 ZXY 反解值）
//   - imu_yaw_unwrapped : IMU euler yaw 解卷绕（多圈连续）
//   - world_yaw : onMcuOnTime 重建的头部世界 yaw（多圈连续）
//
// onImuOnTime + onMcu 算法（不使用任何差分计算速度）:
//   - 底盘姿态: R_chassis = R_head · (Rz(yaw_joint)·Rx(pitch_joint))ᵀ，
//     用 MCU yaw_angle（多圈绝对）反解（避免依赖 yaw_pos 造成反馈）
//   - yaw 关节速度（互补滤波，无差分）:
//     yaw_rate_proj = gy·sin(pitch_joint) + gz·cos(pitch_joint)
//     （yaw 关节轴在 IMU 本体系 = (0, sin p, cos p)）
//     yaw_rate = yaw_rate_proj − 低通(yaw_rate_proj − yaw_omega)
//     —— 高频来自 IMU gyro 投影，低频基准来自 MCU yaw_omega（直接测量），
//        低通项吸收 gyro 偏置与低频底盘贡献，不做任何数值差分
//   - yaw 位置: 高频积分 + MCU yaw_angle（多圈绝对）慢速位置级校正（消漂移）
//   - bias（imu_yaw_unw − yaw_pos − chassis_yaw）持续修正：静止时快速、
//     运动时缓慢，向反解隐含偏置收敛（补偿 yaw_pos 缓慢漂移）
//
// onMcuOnTime + onImu：关节角和速度直接采用 MCU 测量，底盘 yaw 采用
// MCU 航向加低频偏差修正，底盘 pitch/roll 来自低频 IMU 反解。
//
// imu_weight（构造参数，默认 5.0）: 控制 onImuOnTime + onMcu 的修正增益。
//   权重越高 → 所有低频（MCU）校正强度越低（各校正增益统一 ÷ imu_weight）：
//     - 位置级校正 KP（MCU yaw_angle 绝对位置）
//     - 速度互补滤波低通系数（MCU yaw_omega 低频基准）
//     - bias 修正增益（MCU 反解驱动）
//   默认 1.0 即完全信任 IMU；<1 更信 MCU（校正更强），>1 更信 IMU（校正更弱）。
// ============================================================================

class YawChassisFusion {
public:
    // IMU 采样时刻的 MCU 支路参考；yaw 按角速度推算，pitch 保持最近测量值。
    struct McuPoseAtImu {
        std::chrono::steady_clock::time_point imu_sampled_at;
        std::chrono::steady_clock::time_point mcu_sampled_at;
        double yaw_pos = 0.0;
        double pitch_angle = 0.0;
        double chassis_yaw = 0.0;
        double chassis_pitch = 0.0;
        double chassis_roll = 0.0;
    };

    // 姿态数据包：按底盘置信尺度求解最小修正，通过构造保证头部姿态闭合。
    // IMU 主导分支直接反解底盘；角度输出 wrap 到 (-π, π]。
    struct StrictPose {
        // MCU 主导分支中，与以下姿态输入对应的 IMU 报文观测。
        bool imu_valid = false;
        std::chrono::steady_clock::time_point imu_received_at{};
        double gx = 0.0;
        double gy = 0.0;
        double gz = 0.0;
        // ── 反解输入快照（wrap 到 (-π, π]）──
        double imu_euler_yaw = 0.0;
        double imu_euler_pitch = 0.0;
        double imu_euler_roll = 0.0;
        double yaw_pos = 0.0;       // 反解所用的 yaw 关节位置（wrap 后）
        double pitch_angle = 0.0;   // 反解所用的 pitch 关节角（wrap 后）
        // 底盘姿态；MCU 主导分支输出联合优化结果，角度 wrap 到 (-π, π]。
        double chassis_yaw = 0.0;
        double chassis_pitch = 0.0;
        double chassis_roll = 0.0;
        // MCU 主导分支在 IMU 更新时缓存；两类测量到齐后才有值。
        std::optional<McuPoseAtImu> mcu_at_imu;
        double yaw_correction = 0.0;   // 相对参考编码器 yaw 的修正量，rad
        double pitch_correction = 0.0; // 相对参考编码器 pitch 的修正量，rad
        // 相对 MCU 底盘参考的右乘旋转向量，表达在参考底盘坐标系，单位 rad。
        std::array<double, 3> base_correction{};
        // 预测头部姿态到原始 IMU 姿态的旋转向量，表达在预测头部坐标系。
        std::array<double, 3> rotation_residual{};

        // 与弹道输出约定一致的世界 yaw 参考，保持编码器多圈基准。
        double worldYawReference() const;
    };

    struct ImuPrimaryOutput {
        bool   valid = false;           // 已收到 MCU 角度且完成 IMU 高频计算
        double yaw_pos = 0.0;            // yaw 关节解卷绕位置 (rad, 多圈)
        double yaw_rate = 0.0;           // yaw 关节速度 (rad/s)
        double chassis_yaw = 0.0;        // 底盘 world 系 yaw（解卷绕）
        double chassis_pitch = 0.0;      // 底盘 world 系 pitch (rad)
        double chassis_roll = 0.0;       // 底盘 world 系 roll (rad)
        double imu_yaw_unwrapped = 0.0;  // IMU euler yaw 解卷绕 (rad)
    };

    struct McuPrimaryOutput {
        bool   valid = false;           // 首次 IMU 低频姿态修正后，在 MCU 更新时就绪
        std::chrono::steady_clock::time_point received_at{}; // 对应 MCU 报文的上位机接收时间
        double yaw_pos = 0.0;            // MCU 编码器 yaw 关节角度，rad，多圈连续
        double yaw_rate = 0.0;           // MCU 编码器 yaw 关节角速度，rad/s
        double chassis_yaw = 0.0;        // MCU 航向加低频修正后的底盘世界 yaw，rad，多圈连续
        double chassis_pitch = 0.0;      // 低频估计的底盘世界 pitch，rad
        double chassis_roll = 0.0;       // 低频估计的底盘世界 roll，rad
        double world_yaw = 0.0;          // MCU 主导分支重建的头部世界 yaw（多圈连续）
        double chassis_imu_omega = 0.0; // 同一 MCU 报文中的底盘 yaw 角速度，rad/s
    };

    // imu_weight: onImuOnTime + onMcu 的 IMU 数据信任权重（>0，默认 5.0）
    explicit YawChassisFusion(double imu_weight = 5.0);

    // 头部 IMU 低频姿态修正，与 onMcuOnTime 配合使用，修正带宽为 0.5Hz。
    void onImu(double euler_yaw, double euler_pitch, double euler_roll,
               double gx, double gy, double gz,
               std::chrono::steady_clock::time_point sampled_at = std::chrono::steady_clock::now());

    // IMU 高频积分与互补滤波，与 onMcu 配合使用。
    void onImuOnTime(double euler_yaw, double euler_pitch, double euler_roll,
                     double gx, double gy, double gz);

    // 低频路径：每个 MCU 包调用（yaw 字段值变化检测做位置校正；
    // chassis_imu_yaw/omega 为底盘 IMU 数据，水平假设下直接利用：
    //   yaw_rate = gy·sin p + gz·cos p − chassis_imu_omega − gyro偏置
    //   bias 修正用 chassis_imu_yaw（底盘 yaw 直接观测））
    void onMcu(double yaw_angle, double yaw_omega, double pitch_angle,
               double chassis_imu_yaw, double chassis_imu_omega);

    // MCU 主导路径：每个报文发布编码器状态、修正后的底盘姿态和 world_yaw。
    void onMcuOnTime(double yaw_angle, double yaw_omega, double pitch_angle,
                     double chassis_imu_yaw, double chassis_imu_omega,
                     std::chrono::steady_clock::time_point sampled_at = std::chrono::steady_clock::now());

    // 读取 IMU 主导分支输出。
    ImuPrimaryOutput imuPrimaryOutput() const;

    // 读取 MCU 主导分支输出。
    McuPrimaryOutput mcuPrimaryOutput() const;

    // 返回当前编译分支保存的原始头部 IMU 连续 yaw 测量。
    double imuYawUnwrapped() const;

    // 读取姿态数据包；MCU 参考就绪后，复制快照并释放状态锁再求解。
    // 初始化期间及 IMU 主导分支直接反解，缺失数据以 0 参与。
    StrictPose strictPose() const;

    // 重新锚定 imu_yaw_unwrapped：将其设到与 yaw_pos 夹角最近的圈内
    // （|差| ≤ π）。用于解卷绕错位（imu_yaw_unwrapped 与 yaw_pos 相差数圈）后的修复；
    // IMU 主导分支同时补偿 bias_，保持 chassis_yaw 输出连续。线程安全。
    void reanchorImuYaw();

    // 复位（重上电/重连时调用）
    void reset();

private:
    static double nowSeconds();

    // 调用方持有 mtx_；仅复制输入，求解由 resolveStrictPose 在锁外执行。
    StrictPose strictPoseInputLocked() const;
    static StrictPose resolveStrictPose(StrictPose pose);

    // 使用 Ceres 最小化加权底盘修正，关节角从编码器附近求解并严格闭合姿态链。
    static StrictPose solveJointPose(const StrictPose& pose, const McuPoseAtImu& reference);

    // 解卷绕：将 angle（卷绕到 ~(-π,π]）延展为与 prev 连续的绝对值
    static double unwrapTo(double angle, double prev, double& corr);

    // 状态
    mutable std::mutex mtx_;    // 保护输出与内部状态
    double imu_weight_ = 1.0;         // 直接控制的 IMU 数据信任权重
    double pos_corr_kp_eff_ = 1.0;    // 有效位置校正增益（÷ imu_weight）
    double diff_lp_alpha_eff_ = 0.02; // 有效互补滤波低通系数（÷ imu_weight）
    double bias_kp_still_eff_ = 0.5;  // 有效 bias 修正增益-静止（÷ imu_weight）
    double bias_kp_moving_eff_ = 0.05;// 有效 bias 修正增益-运动（÷ imu_weight）

    // 两套状态的同名字段使用相同单位、坐标系和物理含义。
    struct ImuPrimaryState {
        ImuPrimaryOutput out_;                 // 本分支最近发布的输出
        double yaw_pos_ = 0.0;                  // 相对底盘的 yaw 关节角度，rad，多圈连续
        double yaw_rate_ = 0.0;                 // 相对底盘的 yaw 关节角速度，rad/s
        double yaw_rate_proj_ = 0.0;            // IMU 角速度在 yaw 关节轴上的投影，rad/s
        double diff_lp_ = 0.0;                  // IMU 投影与 MCU 速度之差的低通状态，rad/s
        double yaw_omega_last_ = 0.0;           // 最近 MCU 编码器角速度，rad/s
        double chassis_imu_omega_ = 0.0;        // 最近底盘 IMU yaw 角速度，rad/s
        double pitch_joint_ = 0.0;              // 最近 MCU pitch 关节角度，rad
        double chassis_pitch_ = 0.0;            // 底盘世界 pitch 估计，rad
        double chassis_roll_ = 0.0;             // 底盘世界 roll 估计，rad
        double bias_ = 0.0;                     // 头部观测相对底盘 IMU 参考的航向偏差，rad
        bool bias_init_ = false;                // 是否已建立首次航向偏差
        double imu_yaw_unwrapped_ = 0.0;        // 头部 IMU 测得的世界 yaw，rad，多圈连续
        double imu_yaw_corr_ = 0.0;             // 头部 IMU yaw 的累计整圈修正量，rad
        double chassis_yaw_unwrapped_ = 0.0;    // 底盘世界 yaw 估计，rad，多圈连续
        double chassis_yaw_corr_ = 0.0;         // 底盘 yaw 估计的累计整圈修正量，rad
        double chassis_imu_yaw_unw_ = 0.0;      // 底盘 IMU 测得的 yaw，rad，多圈连续
        double chassis_imu_yaw_corr_ = 0.0;     // 底盘 IMU yaw 的累计整圈修正量，rad
        double yaw_angle_last_ = 0.0;           // 最近 MCU 编码器角度，rad，多圈连续
        bool have_yaw_angle_ = false;           // 是否已收到 MCU 关节角度
        bool pos_init_from_mcu_ = false;        // 关节位置是否已使用编码器基准初始化
        double last_imu_t_ = -1.0;              // 最近 IMU 采样时刻，steady_clock 秒；负值表示未收到
        double last_euler_yaw_ = 0.0;           // 最近头部 IMU 世界 yaw 测量，rad
        double last_euler_pitch_ = 0.0;         // 最近头部 IMU 世界 pitch 测量，rad
        double last_euler_roll_ = 0.0;          // 最近头部 IMU 世界 roll 测量，rad
    } imu_primary_;

    struct McuPrimaryState {
        McuPrimaryOutput out_;                 // 本分支最近发布的输出，包含重建的 world_yaw
        std::optional<McuPoseAtImu> mcu_at_imu_;
        std::chrono::steady_clock::time_point last_mcu_sampled_at_;
        double yaw_pos_ = 0.0;                  // 相对底盘的 yaw 关节角度，rad，多圈连续
        double yaw_rate_ = 0.0;                 // 相对底盘的 yaw 关节角速度，rad/s
        double yaw_omega_last_ = 0.0;           // 最近 MCU 编码器角速度，rad/s
        double chassis_imu_omega_ = 0.0;        // 最近底盘 IMU yaw 角速度，rad/s
        double pitch_joint_ = 0.0;              // 最近 MCU pitch 关节角度，rad
        double chassis_pitch_ = 0.0;            // 底盘世界 pitch 估计，rad
        double chassis_roll_ = 0.0;             // 底盘世界 roll 估计，rad
        double bias_ = 0.0;                     // 头部观测相对底盘 IMU 参考的航向偏差，rad
        bool bias_init_ = false;                // 是否已建立首次航向偏差
        double imu_yaw_unwrapped_ = 0.0;        // 头部 IMU 测得的世界 yaw，rad，多圈连续
        double imu_yaw_corr_ = 0.0;             // 头部 IMU yaw 的累计整圈修正量，rad
        double chassis_yaw_unwrapped_ = 0.0;    // 底盘世界 yaw 估计，rad，多圈连续
        double chassis_imu_yaw_unw_ = 0.0;      // 底盘 IMU 测得的 yaw，rad，多圈连续
        double chassis_imu_yaw_corr_ = 0.0;     // 底盘 IMU yaw 的累计整圈修正量，rad
        double yaw_angle_last_ = 0.0;           // 最近 MCU 编码器角度，rad，多圈连续
        bool have_yaw_angle_ = false;           // 是否已收到 MCU 关节角度
        double last_imu_t_ = -1.0;              // 最近 IMU 采样时刻，steady_clock 秒；负值表示未收到
        double last_mcu_t_ = -1.0;              // 最近 MCU 采样时刻，steady_clock 秒；负值表示未收到
        double last_euler_yaw_ = 0.0;           // 最近头部 IMU 世界 yaw 测量，rad
        double last_euler_pitch_ = 0.0;         // 最近头部 IMU 世界 pitch 测量，rad
        double last_euler_roll_ = 0.0;          // 最近头部 IMU 世界 roll 测量，rad
        double last_gx_ = 0.0;                  // 最近头部 IMU 本体 x 轴角速度，rad/s
        double last_gy_ = 0.0;                  // 最近头部 IMU 本体 y 轴角速度，rad/s
        double last_gz_ = 0.0;                  // 最近头部 IMU 本体 z 轴角速度，rad/s
        std::chrono::steady_clock::time_point last_imu_sampled_at_{}; // 对应报文的上位机接收时间
    } mcu_primary_;

    static constexpr double IMU_CORRECTION_CUTOFF_HZ = 0.5;

    // 位置级校正基值增益（1/s）：误差以 exp(-Kp·t) 衰减，Kp=1 → 时间常数 1s
    static constexpr double POS_CORR_KP = 1.0;
    // 互补滤波低通基值系数（@1kHz 输入）：alpha=0.02 → 时间常数 ~50ms（截止 ~3Hz），
    // 底盘 yaw 运动通常低频，被低通项吸收；高频瞬态保留 gyro 投影
    static constexpr double DIFF_LP_ALPHA = 0.02;
    // bias 修正基值增益：静止时快速（0.5/次 MCU 更新），运动时缓慢（0.05/次）
    static constexpr double BIAS_KP_STILL = 0.5;
    static constexpr double BIAS_KP_MOVING = 0.05;
    // 静止判定阈值 (rad/s)
    static constexpr double STILL_RATE = 0.05;
};


} // namespace tcs
#endif // TCS_FUSION_FILTER_H
