#pragma once

#include "tcs/communication/Protocol.hpp"
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace tcs {

// ============================================================================
// McuDataPreprocessor — MCU 通信数据预处理类
//
// 线性映射参数在构造时传入（默认参数为当前标定值），
// 便于通过标定工具（如 pitch_calibration）运行时配置。
// ============================================================================
class McuDataPreprocessor {
public:

    // ── 线性映射参数（默认值为当前标定值）──
    struct LinearParams {
        double send_pitch_scale  =  -1.010298;   // imu_euler_pitch → pitch_target_angle
        double send_pitch_offset =  -0.4632725;
        double recv_pitch_scale  =  -0.9989615;   // mcu_pitch_angle → imu_euler_pitch
        double recv_pitch_offset =  -0.4693375;
        double yaw_scale         =   2.0f * M_PI / 8192.0f; // mcu yaw_angle 编码器值 → rad
        // true：把单圈 yaw_angle 解卷绕为连续多圈；false（默认）：直通。
        bool   yaw_unwrap_enabled = false;
    };

    // ── pitch 输出限幅参数 ──
    // 作用于 processSend：先做线性映射，再对映射后的 pitch_target_angle 限幅。
    // enabled=false（默认）不启用；启用时限制在 [min, max]。
    struct PitchLimitParams {
        bool   enabled = false;   // 是否启用限幅
        double min     = -1.1;    // 限幅下限（仅 enabled=true 时生效）
        double max     =  0.0;    // 限幅上限（仅 enabled=true 时生效）
    };

    // 构造时传入线性映射参数与 pitch 输出限幅参数（均使用默认值可省略）
    explicit McuDataPreprocessor(const LinearParams& params = defaultParams(),
                                 const PitchLimitParams& pitch_limit = defaultPitchLimitParams())
        : params_(params), pitch_limit_(pitch_limit) {
        if (!std::isfinite(pitch_limit_.min) || !std::isfinite(pitch_limit_.max) ||
            pitch_limit_.min > pitch_limit_.max) {
            throw std::invalid_argument("McuDataPreprocessor: invalid pitch limit range");
        }
    }

    // 当前标定默认值（LinearParams / PitchLimitParams 的默认成员初始化器）
    static LinearParams defaultParams() { return LinearParams{}; }
    static PitchLimitParams defaultPitchLimitParams() { return PitchLimitParams{}; }

    // ── 发送包预处理 ──
    // 线性映射 pitch_target_angle；若启用 pitch 限幅，再 clamp 到 [min, max]。
    mcu::SendPacket processSend(const mcu::SendPacket& packet);

    // ── 接收包预处理 ──
    // yaw_angle = yaw_scale * 原始值；若启用解卷绕，再转换为连续多圈值。
    mcu::ReceivePacket processReceive(const mcu::ReceivePacket& packet);

    // 清除解卷绕状态（重连/复位时调用）；关闭解卷绕时无影响。
    void resetYawUnwrap();

private:
    // 单圈角度 -> 连续多圈值。只维护整数圈数与上一帧原始值，
    // 输出 = 当前原始值 + 圈数 * 2π，避免逐帧累加带来的浮点漂移。
    double unwrapYaw(double yaw);

    LinearParams params_;
    PitchLimitParams pitch_limit_;

    // ── 解卷绕状态（仅 params_.yaw_unwrap_enabled=true 时使用）──
    bool   yaw_unwrap_initialized_ = false;
    double yaw_last_wrapped_ = 0.0;
    std::int64_t yaw_turns_ = 0;
    double yaw_unwrapped_ = 0.0;
};

} // namespace tcs
