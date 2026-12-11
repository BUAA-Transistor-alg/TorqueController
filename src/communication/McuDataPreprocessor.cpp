#include "tcs/communication/McuDataPreprocessor.h"
#include <algorithm>
#include <cmath>

namespace tcs {

mcu::SendPacket McuDataPreprocessor::processSend(const mcu::SendPacket& packet) {
    mcu::SendPacket result = packet;
    result.pitch_target_angle = params_.send_pitch_scale * packet.pitch_target_angle + params_.send_pitch_offset; // imu_euler_pitch → pitch_target_angle
    if (pitch_limit_.enabled) {
        // 线性映射后再做输出限位，避免标定外推/目标超程把 pitch 指令打到机械限位。
        result.pitch_target_angle = std::clamp(
            result.pitch_target_angle,
            static_cast<float>(pitch_limit_.min),
            static_cast<float>(pitch_limit_.max));
    }
    return result;
}

mcu::ReceivePacket McuDataPreprocessor::processReceive(const mcu::ReceivePacket& packet) {
    mcu::ReceivePacket result = packet;
    result.pitch_angle = params_.recv_pitch_scale * packet.pitch_angle + params_.recv_pitch_offset;             // mcu_pitch_angle → imu_euler_pitch

    const double yaw = params_.yaw_scale * packet.yaw_angle;   // 编码器值 → 弧度
    result.yaw_angle = params_.yaw_unwrap_enabled ? unwrapYaw(yaw) : yaw;
    return result;
}

void McuDataPreprocessor::resetYawUnwrap() {
    yaw_unwrap_initialized_ = false;
    yaw_last_wrapped_ = 0.0;
    yaw_turns_ = 0;
    yaw_unwrapped_ = 0.0;
}

double McuDataPreprocessor::unwrapYaw(double yaw) {
    constexpr double two_pi = 2.0 * M_PI;

    if (!yaw_unwrap_initialized_) {
        yaw_unwrap_initialized_ = true;
        yaw_last_wrapped_ = yaw;
        yaw_turns_ = 0;
        yaw_unwrapped_ = yaw;
        return yaw_unwrapped_;
    }

    const double diff = yaw - yaw_last_wrapped_;
    const double delta = std::remainder(diff, two_pi);   // 最短角度增量，(-π, π]
    // diff - delta 是 2π 的整数倍：用整数圈数维护，避免逐帧累加误差。
    const auto whole_turns =
        static_cast<std::int64_t>(std::llround((diff - delta) / two_pi));

    yaw_turns_ -= whole_turns;
    yaw_last_wrapped_ = yaw;
    // 始终由“当前原始值 + 整数圈数”重建，不对上一帧结果做累加。
    yaw_unwrapped_ = yaw + static_cast<double>(yaw_turns_) * two_pi;
    return yaw_unwrapped_;
}

} // namespace tcs
