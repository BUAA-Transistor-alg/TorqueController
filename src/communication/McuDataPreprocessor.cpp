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
    result.yaw_angle   = params_.yaw_scale * packet.yaw_angle;                              // 编码器值 → 弧度
    return result;
}

} // namespace tcs
