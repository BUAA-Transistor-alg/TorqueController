#include "tcs/communication/McuDataPreprocessor.h"

#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace {

void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

bool near(float a, float b, float eps = 1e-6f) {
    return std::fabs(a - b) <= eps;
}

} // namespace

int main() {
    // 用可控的线性映射验证限幅只作用于映射后的输出：
    //   pitch_target_angle_out = 2 * pitch_target_angle_in + 0.5
    tcs::McuDataPreprocessor::LinearParams linear;
    linear.send_pitch_scale  = 2.0;
    linear.send_pitch_offset = 0.5;

    tcs::mcu::SendPacket packet{};

    // 默认参数：不启用限幅，范围 -1.1 ~ 0。
    {
        const tcs::McuDataPreprocessor::PitchLimitParams defaults{};
        check(!defaults.enabled, "PitchLimitParams 默认不启用");
        check(defaults.min == -1.1 && defaults.max == 0.0, "PitchLimitParams 默认范围 -1.1 ~ 0");

        tcs::McuDataPreprocessor preprocessor(linear);
        packet.pitch_target_angle = 10.0f;   // 映射后 20.5，不应被限幅
        check(near(preprocessor.processSend(packet).pitch_target_angle, 20.5f),
              "默认关闭限幅时映射值原样输出");
    }

    // 启用限幅：映射后超出 [-1.1, 0] 的值被 clamp。
    {
        tcs::McuDataPreprocessor preprocessor(
            linear, {true, -1.1, 0.0});

        packet.pitch_target_angle = 10.0f;   // 映射后 20.5 -> 0
        check(preprocessor.processSend(packet).pitch_target_angle == 0.0f,
              "启用限幅时上限生效");

        packet.pitch_target_angle = -10.0f;  // 映射后 -19.5 -> -1.1
        check(near(preprocessor.processSend(packet).pitch_target_angle, -1.1f),
              "启用限幅时下限生效");

        packet.pitch_target_angle = -0.5f;   // 映射后 -0.5，位于范围内
        check(near(preprocessor.processSend(packet).pitch_target_angle, -0.5f),
              "范围内输出不受影响");
    }

    // 自定义限幅范围。
    {
        tcs::McuDataPreprocessor preprocessor(
            linear, {true, -0.3, -0.2});
        packet.pitch_target_angle = -0.25f;  // 映射后 0.0 -> 上限 -0.2
        check(near(preprocessor.processSend(packet).pitch_target_angle, -0.2f),
              "自定义限幅范围生效");
    }

    // 非法范围在构造时抛异常。
    {
        bool thrown = false;
        try {
            tcs::McuDataPreprocessor invalid(linear, {true, 1.0, -1.0});
            (void)invalid;
        } catch (const std::invalid_argument&) {
            thrown = true;
        }
        check(thrown, "min > max 时构造抛 invalid_argument");
    }

    // receive 路径不受 pitch 输出限幅影响。
    {
        tcs::McuDataPreprocessor preprocessor(linear, {true, -1.1, 0.0});
        tcs::mcu::ReceivePacket rx{};
        rx.pitch_angle = 0.5f;
        rx.yaw_angle = 1.25;
        const auto processed = preprocessor.processReceive(rx);
        check(near(processed.pitch_angle,
                   static_cast<float>(linear.recv_pitch_scale * 0.5f + linear.recv_pitch_offset)),
              "processReceive 仍按接收映射处理");
        check(std::fabs(processed.yaw_angle - 1.25 * linear.yaw_scale) < 1e-12,
              "processReceive 按 yaw_scale 转换 yaw_angle");

        tcs::McuDataPreprocessor::LinearParams custom_yaw = linear;
        custom_yaw.yaw_scale = 0.5;
        tcs::McuDataPreprocessor custom_preprocessor(custom_yaw);
        check(std::fabs(custom_preprocessor.processReceive(rx).yaw_angle - 0.625) < 1e-12,
              "yaw_scale 构造参数生效");

        check(std::fabs(tcs::McuDataPreprocessor::LinearParams{}.yaw_scale -
                        2.0 * M_PI / 8192.0) < 1e-15,
              "yaw_scale 默认值为 2π/8192");
    }

    std::puts("MCU 预处理 pitch 输出限幅验证通过");
}
