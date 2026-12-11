#include "tcs/communication/McuDataPreprocessor.h"

#include <algorithm>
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

    // yaw 解卷绕：默认关闭；开启后跨 2π 仍连续，wrap 回来后与单圈原始值一致。
    {
        tcs::McuDataPreprocessor::LinearParams unwrap = linear;
        unwrap.yaw_scale = 1.0;   // 输入直接是单圈 rad
        check(!unwrap.yaw_unwrap_enabled, "默认关闭 yaw 解卷绕");

        unwrap.yaw_unwrap_enabled = true;
        tcs::McuDataPreprocessor preprocessor(unwrap);

        constexpr double two_pi = 2.0 * M_PI;
        double max_expected_error = 0.0;
        double max_wrap_error = 0.0;
        // 正向旋转约 51 圈，每帧 0.1 rad，模拟 [0, 2π) 单圈值反复回绕。
        for (int i = 0; i < 3200; ++i) {
            const double single_turn = std::fmod(i * 0.1, two_pi);
            tcs::mcu::ReceivePacket pkt{};
            pkt.yaw_angle = single_turn;
            const double unwrapped = preprocessor.processReceive(pkt).yaw_angle;
            max_expected_error = std::max(max_expected_error,
                                          std::fabs(unwrapped - i * 0.1));
            max_wrap_error = std::max(
                max_wrap_error,
                std::fabs(std::remainder(unwrapped, two_pi) -
                          std::remainder(single_turn, two_pi)));
        }
        check(max_expected_error < 1e-9, "解卷绕后多圈值连续");
        check(max_wrap_error < 1e-12, "解卷绕值 wrap 回来无累计误差");

        // 反向旋转：圈数应递减。
        tcs::McuDataPreprocessor reverse(unwrap);
        double max_reverse_error = 0.0;
        for (int i = 0; i < 100; ++i) {
            double single_turn = std::fmod(-i * 0.1, two_pi);
            if (single_turn < 0.0) single_turn += two_pi;
            tcs::mcu::ReceivePacket pkt{};
            pkt.yaw_angle = single_turn;
            const double unwrapped = reverse.processReceive(pkt).yaw_angle;
            max_reverse_error = std::max(max_reverse_error,
                                         std::fabs(unwrapped - (-i * 0.1)));
        }
        check(max_reverse_error < 1e-9, "反向旋转解卷绕正确");
    }

    std::puts("MCU 预处理验证通过（pitch 限幅 / yaw_scale / yaw 解卷绕）");
}
