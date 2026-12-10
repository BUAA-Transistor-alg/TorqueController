#include "tcs/communication/ImuMountCompensation.h"

#include <Eigen/Geometry>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace {

constexpr double pi = 3.14159265358979323846;

void check(bool condition) {
    if (!condition) throw std::runtime_error("IMU 安装补偿验证失败");
}

Eigen::Matrix3d rotation(const tcs::imu::ReceivePacket& packet) {
    return (Eigen::AngleAxisd(packet.euler_yaw, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(packet.euler_pitch, Eigen::Vector3d::UnitX()) *
            Eigen::AngleAxisd(packet.euler_roll, Eigen::Vector3d::UnitY())).toRotationMatrix();
}

// 安装补偿只改变运动学/动力学量，报文元数据与 gy/ay/yaw/pitch 必须原样保留。
void checkMetadataPreserved(const tcs::imu::ReceivePacket& in,
                            const tcs::imu::ReceivePacket& out) {
    check(out.frame_header1 == in.frame_header1 &&
          out.frame_header2 == in.frame_header2 &&
          out.frame_header3 == in.frame_header3 &&
          out.data_size == in.data_size &&
          out.dt_one_tenth_ms == in.dt_one_tenth_ms &&
          out.crc32 == in.crc32);
    check(out.gy == in.gy && out.ay == in.ay);
    check(out.euler_yaw == in.euler_yaw && out.euler_pitch == in.euler_pitch);
}

} // namespace

int main() {
    const Eigen::Matrix3d mount =
        Eigen::AngleAxisd(pi, Eigen::Vector3d::UnitY()).toRotationMatrix();
    for (double yaw : {-pi, -0.7, 0.0, 1.2, pi}) {
        for (double pitch : {-pi / 2, -0.3, 0.0, 0.6, pi / 2}) {
            for (double roll : {-4 * pi, -pi, -0.4, 0.0, 0.9, pi, 4 * pi}) {
                tcs::imu::ReceivePacket packet{};
                packet.data_size = 52;
                packet.gx = 1.25f; packet.gy = -2.5f; packet.gz = 3.75f;
                packet.ax = -4.5f; packet.ay = 5.25f; packet.az = -9.8f;
                packet.euler_yaw = yaw;
                packet.euler_pitch = pitch;
                packet.euler_roll = roll;
                packet.dt_one_tenth_ms = 10;
                packet.crc32 = 0x12345678;

                // 开关关闭（标准安装）：数据必须原样返回。
                const auto standard = tcs::compensateImuMount(packet, false);
                check(standard.gx == packet.gx && standard.gz == packet.gz);
                check(standard.ax == packet.ax && standard.az == packet.az);
                check(standard.euler_roll == packet.euler_roll);
                checkMetadataPreserved(packet, standard);
                check(rotation(standard).isApprox(rotation(packet), 1e-12));

                // 开关打开（IMU 绕 Y 轴旋转 180° 反装）：右乘 Ry(π)。
                const auto flipped = tcs::compensateImuMount(packet, true);
                check(rotation(flipped).isApprox(rotation(packet) * mount, 1e-12));
                check(flipped.gx == -packet.gx && flipped.gz == -packet.gz);
                check(flipped.ax == -packet.ax && flipped.az == -packet.az);
                check(flipped.euler_roll > -pi && flipped.euler_roll <= pi);
                checkMetadataPreserved(packet, flipped);

                // 补偿对合：再补偿一次应还原原始报文。
                const auto restored = tcs::compensateImuMount(flipped, true);
                check(rotation(restored).isApprox(rotation(packet), 1e-12));
                check(restored.gx == packet.gx && restored.gz == packet.gz);
                check(restored.ax == packet.ax && restored.az == packet.az);
                // roll 等价于模 2π：多圈输入会被归一化，不要求逐位相等。
                check(std::abs(std::remainder(restored.euler_roll - packet.euler_roll,
                                              2.0 * pi)) < 1e-12);
            }
        }
    }
    std::printf("IMU 安装补偿验证通过（标准安装 / Y 180° 反装两种运行时开关）\n");
}
