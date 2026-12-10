#pragma once

#include "tcs/communication/Protocol.hpp"

namespace tcs {

// 输入为通过 CRC 校验的报文，输出为原安装坐标系的数据；crc32 保留接收值。
// enabled=true: 按 IMU 绕 Y 轴旋转 180° 反装做安装补偿（gx/gz、ax/az 取反，
//   euler_roll 加 π 并归一化；其余字段原样保留）。
// enabled=false: 标准安装，数据原样返回。
// 该开关为运行时参数，由 RobotController / RobotCommunication / ImuCommunication
// 的构造参数逐层传入。
imu::ReceivePacket compensateImuMount(const imu::ReceivePacket& packet, bool enabled);

} // namespace tcs
