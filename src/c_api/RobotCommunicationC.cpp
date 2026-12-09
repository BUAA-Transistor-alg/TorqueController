// RobotCommunicationC.cpp — C API 实现，通过 memcpy 在 C/C++ 类型间转换
//
// 注意（与其他源文件不同）: 本文件是 **C ABI 实现**，所有 tcs_* 导出函数必须
// 保持 C 链接名并留在全局命名空间，因此**不**把本文件包进 namespace tcs；
// 用到的 C++ 类型一律写成 tcs::... 全限定名（与 C 类型 Tcs..._C 明确区分）。

#include "tcs/c_api/RobotCommunicationC.h"
#include "tcs/communication/Communications.hpp"
#include "tcs/mpc/mpc_controller.h"
#include "tcs/mpc/yaw_mpc_controller.h"
#include "tcs/mpc/mcu_mpc_controller.h"
#include <cstring>
#include <new>
#include <algorithm>
#include <memory>
#include <stdexcept>
#include <nlohmann/json.hpp>

// ============================================================================
// 编译期验证：C 结构体与 C++ 结构体逐字段偏移一致
// ============================================================================
#define TCS_ASSERT_OFFSET(CType, CppType, field) \
    static_assert(offsetof(CType, field) == offsetof(CppType, field), "offset mismatch: " #field)

TCS_ASSERT_OFFSET(TcsMcuSendPacket_C, tcs::mcu::SendPacket, frame_header1);
TCS_ASSERT_OFFSET(TcsMcuSendPacket_C, tcs::mcu::SendPacket, frame_header2);
TCS_ASSERT_OFFSET(TcsMcuSendPacket_C, tcs::mcu::SendPacket, protocol_version);
TCS_ASSERT_OFFSET(TcsMcuSendPacket_C, tcs::mcu::SendPacket, data_size);
TCS_ASSERT_OFFSET(TcsMcuSendPacket_C, tcs::mcu::SendPacket, auto_aim_enable);
TCS_ASSERT_OFFSET(TcsMcuSendPacket_C, tcs::mcu::SendPacket, fire);
TCS_ASSERT_OFFSET(TcsMcuSendPacket_C, tcs::mcu::SendPacket, pitch_target_angle);
TCS_ASSERT_OFFSET(TcsMcuSendPacket_C, tcs::mcu::SendPacket, yaw_torque_only_mode);
TCS_ASSERT_OFFSET(TcsMcuSendPacket_C, tcs::mcu::SendPacket, yaw_target_angle);
TCS_ASSERT_OFFSET(TcsMcuSendPacket_C, tcs::mcu::SendPacket, yaw_target_velocity);
TCS_ASSERT_OFFSET(TcsMcuSendPacket_C, tcs::mcu::SendPacket, yaw_torque);
TCS_ASSERT_OFFSET(TcsMcuSendPacket_C, tcs::mcu::SendPacket, crc8);

TCS_ASSERT_OFFSET(TcsMcuReceivePacket_C, tcs::mcu::ReceivePacket, frame_header1);
TCS_ASSERT_OFFSET(TcsMcuReceivePacket_C, tcs::mcu::ReceivePacket, frame_header2);
TCS_ASSERT_OFFSET(TcsMcuReceivePacket_C, tcs::mcu::ReceivePacket, protocol_version);
TCS_ASSERT_OFFSET(TcsMcuReceivePacket_C, tcs::mcu::ReceivePacket, data_size);
TCS_ASSERT_OFFSET(TcsMcuReceivePacket_C, tcs::mcu::ReceivePacket, bullet_velocity);
TCS_ASSERT_OFFSET(TcsMcuReceivePacket_C, tcs::mcu::ReceivePacket, pitch_angle);
TCS_ASSERT_OFFSET(TcsMcuReceivePacket_C, tcs::mcu::ReceivePacket, yaw_angle);
TCS_ASSERT_OFFSET(TcsMcuReceivePacket_C, tcs::mcu::ReceivePacket, yaw_omega);
TCS_ASSERT_OFFSET(TcsMcuReceivePacket_C, tcs::mcu::ReceivePacket, chassis_imu_yaw);
TCS_ASSERT_OFFSET(TcsMcuReceivePacket_C, tcs::mcu::ReceivePacket, chassis_imu_omega);
TCS_ASSERT_OFFSET(TcsMcuReceivePacket_C, tcs::mcu::ReceivePacket, mark);
TCS_ASSERT_OFFSET(TcsMcuReceivePacket_C, tcs::mcu::ReceivePacket, color);
TCS_ASSERT_OFFSET(TcsMcuReceivePacket_C, tcs::mcu::ReceivePacket, auto_aim_switch);
TCS_ASSERT_OFFSET(TcsMcuReceivePacket_C, tcs::mcu::ReceivePacket, yaw_temperature);
TCS_ASSERT_OFFSET(TcsMcuReceivePacket_C, tcs::mcu::ReceivePacket, fold);
TCS_ASSERT_OFFSET(TcsMcuReceivePacket_C, tcs::mcu::ReceivePacket, crc8);

static_assert(sizeof(TcsMcuSendPacket_C)    == sizeof(tcs::mcu::SendPacket),    "McuSendPacket size mismatch");
static_assert(sizeof(TcsMcuReceivePacket_C) == sizeof(tcs::mcu::ReceivePacket), "McuReceivePacket size mismatch");
static_assert(sizeof(TcsImuSendPacket_C)    == sizeof(tcs::imu::SendPacket),    "ImuSendPacket size mismatch");
static_assert(sizeof(TcsImuReceivePacket_C) == sizeof(tcs::imu::ReceivePacket), "ImuReceivePacket size mismatch");

// ============================================================================
// 内部实现：持有 RobotCommunication 实例
// ============================================================================
struct TcsRobotCommHandle {
    tcs::RobotCommunication impl;
};

static tcs::MPCController::Parameters modelParameters(const TcsTwoInertiaParams_C* source) {
    if (!source) throw std::invalid_argument("双惯量参数指针不能为空");
    tcs::MPCController::Parameters result;
    static_assert(sizeof(result) == sizeof(*source));
    std::memcpy(&result, source, sizeof(result));
    return result;
}

// 离线接口保存重建求解器所需参数，以及最近一次头部参考/预测。
struct TcsOfflineMpc {
    double dt, max_torque, max_torque_rate, Q, R, Rd, smooth_eps;
    int N, max_iter;
    tcs::MPCController::Parameters parameters;
    std::unique_ptr<tcs::MPCController> controller;
    std::vector<double> reference, prediction;

    void reset() {
        controller = std::make_unique<tcs::MPCController>(dt, N, max_torque,
            max_torque_rate, Q, R, Rd, max_iter, smooth_eps, 0.01, parameters);
        reference.clear();
        prediction.clear();
    }
};

// ============================================================================
// 辅助转换函数
// ============================================================================
static inline void copyToCpp(const TcsMcuSendPacket_C& src, tcs::mcu::SendPacket& dst) {
    std::memcpy(&dst, &src, sizeof(src));
}
static inline void copyToC(const tcs::mcu::ReceivePacket& src, TcsMcuReceivePacket_C& dst) {
    std::memcpy(&dst, &src, sizeof(src));
}
static inline void copyToCpp(const TcsImuSendPacket_C& src, tcs::imu::SendPacket& dst) {
    std::memcpy(&dst, &src, sizeof(src));
}
static inline void copyToC(const tcs::imu::ReceivePacket& src, TcsImuReceivePacket_C& dst) {
    std::memcpy(&dst, &src, sizeof(src));
}

// ============================================================================
// API 实现
// ============================================================================

extern "C" {

TcsTwoInertiaParams_C tcs_two_inertia_default_params(void) {
    const auto parameters = tcs::MPCController::defaultParameters();
    TcsTwoInertiaParams_C result;
    static_assert(sizeof(result) == sizeof(parameters));
    std::memcpy(&result, &parameters, sizeof(result));
    return result;
}

TcsRobotCommHandle* tcs_robot_comm_create(void) {
    return new (std::nothrow) TcsRobotCommHandle;
}

void tcs_robot_comm_destroy(TcsRobotCommHandle* handle) {
    delete handle;
}

TcsRobotLatestData_C tcs_robot_comm_get_latest_data(TcsRobotCommHandle* handle) {
    TcsRobotLatestData_C result{};
    if (!handle) return result;

    auto data = handle->impl.getLatestData();

    result.imu_valid = data.imu_valid;
    result.mcu_valid = data.mcu_valid;

    if (data.imu_valid)
        copyToC(data.imu_packet, result.imu_packet);
    if (data.mcu_valid)
        copyToC(data.mcu_packet, result.mcu_packet);

    return result;
}

TcsRobotFusedData_C tcs_robot_comm_get_fused_data(TcsRobotCommHandle* handle) {
    TcsRobotFusedData_C result{};
    if (!handle) return result;

    auto f = handle->impl.getFused();

    result.valid             = f.valid;
    result.yaw_pos           = f.yaw_pos;
    result.yaw_rate          = f.yaw_rate;
    result.chassis_yaw       = f.chassis_yaw;
    result.chassis_pitch     = f.chassis_pitch;
    result.chassis_roll      = f.chassis_roll;
    result.imu_yaw_unwrapped = handle->impl.imuYawUnwrapped();

    return result;
}

TcsRobotStrictPose_C tcs_robot_comm_get_strict_pose(TcsRobotCommHandle* handle) {
    TcsRobotStrictPose_C result{};
    if (!handle) return result;

    auto sp = handle->impl.getStrictPose();

    result.imu_euler_yaw    = sp.imu_euler_yaw;
    result.imu_euler_pitch  = sp.imu_euler_pitch;
    result.imu_euler_roll   = sp.imu_euler_roll;
    result.yaw_pos          = sp.yaw_pos;
    result.pitch_angle      = sp.pitch_angle;
    result.chassis_yaw      = sp.chassis_yaw;
    result.chassis_pitch    = sp.chassis_pitch;
    result.chassis_roll     = sp.chassis_roll;

    return result;
}

bool tcs_robot_comm_send_to_mcu(TcsRobotCommHandle* handle, const TcsMcuSendPacket_C* packet) {
    if (!handle || !packet) return false;

    tcs::mcu::SendPacket cpp_pkt;
    copyToCpp(*packet, cpp_pkt);

    return handle->impl.sendToMcu(cpp_pkt);
}

bool tcs_robot_comm_send_to_imu(TcsRobotCommHandle* handle, const TcsImuSendPacket_C* packet) {
    if (!handle || !packet) return false;

    tcs::imu::SendPacket cpp_pkt;
    copyToCpp(*packet, cpp_pkt);
    return handle->impl.sendToImu(cpp_pkt);
}

void tcs_robot_comm_stop(TcsRobotCommHandle* handle) {
    if (handle)
        handle->impl.stop();
}

void tcs_robot_comm_recording(TcsRobotCommHandle* handle, bool enabled) {
    if (!handle) throw std::invalid_argument("通信句柄不能为空");
    handle->impl.setMcuRecordingEnabled(enabled);
    handle->impl.setImuRecordingEnabled(enabled);
}

char* tcs_robot_comm_take_records(TcsRobotCommHandle* handle) {
    if (!handle) throw std::invalid_argument("通信句柄不能为空");
    const auto mcu = handle->impl.takeMcuRecords();
    const auto imu = handle->impl.takeImuRecords();
    if (mcu.dropped_samples || imu.dropped_samples) throw std::runtime_error("采集接收队列发生丢包");
    using Json = nlohmann::json;
    Json records = Json::array();
    const auto stamp = [](auto time) {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(time.time_since_epoch()).count();
    };
    const auto imu_packet = [](const auto& p) {
        return Json{{"gx", p.gx}, {"gy", p.gy}, {"gz", p.gz},
            {"ax", p.ax}, {"ay", p.ay}, {"az", p.az}, {"euler_yaw", p.euler_yaw},
            {"euler_pitch", p.euler_pitch}, {"euler_roll", p.euler_roll},
            {"dt_one_tenth_ms", p.dt_one_tenth_ms}, {"crc32", p.crc32}};
    };
    for (const auto& s : mcu.samples) {
        const auto& p = s.packet;
        records.push_back({{"kind", "mcu"}, {"sample_id", s.sample_id}, {"received_at_ns", stamp(s.received_at)},
            {"packet", {{"yaw_angle", p.yaw_angle}, {"yaw_omega", p.yaw_omega}, {"pitch_angle", p.pitch_angle},
                {"chassis_imu_yaw", p.chassis_imu_yaw}, {"chassis_imu_omega", p.chassis_imu_omega},
                {"yaw_temperature", p.yaw_temperature}, {"auto_aim_switch", p.auto_aim_switch},
                {"fold", p.fold}, {"crc8", p.crc8}}}});
    }
    for (const auto& s : imu.samples)
        records.push_back({{"kind", "imu"}, {"sample_id", s.sample_id}, {"received_at_ns", stamp(s.received_at)},
            {"packet", imu_packet(s.packet)}, {"mount_compensated", imu_packet(s.compensated_packet)}});
    const auto serialized = records.dump();
    auto* result = new char[serialized.size()+1];
    std::memcpy(result, serialized.c_str(), serialized.size()+1);
    return result;
}

void tcs_robot_comm_free_records(char* records) { delete[] records; }

// ============================================================================
// 实车 MPC 控制器 C API（替代旧 mpc_c_api）
// ============================================================================

TcsYawMpcHandle_C tcs_yaw_mpc_create(TcsRobotCommHandle* comm, double dt_control, int N,
                              double max_torque, double max_torque_rate,
                              double Q, double R, double Rd, int max_iter,
                              double smooth_eps, const TcsTwoInertiaParams_C* parameters) {
    if (!comm) return nullptr;
    return static_cast<TcsYawMpcHandle_C>(new tcs::YawMpcController(
        &comm->impl, dt_control, N, max_torque, max_torque_rate,
        Q, R, Rd, max_iter, /*integral_gain=*/0.01, smooth_eps, modelParameters(parameters)));
}

void tcs_yaw_mpc_destroy(TcsYawMpcHandle_C handle) {
    delete static_cast<tcs::YawMpcController*>(handle);
}

TcsYawMpcStepResult_C tcs_yaw_mpc_step(TcsYawMpcHandle_C handle, double target_yaw) {
    TcsYawMpcStepResult_C out{};
    if (!handle) return out;
    auto r = static_cast<tcs::YawMpcController*>(handle)->step(target_yaw);
    out.yaw_target_angle    = r.yaw_target_angle;
    out.yaw_target_velocity = r.yaw_target_velocity;
    out.yaw_torque          = r.yaw_torque;
    out.delayed_target      = r.delayed_target;
    return out;
}

// ============================================================================
// 实车 MCU 控制封装 C API（设置 + 后台发送线程，周期默认 100Hz）
// ============================================================================

TcsMcuMpcHandle_C tcs_mcu_mpc_create(TcsRobotCommHandle* comm, double dt_control, int N,
                              double max_torque, double max_torque_rate,
                              double Q, double R, double Rd, int max_iter,
                              double smooth_eps, const TcsTwoInertiaParams_C* parameters) {
    if (!comm) return nullptr;
    auto ctl = std::make_unique<tcs::McuMpcController>(
        &comm->impl, dt_control, N, max_torque, max_torque_rate,
        Q, R, Rd, max_iter, /*integral_gain=*/0.01, /*loop_period=*/0.01,
        smooth_eps, modelParameters(parameters));
    ctl->start();
    return static_cast<TcsMcuMpcHandle_C>(ctl.release());
}

void tcs_mcu_mpc_destroy(TcsMcuMpcHandle_C handle) {
    delete static_cast<tcs::McuMpcController*>(handle);   // 析构内 stop + join
}

void tcs_mcu_mpc_step(TcsMcuMpcHandle_C handle,
                  uint8_t auto_aim_enable, uint8_t yaw_torque_only_mode,
                  double target_yaw, float pitch_target_angle, uint8_t fire) {
    if (!handle) return;
    static_cast<tcs::McuMpcController*>(handle)->set(
        auto_aim_enable != 0, yaw_torque_only_mode != 0, target_yaw,
        pitch_target_angle, fire != 0);
}

TcsMcuMpcState_C tcs_mcu_mpc_get_state(TcsMcuMpcHandle_C handle) {
    TcsMcuMpcState_C out{};
    if (!handle) return out;
    auto s = static_cast<tcs::McuMpcController*>(handle)->state();
    out.yaw_target_angle    = s.yaw_target_angle;
    out.yaw_target_velocity = s.yaw_target_velocity;
    out.yaw_torque          = s.yaw_torque;
    out.delayed_target      = s.delayed_target;
    return out;
}

// ============================================================================
// 双惯量纯求解器（不依赖通信，显式接收机械状态和提交时间）
// ============================================================================

TcsMpcControllerHandle_C tcs_mpc_controller_create(double dt_control,
                                            double max_torque, double max_torque_rate,
                                            int N, double Q, double R, double Rd, int max_iter,
                                            double smooth_eps, const TcsTwoInertiaParams_C* parameters) {
    auto handle = std::make_unique<TcsOfflineMpc>();
    handle->dt = dt_control; handle->N = N;
    handle->max_torque = max_torque; handle->max_torque_rate = max_torque_rate;
    handle->Q = Q; handle->R = R; handle->Rd = Rd;
    handle->max_iter = max_iter; handle->smooth_eps = smooth_eps;
    handle->parameters = modelParameters(parameters);
    handle->reset();
    return handle.release();
}

void tcs_mpc_controller_destroy(TcsMpcControllerHandle_C handle) {
    delete static_cast<TcsOfflineMpc*>(handle);
}

TcsMpcStepResult_C tcs_mpc_controller_step(TcsMpcControllerHandle_C handle,
                                    const TcsMpcState_C* state,
                                    const double* theta_ref, int ref_len) {
    TcsMpcStepResult_C out{};
    if (!handle || !state || !theta_ref) throw std::invalid_argument("双惯量求解接口指针不能为空");
    auto& solver = *static_cast<TcsOfflineMpc*>(handle);
    if (ref_len != solver.N) throw std::invalid_argument("头部参考长度与预测窗口不符");
    tcs::MPCController::Estimate estimate;
    std::copy_n(state->motion, 4, estimate.motion.begin());
    estimate.disturbance = state->disturbance;
    estimate.chassis_acceleration = state->chassis_acceleration;
    estimate.time = std::chrono::steady_clock::time_point(std::chrono::duration_cast<
        std::chrono::steady_clock::duration>(std::chrono::nanoseconds(state->time_ns)));
    solver.reference.assign(theta_ref, theta_ref + ref_len);
    const auto result = solver.controller->step(estimate, solver.reference);
    solver.prediction = result.head_prediction;
    out.torque = result.torque;
    out.theta = result.next[0];
    out.omega = result.next[1];
    return out;
}

void tcs_mpc_controller_command_sent(TcsMpcControllerHandle_C handle, double torque, int64_t time_ns) {
    if (!handle) throw std::invalid_argument("双惯量求解器句柄不能为空");
    const auto time = std::chrono::steady_clock::time_point(std::chrono::duration_cast<
        std::chrono::steady_clock::duration>(std::chrono::nanoseconds(time_ns)));
    static_cast<TcsOfflineMpc*>(handle)->controller->commandSent(torque, time);
}

int tcs_mpc_controller_get_last_ref(TcsMpcControllerHandle_C handle, double* out, int max_len) {
    if (!handle || !out || max_len <= 0) return 0;
    const auto& ref = static_cast<TcsOfflineMpc*>(handle)->reference;
    int n = static_cast<int>(std::min<size_t>(ref.size(), static_cast<size_t>(max_len)));
    std::memcpy(out, ref.data(), sizeof(double) * n);
    return n;
}

int tcs_mpc_controller_get_last_pred(TcsMpcControllerHandle_C handle, double* out, int max_len) {
    if (!handle || !out || max_len <= 0) return 0;
    const auto& pred = static_cast<TcsOfflineMpc*>(handle)->prediction;
    int n = static_cast<int>(std::min<size_t>(pred.size(), static_cast<size_t>(max_len)));
    std::memcpy(out, pred.data(), sizeof(double) * n);
    return n;
}

void tcs_mpc_controller_reset(TcsMpcControllerHandle_C handle) {
    if (!handle) return;
    static_cast<TcsOfflineMpc*>(handle)->reset();
}

} // extern "C"
