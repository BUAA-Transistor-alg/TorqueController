// RobotCommunicationC.h — RobotCommunication 的 C 语言 API
//
// 使用方式（Python ctypes / C 程序）:
//   1. tcs_robot_comm_create() 创建句柄
//   2. tcs_robot_comm_get_latest_data() 获取最新 IMU + MCU 数据
//   3. tcs_robot_comm_send_to_mcu / send_to_imu 发送数据
//   4. tcs_robot_comm_destroy() 销毁
//
// 协议包使用 #pragma pack(1)，与 Protocol.hpp 内存布局一致；聚合记录使用自然内存布局。

#ifndef TCS_ROBOT_COMMUNICATION_C_H
#define TCS_ROBOT_COMMUNICATION_C_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// C 兼容的数据包结构体（与 Protocol.hpp 中的 C++ 版本内存布局一致）
// ============================================================================

#pragma pack(push, 1)

// ── MCU 发送包 ──
typedef struct {
    uint8_t frame_header1;       // = 0x42
    uint8_t frame_header2;       // = 0x52
    uint8_t protocol_version;    // = 0x02
    uint8_t data_size;           // = 23
    uint8_t auto_aim_enable;
    uint8_t fire;
    float   pitch_target_angle;
    uint8_t yaw_torque_only_mode;
    double  yaw_target_angle;
    float   yaw_target_velocity;
    float   yaw_torque;
    uint8_t crc8;
} TcsMcuSendPacket_C;

// ── MCU 接收包 ──
typedef struct {
    uint8_t frame_header1;       // = 0x42
    uint8_t frame_header2;       // = 0x52
    uint8_t protocol_version;    // = 0x02
    uint8_t data_size;
    float   bullet_velocity;
    float   pitch_angle;
    double  yaw_angle;           // 编码器角度 (rad)，不限位
    float   yaw_omega;
    float   chassis_imu_yaw;
    float   chassis_imu_omega;
    uint8_t mark;
    uint8_t color;
    uint8_t auto_aim_switch;
    uint8_t yaw_temperature;     // yaw轴电机温度
    uint8_t fold;                // 0 表示云台折叠，1 表示云台升起
    uint8_t crc8;
} TcsMcuReceivePacket_C;

// ── IMU 发送包 ──
typedef struct {
    uint8_t  frame_header1;      // = 0xA7
    uint8_t  frame_header2;      // = 0xB6
    uint8_t  frame_header3;      // = 0xC5
    uint8_t  data_size;          // = 0
    uint32_t crc32;
} TcsImuSendPacket_C;

// ── IMU 接收包 ──
typedef struct {
    uint8_t  frame_header1;      // = 0xA7
    uint8_t  frame_header2;      // = 0xB6
    uint8_t  frame_header3;      // = 0xC5
    uint8_t  data_size;
    float    gx;
    float    gy;
    float    gz;
    float    ax;
    float    ay;
    float    az;
    double   euler_yaw;
    double   euler_pitch;
    double   euler_roll;
    uint32_t dt_one_tenth_ms;
    uint32_t crc32;
} TcsImuReceivePacket_C;

#pragma pack(pop)

// ── 聚合数据 ──
typedef struct {
    bool              imu_valid;
    TcsImuReceivePacket_C imu_packet;
    bool              mcu_valid;
    TcsMcuReceivePacket_C mcu_packet;
} TcsRobotLatestData_C;

// 原始接收记录按独立采样时刻保存；MCU 同时给出默认标定后的数据。
#define TCS_RECEIVE_RECORD_CAPACITY 4096
typedef struct {
    uint64_t sample_id;
    int64_t received_at_ns;
    TcsImuReceivePacket_C packet;
    TcsImuReceivePacket_C mount_compensated;
} TcsImuReceiveRecord_C;

typedef struct {
    uint64_t sample_id;
    int64_t received_at_ns;
    TcsMcuReceivePacket_C packet;
    TcsMcuReceivePacket_C processed;
} TcsMcuReceiveRecord_C;

// ── 编译配置选定的融合输出，保留原始头部 IMU 测量字段 ──
typedef struct {
    bool   valid;                // 所选融合分支已就绪
    double yaw_pos;              // yaw 关节解卷绕位置 (rad, 多圈)
    double yaw_rate;             // yaw 关节速度 (rad/s)
    double chassis_yaw;          // 底盘 world 系 yaw（解卷绕）
    double chassis_pitch;        // 底盘 world 系 pitch (rad)
    double chassis_roll;         // 底盘 world 系 roll (rad)
    double imu_yaw_unwrapped;    // IMU euler yaw 解卷绕 (rad)
} TcsRobotFusedData_C;

// ── 严格反解数据包（独立输出）──
// 所有角度 wrap 到 (-π, π]；始终有效，缺失数据以 0 参与；
// 保证 R_imu = R_chassis·Rz(yaw_pos)·Rx(pitch_angle) 恒成立
typedef struct {
    double imu_euler_yaw;        // 反解输入：IMU 欧拉角（始终为 imu 传来数据）
    double imu_euler_pitch;
    double imu_euler_roll;
    double yaw_pos;              // 反解输入：yaw 关节位置（wrap 后）
    double pitch_angle;          // 反解输入：pitch 关节角（wrap 后）
    double chassis_yaw;          // 严格反解底盘欧拉角（wrap 后）
    double chassis_pitch;
    double chassis_roll;
} TcsRobotStrictPose_C;

// ── 不透明句柄 ──
typedef struct TcsRobotCommHandle TcsRobotCommHandle;

// ============================================================================
// API 函数
// ============================================================================

// 创建通信句柄（自动启动 IMU 和 MCU 的串口监听）
TcsRobotCommHandle* tcs_robot_comm_create(void);

// 销毁通信句柄
void tcs_robot_comm_destroy(TcsRobotCommHandle* handle);

// 获取最新 IMU 和 MCU 数据（MCU 接收数据会在此处做预处理）
TcsRobotLatestData_C tcs_robot_comm_get_latest_data(TcsRobotCommHandle* handle);

// 时间戳与接收记录使用同一个 C++ steady_clock。
int64_t tcs_steady_clock_now_ns(void);
bool tcs_robot_comm_set_recording(TcsRobotCommHandle* handle, bool enabled);
// 缓冲区容量至少为 TCS_RECEIVE_RECORD_CAPACITY；取出后清空对应接收队列。
bool tcs_robot_comm_take_imu_records(TcsRobotCommHandle* handle,
    TcsImuReceiveRecord_C* output, uint32_t capacity, uint32_t* count, uint64_t* dropped);
bool tcs_robot_comm_take_mcu_records(TcsRobotCommHandle* handle,
    TcsMcuReceiveRecord_C* output, uint32_t capacity, uint32_t* count, uint64_t* dropped);

// 获取融合输出（高频 yaw 位置/速度 + 底盘姿态）
TcsRobotFusedData_C tcs_robot_comm_get_fused_data(TcsRobotCommHandle* handle);

// 获取严格反解数据包（独立输出，始终有效）
TcsRobotStrictPose_C tcs_robot_comm_get_strict_pose(TcsRobotCommHandle* handle);

// 发送 MCU 数据（发送前做预处理）
bool tcs_robot_comm_send_to_mcu(TcsRobotCommHandle* handle, const TcsMcuSendPacket_C* packet);

// 发送 IMU 数据（无预处理）
bool tcs_robot_comm_send_to_imu(TcsRobotCommHandle* handle, const TcsImuSendPacket_C* packet);

// 停止通信
void tcs_robot_comm_stop(TcsRobotCommHandle* handle);

// ── yaw MPC 求解（参考序列 + 求解，不发送；返回将要发送的值）──
typedef void* TcsYawMpcHandle_C;

typedef struct {
    double yaw_target_angle;    // 预测位置 → 发送 yaw_target_angle (rad)
    double yaw_target_velocity; // 预测速度 → 发送 yaw_target_velocity (rad/s)
    double yaw_torque;          // 控制力矩 → 发送 yaw_torque (N·m)
    double delayed_target;      // 当前参考（延迟 dt*N 步的目标），供显示
} TcsYawMpcStepResult_C;

// 创建 yaw MPC 求解器（comm: tcs_robot_comm_create 返回的句柄）
// smooth_eps: 位置跟踪误差平滑绝对值常数 a（代价 = Q*sqrt(err²+a)，很小正数）
TcsYawMpcHandle_C tcs_yaw_mpc_create(TcsRobotCommHandle* comm, double dt_control, int N,
                              double J, double tau_c, double b, double tau_d,
                              double max_torque, double max_torque_rate,
                              double Q, double R, double Rd, int max_iter,
                              double smooth_eps);

// 销毁
void tcs_yaw_mpc_destroy(TcsYawMpcHandle_C handle);

// 每步调用：只传目标位置（内部读融合状态、维护延迟参考序列、求解）
// 返回将要发送的 yaw_target_angle / yaw_target_velocity / yaw_torque（不发送）
TcsYawMpcStepResult_C tcs_yaw_mpc_step(TcsYawMpcHandle_C handle, double target_yaw);

// ── 实车 MCU 控制封装（设置 + 后台发送线程，周期默认 100Hz）──
typedef void* TcsMcuMpcHandle_C;

typedef struct {
    double yaw_target_angle;    // 最新预测位置 (rad)
    double yaw_target_velocity; // 最新预测速度 (rad/s)
    double yaw_torque;          // 最新控制力矩 (N·m)
    double delayed_target;      // 当前参考（延迟 dt*N 步的目标）
} TcsMcuMpcState_C;

// 创建封装并自动启动后台发送线程（周期默认 100Hz）
// smooth_eps: 位置跟踪误差平滑绝对值常数 a（代价 = Q*sqrt(err²+a)，很小正数）
TcsMcuMpcHandle_C tcs_mcu_mpc_create(TcsRobotCommHandle* comm, double dt_control, int N,
                              double J, double tau_c, double b, double tau_d,
                              double max_torque, double max_torque_rate,
                              double Q, double R, double Rd, int max_iter,
                              double smooth_eps);

// 销毁（停止并 join 后台线程）
void tcs_mcu_mpc_destroy(TcsMcuMpcHandle_C handle);

// 设置发送参数 + mpc 目标（target_yaw 给 mpc，其余由封装类维护；
// target_yaw 自动转换到与 imu_yaw_unwrapped 同一圈内的值）
void tcs_mcu_mpc_step(TcsMcuMpcHandle_C handle,
                  uint8_t auto_aim_enable, uint8_t yaw_torque_only_mode,
                  double target_yaw, float pitch_target_angle, uint8_t fire);

// 获取最新 mpc 结果（供显示）
TcsMcuMpcState_C tcs_mcu_mpc_get_state(TcsMcuMpcHandle_C handle);

// ── 直接暴露 MPCController（纯求解器，不依赖通信；供仿真/离线求解）──
typedef void* TcsMpcControllerHandle_C;

typedef struct {
    double torque;  // 第一步控制力矩 (N·m)
    double theta;   // 第一步预测位置 (rad)
    double omega;   // 第一步预测速度 (rad/s)
} TcsMpcStepResult_C;

// 创建纯 MPC 求解器（dt_sim 为内部步长上限，最多 1ms，并受摩擦稳定条件约束；模型:
//   J*dω/dt = τ - τ_c*tanh(λ·ω) - b·ω + τ_d，λ=100）
// smooth_eps: 位置跟踪误差平滑绝对值常数 a（代价 = Q*sqrt(err²+a)，很小正数）
TcsMpcControllerHandle_C tcs_mpc_controller_create(double dt_control, double dt_sim,
                                            double J, double tau_c, double b, double tau_d,
                                            double max_torque, double max_torque_rate,
                                            int N, double Q, double R, double Rd, int max_iter,
                                            double smooth_eps);

// 销毁求解器
void tcs_mpc_controller_destroy(TcsMpcControllerHandle_C handle);

// 每步求解：theta/omega 为当前状态，theta_ref 为未来 N 个控制周期的参考序列
// （长度需 ≥ N）；返回第一步控制力矩与第一步预测状态（不发送）
TcsMpcStepResult_C tcs_mpc_controller_step(TcsMpcControllerHandle_C handle,
                                    double theta, double omega,
                                    const double* theta_ref, int ref_len);

// 获取最近一次 step 的参考序列 / 预测位置序列（各 N 个，写入 out，
// max_len 为 out 容量；返回实际写入的个数）
int tcs_mpc_controller_get_last_ref(TcsMpcControllerHandle_C handle, double* out, int max_len);
int tcs_mpc_controller_get_last_pred(TcsMpcControllerHandle_C handle, double* out, int max_len);

// 重置求解器内部状态（热启动序列、上次力矩、参考/预测缓存）
void tcs_mpc_controller_reset(TcsMpcControllerHandle_C handle);

#ifdef __cplusplus
}
#endif

#endif // TCS_ROBOT_COMMUNICATION_C_H
