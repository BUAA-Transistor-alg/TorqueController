#include "tcs/mpc/mcu_mpc_controller.h"

#include <chrono>
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <limits>

namespace tcs {

McuMpcController::McuMpcController(RobotCommunication* comm, double dt_control, int N,
                                   double J, double tau_c, double b, double tau_d,
                                   double max_torque, double max_torque_rate,
                                   double Q, double R, double Rd, int max_iter,
                                   double integral_gain, double loop_period,
                                   double smooth_eps,
                                   double velocity_residual_scale
#if IS_INFANTRY_2
                                   , const TwoInertiaParams& two_inertia
#endif
                                   )
    : comm_(comm),
      mpc_(comm, dt_control, N,
           J, tau_c, b, tau_d,
           max_torque, max_torque_rate,
           Q, R, Rd, max_iter, integral_gain, smooth_eps,
           velocity_residual_scale
#if IS_INFANTRY_2
           , two_inertia
#endif
           ),
      loop_period_(loop_period)
{}

McuMpcController::~McuMpcController() {
    stop();
}

void McuMpcController::start() {
    if (!running_.exchange(true)) {
        thread_ = std::thread(&McuMpcController::loop, this);
    }
}

void McuMpcController::stop() {
    if (running_.exchange(false)) {
        if (thread_.joinable()) thread_.join();
    }
}

void McuMpcController::set(bool auto_aim_enable, bool yaw_torque_only_mode,
                           double target_yaw, double pitch_target_angle, bool fire,
                           bool integral_enable,
                           std::optional<std::uint64_t> frame_id,
                           std::optional<std::uint64_t> plan_id) {
    if (frame_id.has_value() != plan_id.has_value())
        throw std::invalid_argument("McuMpcController::set: frame_id 和 plan_id 必须同时提供或同时省略");
    // 使用姿态参考选择目标等效圈数，保持编码器多圈基准。
    double world_yaw = 0.0;
    if (comm_) {
#if IS_INFANTRY_2
        const auto pose = comm_->getStrictPose();
        if (pose.mcu_at_imu) world_yaw = pose.worldYawReference();
#else
        auto fused = comm_->getFused();
        if (fused.valid) world_yaw = fused.imu_yaw_unwrapped;
#endif
    }
    double target_adj = world_yaw + std::remainder(target_yaw - world_yaw, 2.0 * M_PI);

    std::lock_guard<std::mutex> lock(set_mtx_);
    frame_id_ = frame_id;
    plan_id_ = plan_id;
    reference_index_.reset();
    auto_aim_enable_      = auto_aim_enable;
    yaw_torque_only_mode_ = yaw_torque_only_mode;
    integral_enable_      = integral_enable;
    target_yaw_           = target_adj;
    pitch_target_angle_   = pitch_target_angle;
    fire_                 = fire;
    // 单目标 set：清空序列模式数据
    target_yaw_seq_.clear();
    pitch_seq_.clear();
    fire_seq_.clear();
    // 重置"距上一次 set 已过去的 loop 次数"
    ticks_since_set_ = 0;
}

// 序列版 set：不截断，三个序列各自独立存储；
// target_yaw 序列：首个目标接近当前世界方向，后续目标接近前一个目标。
void McuMpcController::set(bool auto_aim_enable, bool yaw_torque_only_mode,
                           const std::vector<double>& target_yaw_seq,
                           const std::vector<double>& pitch_seq,
                           const std::vector<bool>& fire_seq,
                           bool integral_enable,
                           std::optional<std::uint64_t> frame_id,
                           std::optional<std::uint64_t> plan_id) {
    if (frame_id.has_value() != plan_id.has_value())
        throw std::invalid_argument("McuMpcController::set: frame_id 和 plan_id 必须同时提供或同时省略");
    if (target_yaw_seq.size() > std::numeric_limits<std::uint32_t>::max())
        throw std::length_error("McuMpcController::set: yaw 序列长度超过参考下标范围");
    double world_yaw = 0.0;
    if (comm_) {
#if IS_INFANTRY_2
        const auto pose = comm_->getStrictPose();
        if (pose.mcu_at_imu) world_yaw = pose.worldYawReference();
#else
        auto fused = comm_->getFused();
        if (fused.valid) world_yaw = fused.imu_yaw_unwrapped;
#endif
    }

    std::lock_guard<std::mutex> lock(set_mtx_);
    frame_id_ = frame_id;
    plan_id_ = plan_id;
    reference_index_.reset();
    auto_aim_enable_      = auto_aim_enable;
    yaw_torque_only_mode_ = yaw_torque_only_mode;
    integral_enable_      = integral_enable;

    target_yaw_seq_.clear();
    double prev = world_yaw;
    for (double v : target_yaw_seq) {
        prev = prev + std::remainder(v - prev, 2.0 * M_PI);
        target_yaw_seq_.push_back(prev);
    }
    pitch_seq_.assign(pitch_seq.begin(), pitch_seq.end());
    fire_seq_.assign(fire_seq.begin(), fire_seq.end());
    // 重置"距上一次 set 已过去的 loop 次数"
    ticks_since_set_ = 0;
}

McuMpcController::State McuMpcController::state() const {
    std::lock_guard<std::mutex> lock(state_mtx_);
    return last_state_;
}

void McuMpcController::setControlRecordingEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(control_records_mtx_);
    control_recording_enabled_.store(enabled, std::memory_order_release);
}

ControlRecordBatch McuMpcController::takeControlRecords() {
    ControlRecordBatch batch;
    {
        std::lock_guard<std::mutex> lock(control_records_mtx_);
        batch.records.swap(control_records_);
        batch.dropped_records = dropped_control_records_;
        dropped_control_records_ = 0;
    }
    return batch;
}

void McuMpcController::loop() {
    while (running_) {
        // 循环开始处获取本次循环时间基准
        auto start = std::chrono::steady_clock::now();
        if (next_control_tick_id_ == std::numeric_limits<std::uint64_t>::max())
            throw std::overflow_error("McuMpcController: 控制周期编号已经耗尽");
        ControlStamp stamp;
        stamp.control_tick_id = next_control_tick_id_++;

        // 取最新设置的发送参数与 mpc 目标；若序列模式非空则优先消费序列
        bool aa, mode, fire, integral_enable;
        double target_yaw, pitch;
        std::vector<double> seq_buf;   // 非空表示使用整序列 step
        {
            std::lock_guard<std::mutex> lock(set_mtx_);
            stamp.frame_id = frame_id_;
            stamp.plan_id = plan_id_;
            aa    = auto_aim_enable_;
            mode  = yaw_torque_only_mode_;
            integral_enable = integral_enable_;
            target_yaw = target_yaw_;
            pitch = pitch_target_angle_;
            fire  = fire_;

            // 各通道独立消费：序列非空时取首值覆盖成员并移除；
            // 某序列用完（空）时对应成员保持当前值（回原模式），其余通道继续用序列。
            // target_yaw 序列决定本次是否使用整序列 step。
            if (!target_yaw_seq_.empty()) {
                reference_index_ = reference_index_ ? *reference_index_ + 1 : 0;
                seq_buf.assign(target_yaw_seq_.begin(), target_yaw_seq_.end());
                target_yaw_ = target_yaw_seq_.front();
                target_yaw_seq_.pop_front();
                target_yaw = target_yaw_;
            }
            if (!pitch_seq_.empty()) {
                pitch_target_angle_ = pitch_seq_.front();
                pitch_seq_.pop_front();
                pitch = pitch_target_angle_;
            }
            if (!fire_seq_.empty()) {
                fire_ = fire_seq_.front();
                fire_seq_.pop_front();
                fire = fire_;
            }
            stamp.reference_index = reference_index_;
        }

        // mpc 求解（序列模式传整个目标缓冲；内部读融合状态）
#if IS_INFANTRY_2
        mpc_.setActuationEnabled(aa);
        if (!aa) integral_enable=false;
#endif
        auto res = seq_buf.empty() ? mpc_.step(target_yaw, integral_enable)
                                   : mpc_.step(seq_buf, integral_enable);

        // 配合最新设置构造发送包
        mcu::SendPacket pkt;
        pkt.auto_aim_enable    = aa ? 1 : 0;
        pkt.fire               = fire ? 1 : 0;
        pkt.pitch_target_angle = static_cast<float>(pitch - res.pitch_correction);
        pkt.yaw_torque_only_mode = mode ? 1 : 0;
        pkt.yaw_target_angle   = res.yaw_target_angle;
        pkt.yaw_target_velocity = static_cast<float>(res.yaw_target_velocity);
        pkt.yaw_torque         = static_cast<float>(res.yaw_torque);
#if IS_INFANTRY_2
        if (!res.valid || !aa) { pkt.auto_aim_enable=0; pkt.fire=0; pkt.yaw_torque=0; }
#endif
        const auto command_submitted_at = std::chrono::steady_clock::now();
        std::optional<bool> command_send_succeeded;
        if (comm_) command_send_succeeded = comm_->sendToMcu(pkt);
#if IS_INFANTRY_2
        if (command_send_succeeded && *command_send_succeeded)
            mpc_.commandSent(pkt.yaw_torque,command_submitted_at);
        else if (comm_ && res.valid)
            throw std::runtime_error("双惯量控制指令发送失败");
#endif
        const auto finished_at = std::chrono::steady_clock::now();

        // 缓存最新结果（供显示）
        {
            std::lock_guard<std::mutex> lock(state_mtx_);
            last_state_.stamp               = stamp;
            last_state_.yaw_target_angle    = res.yaw_target_angle;
            last_state_.yaw_target_velocity = res.yaw_target_velocity;
#if IS_INFANTRY_2
            last_state_.yaw_torque          = pkt.yaw_torque;
#else
            last_state_.yaw_torque          = res.yaw_torque;
#endif
            last_state_.delayed_target      = res.delayed_target;
            last_state_.integral            = mpc_.integral();
            last_state_.ref_sequence        = res.ref_sequence;
            last_state_.pred_sequence       = res.pred_sequence;
            last_state_.loop_fps            = fps_counter_.fps();
            last_state_.ticks_since_set     = ticks_since_set_.load();
        }

        if (control_recording_enabled_.load(std::memory_order_acquire)) {
            ControlRecord record;
            record.stamp = stamp;
            record.started_at = start;
            record.command_submitted_at = command_submitted_at;
            record.finished_at = finished_at;
            record.yaw_target_angle = pkt.yaw_target_angle;
            record.yaw_target_velocity = pkt.yaw_target_velocity;
            record.yaw_torque = pkt.yaw_torque;
            record.pitch_target_angle = pkt.pitch_target_angle;
            record.integral = mpc_.integral();
            record.integral_enabled = integral_enable;
            record.auto_aim_enable = aa;
            record.yaw_torque_only_mode = mode;
            record.fire = fire;
            if (!res.ref_sequence.empty()) record.reference_position = res.ref_sequence.front();
            record.command_send_succeeded = command_send_succeeded;
            std::lock_guard<std::mutex> lock(control_records_mtx_);
            if (control_recording_enabled_.load(std::memory_order_acquire)) {
                if (control_records_.size() == kControlRecordCapacity) {
                    if (dropped_control_records_ == std::numeric_limits<std::uint64_t>::max())
                        throw std::overflow_error("McuMpcController: 调试记录溢出计数已经耗尽");
                    control_records_.pop_front();
                    ++dropped_control_records_;
                }
                control_records_.push_back(std::move(record));
            }
        }

        // 循环结束处：等待到 start + loop_period（默认 10ms = 100Hz），
        // 不严格跟随绝对时间点
        std::this_thread::sleep_until(start + std::chrono::duration<double>(loop_period_));

        // 记录本帧真实耗时（含求解 + sleep），用于统计 loop 真实帧率；
        // 距上一次 set 已过去的 loop 次数 +1（每次循环完成计一个时间点）
        fps_counter_.tick();
        ++ticks_since_set_;
    }
}

} // namespace tcs
