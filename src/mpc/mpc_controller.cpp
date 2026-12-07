#include "tcs/mpc/mpc_controller.h"

#include <ceres/ceres.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace tcs {
namespace {
using Time = std::chrono::steady_clock::time_point;
Time after(Time time, double seconds) {
    return time + std::chrono::duration_cast<Time::duration>(std::chrono::duration<double>(seconds));
}
double seconds(Time end, Time begin) { return std::chrono::duration<double>(end - begin).count(); }
} // namespace

MPCController::TwoInertiaParams::TwoInertiaParams()
    : Parameters{
        0.0003368463650464145, 0.00404806456542336, // 电机与头部惯量
        5.907355477778722, 0.06573253807219884,    // 传动刚度与阻尼
        0.0010575488909165386, 2.4270527145653777e-13, // 两侧粘滞摩擦
        0.012772089259408804, 0.002402237953099743, // 两侧库仑摩擦
        -0.00016393048494164894, 0.007824387982096384, // 常数力矩与输入延迟
        0.0006896041577434441,                    // gyro 偏置初值
        0.02, 0.05, 0.1, 0.05} {}                // 速度、相对速度、扭转权重及观测超时

MPCController::Parameters MPCController::defaultParameters() {
    return TwoInertiaParams{};
}

void MPCController::TwoInertiaParams::validate() const {
    for (double value : {motor_inertia, head_inertia, stiffness, damping, motor_viscous, head_viscous,
        motor_coulomb, head_coulomb, constant_torque, input_delay, initial_gyro_bias,
        velocity_weight, relative_velocity_weight, twist_weight, observation_timeout})
        if (!std::isfinite(value)) throw std::invalid_argument("双惯量参数必须有限");
    if (motor_inertia <= 0 || head_inertia <= 0 || stiffness <= 0 || damping < 0 || motor_viscous < 0 ||
        head_viscous < 0 || motor_coulomb < 0 || head_coulomb < 0 || input_delay < 0 || input_delay > .05 ||
        velocity_weight < 0 || relative_velocity_weight < 0 || twist_weight < 0 || observation_timeout <= 0)
        throw std::invalid_argument("双惯量惯量、刚度、摩擦、延迟或权重超出范围");
}

double MPCController::TwoInertiaParams::integrationStep() const {
    const double fastest = std::max({(100*motor_coulomb + motor_viscous + 2*damping)/motor_inertia,
        (100*head_coulomb + head_viscous + 2*damping)/head_inertia,
        std::sqrt(stiffness*(1/motor_inertia + 1/head_inertia))});
    if (!std::isfinite(fastest) || fastest <= 0) throw std::invalid_argument("双惯量积分尺度无效");
    return std::min(.001, 1.0/fastest);
}

MPCController::MPCController(double dt, int horizon, double max_torque,
    double max_torque_rate, double Q, double R, double Rd, int max_iter, double smooth_eps,
    double integral_gain, const Parameters& parameters)
    : p_(parameters), dt_(dt), max_torque_(max_torque), rate_step_(max_torque_rate*dt),
      Q_(Q), R_(R), Rd_(Rd), smooth_eps_(smooth_eps), integral_gain_(integral_gain),
      N_(horizon), max_iter_(max_iter) {
    p_.validate();
    for (double value : {dt, max_torque, max_torque_rate, Q, R, Rd, smooth_eps, integral_gain})
        if (!std::isfinite(value)) throw std::invalid_argument("双惯量 MPC 参数必须有限");
    if (dt <= 0 || dt > .05 || horizon < 1 || horizon > 200 || max_torque <= 0 || max_torque_rate <= 0 ||
        Q <= 0 || R < 0 || Rd < 0 || smooth_eps <= 0 || max_iter < 1 || integral_gain < 0)
        throw std::invalid_argument("双惯量 MPC 周期、约束或权重超出范围");
    max_step_ = p_.integrationStep();
    if (dt_/max_step_ > 10000) throw std::invalid_argument("双惯量模型需要过多积分子步");
    decision_latency_ = dt_*.7;
    previous_sequence_.assign(N_, 0);
}

void MPCController::commandSent(double torque, Time time) {
    if (!std::isfinite(torque) || std::abs(torque) > max_torque_ + 1e-6)
        throw std::invalid_argument("实际发送力矩超出 MPC 约束");
    if (!commands_.empty() && time <= commands_.back().time)
        throw std::invalid_argument("实际发送力矩时间必须递增");
    commands_.push_back({time, torque});
    previous_torque_ = torque;
    while (commands_.size() > 1 && seconds(time, commands_[1].time) > .5) commands_.pop_front();
}

double MPCController::commandAt(Time time) const {
    time = after(time, -p_.input_delay);
    for (auto it = commands_.rbegin(); it != commands_.rend(); ++it)
        if (it->time <= time) return it->torque;
    return 0; // 首条提交之前的控制输入初值。
}

MPCController::Time MPCController::nextCommandEffect(Time time, Time end) const {
    for (const auto& command : commands_) {
        const auto effect = after(command.time, p_.input_delay);
        if (effect > time) return std::min(effect, end);
    }
    return end;
}

// 状态与协方差使用相同子步传播，并在历史指令生效时刻切分积分区间。
void MPCController::propagate(Filter& filter, Time end, bool integral_enable) const {
    if (end < filter.time) throw std::invalid_argument("状态传播时间不能倒退");
    while (filter.time < end) {
        const auto finish = std::min(after(filter.time, max_step_), nextCommandEffect(filter.time, end));
        const double h = seconds(finish, filter.time);
        if (h <= 0) throw std::runtime_error("双惯量积分时间步长无效");
        std::array<double, 4> motion;
        for (int i = 0; i < 4; ++i) motion[i] = filter.x[i];
        const auto next = p_.integrate(motion, commandAt(filter.time), integral_enable ? filter.x[6] : 0, h,
                                      filter.chassis_acceleration);
        Matrix f = Matrix::Zero();
        const double sm = std::tanh(100*motion[1]), sh = std::tanh(100*motion[3]);
        f(0, 1) = f(2, 3) = 1;
        f(1, 0) = -p_.stiffness/p_.motor_inertia; f(1, 2) = -f(1, 0);
        f(1, 1) = -(p_.damping+p_.motor_viscous+100*p_.motor_coulomb*(1-sm*sm))/p_.motor_inertia;
        f(1, 3) = p_.damping/p_.motor_inertia;
        f(3, 0) = p_.stiffness/p_.head_inertia; f(3, 2) = -f(3, 0);
        f(3, 1) = p_.damping/p_.head_inertia;
        f(3, 3) = -(p_.damping+p_.head_viscous+100*p_.head_coulomb*(1-sh*sh))/p_.head_inertia;
        if (integral_enable) f(1, 6) = 1/p_.motor_inertia;
        const Matrix a = f*h, a2 = a*a;
        const Matrix transition = Matrix::Identity()+a+a2/2+a2*a/6+a2*a2/24;
        Matrix noise = Matrix::Zero();
        noise(1, 1) = 100; noise(3, 3) = 100;
        noise(4, 4) = 2.5e-7; noise(5, 5) = 1e-8;
        noise(6, 6) = integral_enable ? integral_gain_*integral_gain_ : 0;
        filter.covariance = transition*filter.covariance*transition.transpose()+noise*h;
        filter.covariance = (filter.covariance+filter.covariance.transpose()).eval()/2;
        for (int i = 0; i < 4; ++i) filter.x[i] = next[i];
        if (!integral_enable) {
            filter.x[6] = 0;
            filter.covariance.row(6).setZero();
            filter.covariance.col(6).setZero();
        }
        filter.time = finish;
    }
    if (!filter.x.allFinite() || !filter.covariance.allFinite())
        throw std::runtime_error("双惯量状态估计出现非有限值");
}

void MPCController::correct(Filter& filter, const Measurement& observation) const {
    if (observation.motor) {
        const double elapsed = seconds(observation.time, filter.chassis_time);
        if (elapsed > 0) {
            const double alpha = -std::expm1(-2*M_PI*5*elapsed);
            filter.chassis_acceleration += alpha*((observation.chassis_rate-filter.chassis_rate)/elapsed -
                                                  filter.chassis_acceleration);
        }
        filter.chassis_time = observation.time;
        filter.chassis_rate = observation.chassis_rate;
    }
    for (int channel = 0; channel < 2; ++channel) {
        Vector h = Vector::Zero();
        h[observation.motor ? channel : channel+2] = 1;
        if (!observation.motor) h[channel+4] = 1;
        const double sigma = observation.motor ? (channel == 0 ? .0003 : .08) : (channel == 0 ? .002 : .02);
        double error = (channel == 0 ? observation.angle : observation.rate)-h.dot(filter.x);
        if (channel == 0 && !observation.motor) error = std::remainder(error, 2*M_PI);
        const double variance = (h.transpose()*filter.covariance*h)(0, 0)+sigma*sigma;
        if (!(variance > 0)) throw std::runtime_error("双惯量观测协方差无效");
        const Vector gain = filter.covariance*h/variance;
        filter.x += gain*error;
        const Matrix change = Matrix::Identity()-gain*h.transpose();
        filter.covariance = change*filter.covariance*change.transpose()+sigma*sigma*gain*gain.transpose();
    }
    filter.x[6] = std::clamp(filter.x[6], -max_torque_, max_torque_);
}

MPCController::Estimate MPCController::observe(
    const YawChassisFusion::McuPrimaryOutput& motor, const YawChassisFusion::StrictPose& imu,
    Time time, bool integral_enable) {
    if (!motor.valid || !imu.imu_valid || !imu.mcu_at_imu)
        throw std::invalid_argument("双惯量观测需要就绪的 MCU 与 IMU 数据");
    if (time < motor.received_at || time < imu.imu_received_at ||
        seconds(time, motor.received_at) > p_.observation_timeout ||
        seconds(time, imu.imu_received_at) > p_.observation_timeout)
        throw std::runtime_error("双惯量观测时间超前或报文超时");
    const double head_angle = imu.mcu_at_imu->yaw_pos +
        std::remainder(imu.yaw_pos-imu.mcu_at_imu->yaw_pos, 2*M_PI);
    const double head_rate = imu.gy*std::sin(imu.pitch_angle)+imu.gz*std::cos(imu.pitch_angle) -
        motor.chassis_imu_omega*std::cos(imu.chassis_pitch)*std::cos(imu.chassis_roll);
    for (double value : {motor.yaw_pos, motor.yaw_rate, head_angle, head_rate})
        if (!std::isfinite(value)) throw std::invalid_argument("双惯量观测数值必须有限");
    if (!initialized_) {
        anchor_.time = std::min(motor.received_at, imu.imu_received_at);
        anchor_.x << motor.yaw_pos-motor.yaw_rate*seconds(motor.received_at, anchor_.time), motor.yaw_rate,
            head_angle-head_rate*seconds(imu.imu_received_at, anchor_.time), head_rate-p_.initial_gyro_bias,
            0, p_.initial_gyro_bias, 0;
        anchor_.covariance.diagonal() << 1e-6, .04, 1e-5, .04, 1e-4, 1e-6, 0;
        anchor_.chassis_time = motor.received_at;
        anchor_.chassis_rate = motor.chassis_imu_omega;
        initialized_ = true;
    }
    // 已处理时间戳保持观测权重，异步新观测按时间排序后从窗口起点重放。
    const auto append = [&](Time stamp, Time& last, bool is_motor, double angle, double rate) {
        if (stamp < last) throw std::runtime_error("双惯量观测时间倒退");
        if (stamp == last) return;
        if (stamp < anchor_.time) throw std::runtime_error("双惯量观测超出重放窗口");
        measurements_.push_back({stamp, is_motor, angle, rate, is_motor ? motor.chassis_imu_omega : 0});
        last = stamp;
    };
    append(motor.received_at, last_motor_, true, motor.yaw_pos, motor.yaw_rate);
    append(imu.imu_received_at, last_imu_, false, head_angle, head_rate);
    std::stable_sort(measurements_.begin(), measurements_.end(), [](const auto& a, const auto& b) { return a.time < b.time; });
    Filter filter = anchor_;
    std::size_t expired = 0;
    for (const auto& observation : measurements_) {
        propagate(filter, observation.time, integral_enable);
        correct(filter, observation);
        if (seconds(time, observation.time) > .05) { anchor_ = filter; ++expired; }
    }
    for (std::size_t i = 0; i < expired; ++i) measurements_.pop_front();
    propagate(filter, time, integral_enable);
    Estimate estimate;
    for (int i = 0; i < 4; ++i) estimate.motion[i] = filter.x[i];
    estimate.heading_bias = filter.x[4]; estimate.gyro_bias = filter.x[5];
    estimate.disturbance = integral_enable ? filter.x[6] : 0;
    estimate.time = time;
    estimate.chassis_acceleration = filter.chassis_acceleration;
    return estimate;
}

// 预测区间同时按控制周期、输入生效时间及最大积分子步切分。
std::vector<MPCController::Segment> MPCController::integrationPlan(Time start) const {
    std::vector<Segment> plan;
    const auto period = after(Time{}, dt_).time_since_epoch();
    const auto delayed_start = after(start, p_.input_delay+decision_latency_);
    for (int k = 0; k < N_; ++k) {
        auto current = start+k*period;
        const auto end = start+(k+1)*period;
        while (current < end) {
            const int index = current < delayed_start ? -1 : static_cast<int>((current-delayed_start)/period);
            auto finish = std::min(end, index < 0 ? delayed_start : delayed_start+(index+1)*period);
            if (index < 0) finish = nextCommandEffect(current, finish);
            if (finish <= current) throw std::runtime_error("双惯量预测分段无效");
            const int steps = static_cast<int>(std::ceil(seconds(finish, current)/max_step_));
            const double h = seconds(finish, current)/steps;
            const double known = index < 0 ? commandAt(current+(finish-current)/2) : 0;
            for (int j = 0; j < steps; ++j) plan.push_back({h, index, known, j == steps-1 && finish == end});
            current = finish;
        }
    }
    return plan;
}

std::vector<std::array<double, 4>> MPCController::predict(
    const Estimate& initial, const std::vector<double>& torque) const {
    if (torque.size() != static_cast<std::size_t>(N_)) throw std::invalid_argument("双惯量预测力矩长度错误");
    std::vector<std::array<double, 4>> output;
    rollout(initial, torque, integrationPlan(initial.time), output);
    return output;
}

class MPCCostFunctor {
public:
    MPCCostFunctor(const MPCController* mpc, const MPCController::Estimate& state,
        const std::vector<double>& reference)
        : mpc_(mpc), state_(state), reference_(reference), plan_(mpc->integrationPlan(state.time)) {
        const int n = mpc_->N_;
        velocity_.resize(n); twist_.resize(n); relative_.resize(n);
        for (int k = 0; k < n; ++k) velocity_[k] = n == 1 ? 0 :
            (reference_[std::min(k+1, n-1)]-reference_[std::max(k-1, 0)]) /
            ((k == 0 || k == n-1) ? mpc_->dt_ : 2*mpc_->dt_);
        double previous = 0;
        for (int k = 0; k < n; ++k) {
            const double acceleration = k == 0 ? 0 : (velocity_[k]-velocity_[k-1])/mpc_->dt_;
            const auto& p = mpc_->p_;
            const double steady = (p.head_inertia*acceleration+p.head_viscous*velocity_[k] +
                p.head_coulomb*std::tanh(100*velocity_[k]))/p.stiffness;
            twist_[k] = k == 0 ? steady :
                steady+(previous-steady)*std::exp(-p.stiffness*mpc_->dt_/std::max(p.damping, 1e-12));
            relative_[k] = k == 0 ? 0 : (twist_[k]-previous)/mpc_->dt_;
            previous = twist_[k];
        }
    }
    template<class T>
    bool operator()(T const* const* parameters, T* residuals) const {
        std::vector<T> torque(mpc_->N_);
        T previous = T(mpc_->previous_torque_);
        for (int k = 0; k < mpc_->N_; ++k) {
            previous = std::clamp(previous+parameters[0][k], T(-mpc_->max_torque_), T(mpc_->max_torque_));
            torque[k] = previous;
        }
        std::vector<std::array<T, 4>> prediction;
        mpc_->rollout(state_, torque, plan_, prediction);
        int index = 0;
        for (int k = 0; k < mpc_->N_; ++k) {
            const auto& x = prediction[k];
            const T error = x[2]-reference_[k];
            residuals[index++] = std::sqrt(mpc_->Q_)*sqrt(sqrt(error*error+mpc_->smooth_eps_));
            residuals[index++] = std::sqrt(mpc_->R_)*torque[k];
            residuals[index++] = std::sqrt(mpc_->p_.velocity_weight)*(x[3]-velocity_[k]);
            residuals[index++] = std::sqrt(mpc_->p_.relative_velocity_weight)*(x[1]-x[3]-relative_[k]);
            residuals[index++] = std::sqrt(mpc_->p_.twist_weight)*(x[0]-x[2]-twist_[k]);
            residuals[index++] = std::sqrt(mpc_->Rd_)*(torque[k]-(k ? torque[k-1] : T(mpc_->previous_torque_)));
        }
        return true;
    }
private:
    const MPCController* mpc_;
    MPCController::Estimate state_;
    std::vector<double> reference_, velocity_, twist_, relative_;
    std::vector<MPCController::Segment> plan_;
};

MPCController::Result MPCController::zeroCommand(const Estimate& state) {
    previous_sequence_.assign(N_, 0);
    const auto predicted = predict(state, previous_sequence_);
    Result result;
    result.next = predicted.front();
    for (const auto& x : predicted) { result.head_prediction.push_back(x[2]); result.motor_prediction.push_back(x[0]); }
    return result;
}

MPCController::Result MPCController::step(
    const Estimate& state, const std::vector<double>& reference) {
    const auto started = std::chrono::steady_clock::now();
    for (double value : state.motion)
        if (!std::isfinite(value)) throw std::invalid_argument("双惯量初始状态必须有限");
    if (!std::isfinite(state.disturbance) || !std::isfinite(state.chassis_acceleration))
        throw std::invalid_argument("双惯量扰动与底盘角加速度必须有限");
    if (reference.size() != static_cast<std::size_t>(N_)) throw std::invalid_argument("头部参考长度与预测窗口不符");
    for (double value : reference) if (!std::isfinite(value)) throw std::invalid_argument("头部参考必须有限");
    std::vector<double> increments(N_);
    double previous = previous_torque_;
    for (int k = 0; k < N_; ++k) {
        const double target = previous_sequence_[std::min(k+1, N_-1)];
        increments[k] = std::clamp(target-previous, -rate_step_, rate_step_);
        previous = std::clamp(previous+increments[k], -max_torque_, max_torque_);
    }
    ceres::Problem problem;
    auto* cost = new ceres::DynamicAutoDiffCostFunction<MPCCostFunctor, 16>(new MPCCostFunctor(this, state, reference));
    cost->AddParameterBlock(N_); cost->SetNumResiduals(6*N_);
    problem.AddResidualBlock(cost, nullptr, increments.data());
    for (int k = 0; k < N_; ++k) {
        problem.SetParameterLowerBound(increments.data(), k, -rate_step_);
        problem.SetParameterUpperBound(increments.data(), k, rate_step_);
    }
    ceres::Solver::Options options;
    options.max_num_iterations = max_iter_; options.num_threads = 1;
    // 为观测更新、结果预测与通信提交保留控制周期余量。
    options.max_solver_time_in_seconds = dt_*.4;
    options.linear_solver_type = ceres::DENSE_QR;
    options.function_tolerance = 1e-6; options.gradient_tolerance = 1e-8;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    if (!summary.IsSolutionUsable()) throw std::runtime_error("双惯量 MPC 求解失败: "+summary.BriefReport());
    previous = previous_torque_;
    for (int k = 0; k < N_; ++k) {
        previous = std::clamp(previous+increments[k], -max_torque_, max_torque_);
        previous_sequence_[k] = previous;
    }
    const double previous_latency = decision_latency_;
    // 决策形成后才能发送，将计算耗时计入输入延迟。
    decision_latency_ = seconds(std::chrono::steady_clock::now(), started)+.0002;
    const auto predicted = predict(state, previous_sequence_);
    decision_latency_ = .8*previous_latency+.2*seconds(std::chrono::steady_clock::now(), started);
    Result result;
    result.torque = previous_sequence_.front(); result.next = predicted.front();
    for (const auto& x : predicted) { result.head_prediction.push_back(x[2]); result.motor_prediction.push_back(x[0]); }
    return result;
}

} // namespace tcs
