#ifndef TCS_MPC_CONTROLLER_H
#define TCS_MPC_CONTROLLER_H

#include "tcs/communication/FusionFilter.h"
#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <optional>
#include <vector>

namespace tcs {

// ============================================================================
// MPCController — 双惯量状态估计与带输入延迟的 MPC
//
// 观测：MCU 编码器提供电机角度/速度；gyro 按 MCU pitch 投影得到头部速度。
// 估计：四维机械状态、gyro 偏置和附加扰动力矩；按各自接收时间
//       更新观测，保留短时观测窗口处理 MCU 与 IMU 的异步到达。
// 预测：依据成功提交的历史力矩处理输入延迟，RK4 子步满足摩擦与弹性模态尺度。
// 求解：跟踪头部位置和速度，同时惩罚力矩、力矩变化、传动扭转与相对速度。
// 输出：电机侧位置/速度用于发送，头部侧位置序列用于跟踪诊断。
// ============================================================================
class MPCController {
public:
    // 车辆参数输入；角度折算到编码器输出轴，力矩采用实测辨识时的指令单位。
    // 调用方可以从配置构造完整参数，或通过 defaultParameters() 取得默认参数后修改。
    struct Parameters {
        double motor_inertia;        // 电机侧等效转动惯量
        double head_inertia;         // 头部侧转动惯量
        double stiffness;            // 传动扭转刚度
        double damping;              // 传动相对速度阻尼
        double motor_viscous;        // 电机侧粘滞摩擦
        double head_viscous;         // 头部侧粘滞摩擦
        double motor_coulomb;        // 电机侧库仑摩擦
        double head_coulomb;         // 头部侧库仑摩擦
        double constant_torque;      // 辨识常数力矩
        double input_delay;          // 指令输入延迟，秒
        double initial_gyro_bias;    // gyro 角速度偏置初值，rad/s
        double velocity_weight;      // 头部速度跟踪代价
        double relative_velocity_weight; // 传动相对速度代价
        double twist_weight;         // 传动扭转角代价
        double observation_timeout;  // MCU/IMU 观测超时，秒
    };
    static Parameters defaultParameters();

    using Time = std::chrono::steady_clock::time_point;
    struct Estimate {
        std::array<double, 4> motion{};
        double gyro_bias = 0;
        double disturbance = 0;
        double chassis_acceleration = 0;
        Time time{};
    };
    struct Result {
        double torque = 0;
        std::array<double, 4> next{};
        std::vector<double> head_prediction;
        std::vector<double> motor_prediction;
    };

    MPCController(double dt, int horizon, double max_torque, double max_torque_rate,
        double Q, double R, double Rd, int max_iter, double smooth_eps, double integral_gain,
        const Parameters& parameters);

    Estimate observe(const YawChassisFusion::McuPrimaryOutput& motor,
        const YawChassisFusion::StrictPose& imu, Time time, bool integral_enable);
    Result step(const Estimate& state, const std::vector<double>& head_reference);
    Result zeroCommand(const Estimate& state);
    void commandSent(double torque, Time submitted_at);
    std::vector<std::array<double, 4>> predict(const Estimate& state, const std::vector<double>& torque) const;

private:
    friend class MPCCostFunctor;

    // 模型存储与动力学运算仅供控制器内部使用，构造时复制调用方传入的车辆参数。
    struct TwoInertiaParams : Parameters {
        TwoInertiaParams();
        explicit TwoInertiaParams(const Parameters& parameters) : Parameters(parameters) {}
        void validate() const;
        double integrationStep() const;

        // 状态顺序：电机角度、角速度，头部角度、角速度；均相对底盘。
        // 传动力矩由两侧角度差和角速度差产生，底盘角加速度作用于两侧。
        template<class T>
        std::array<T, 4> derivative(const std::array<T, 4>& x, const T& u, double disturbance,
                                    double chassis_acceleration = 0) const {
            const T belt = stiffness * (x[0] - x[2]) + damping * (x[1] - x[3]);
            return {x[1], (u + constant_torque + disturbance - motor_viscous * x[1] -
                motor_coulomb * tanh(100.0 * x[1]) - belt) / motor_inertia - chassis_acceleration,
                x[3], (belt - head_viscous * x[3] - head_coulomb * tanh(100.0 * x[3])) /
                head_inertia - chassis_acceleration};
        }

        // RK4 单个积分子步；调用方按 integrationStep() 限制子步长度。
        template<class T>
        std::array<T, 4> integrate(const std::array<T, 4>& x, const T& u, double disturbance,
                                   double dt, double chassis_acceleration = 0) const {
            const auto shifted = [&](const std::array<T, 4>& slope, double scale) {
                std::array<T, 4> value;
                for (int i = 0; i < 4; ++i) value[i] = x[i] + scale * slope[i];
                return value;
            };
            const auto a = derivative(x, u, disturbance, chassis_acceleration);
            const auto b = derivative(shifted(a, dt / 2), u, disturbance, chassis_acceleration);
            const auto c = derivative(shifted(b, dt / 2), u, disturbance, chassis_acceleration);
            const auto d = derivative(shifted(c, dt), u, disturbance, chassis_acceleration);
            std::array<T, 4> value;
            for (int i = 0; i < 4; ++i) value[i] = x[i] + dt / 6 * (a[i] + 2.0*b[i] + 2.0*c[i] + d[i]);
            return value;
        }
    };
    // 电机角度/速度、头部角度/速度、gyro 偏置、附加扰动力矩。
    using Vector = Eigen::Matrix<double, 6, 1>;
    using Matrix = Eigen::Matrix<double, 6, 6>;
    struct Filter {
        Time time{};
        Vector x = Vector::Zero();
        Matrix covariance = Matrix::Zero();
        Time chassis_time{};
        double chassis_rate = 0, chassis_acceleration = 0;
    };
    // 编码器观测包含角度；gyro 观测仅包含速度。
    struct Measurement { Time time; std::optional<double> angle; double rate; double chassis_rate; };
    struct Command { Time time; double torque; };
    struct Segment { double dt; int index; double torque; bool endpoint; };

    double commandAt(Time time) const;
    Time nextCommandEffect(Time time, Time end) const;
    void propagate(Filter& filter, Time end, bool integral_enable) const;
    void correct(Filter& filter, const Measurement& measurement) const;
    std::vector<Segment> integrationPlan(Time start) const;

    template<class T>
    void rollout(const Estimate& initial, const std::vector<T>& torque, const std::vector<Segment>& plan,
                 std::vector<std::array<T, 4>>& output) const {
        std::array<T, 4> x;
        for (int i = 0; i < 4; ++i) x[i] = T(initial.motion[i]);
        output.clear();
        output.reserve(N_);
        for (const auto& segment : plan) {
            const T u = segment.index < 0 ? T(segment.torque) : torque[segment.index];
            x = p_.integrate(x, u, initial.disturbance, segment.dt, initial.chassis_acceleration);
            if (segment.endpoint) output.push_back(x);
        }
    }

    TwoInertiaParams p_;
    double dt_, max_torque_, rate_step_, Q_, R_, Rd_, smooth_eps_, integral_gain_;
    int N_, max_iter_;
    double max_step_, previous_torque_ = 0, decision_latency_ = 0;
    bool initialized_ = false;
    Filter anchor_;
    Time last_motor_{}, last_imu_{};
    std::deque<Command> commands_;
    std::deque<Measurement> measurements_;
    std::vector<double> previous_sequence_;
};

} // namespace tcs
#endif // TCS_MPC_CONTROLLER_H
