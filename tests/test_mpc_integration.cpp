#include "tcs/mpc/mpc_controller.h"

#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

void checkAt(bool condition, const char* expression, int line) {
    if (!condition) throw std::runtime_error("MPC 内部积分验证失败，行号 " +
                                            std::to_string(line) + ": " + expression);
}

#define check(condition) checkAt(condition, #condition, __LINE__)

tcs::MPCController controller(double period, double step, double inertia,
                              double coulomb, double viscous, int horizon = 20) {
    return tcs::MPCController(period, step, inertia, coulomb, viscous, 0.0,
                              1.0, 8.0, horizon, 5.0, 0.05, 100.0, 30);
}

// 使用独立的 RK4 小步参考，验证真实日志中的低速预测。
std::array<double, 2> referenceStep(std::array<double, 2> state, double torque,
                                   double dt, double inertia, double coulomb, double viscous) {
    const auto derivative = [&](const std::array<double, 2>& value) {
        return std::array<double, 2>{value[1],
            (torque - coulomb * std::tanh(100.0 * value[1]) - viscous * value[1]) / inertia};
    };
    const auto shifted = [&](const std::array<double, 2>& slope, double scale) {
        return std::array<double, 2>{state[0] + scale * slope[0], state[1] + scale * slope[1]};
    };
    const auto k1 = derivative(state);
    const auto k2 = derivative(shifted(k1, dt / 2.0));
    const auto k3 = derivative(shifted(k2, dt / 2.0));
    const auto k4 = derivative(shifted(k3, dt));
    for (int i = 0; i < 2; ++i)
        state[i] += dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    return state;
}

} // namespace

int main() {
    // 无外力时，耗散摩擦下的速度应逐步趋近零且保持原方向。
    for (const auto& physical : {std::array<double, 3>{0.016541, 0.097297, 0.0321},
                                 std::array<double, 3>{0.001, 0.2, 0.01}}) {
        for (double initial : {-1.0, -0.01, -0.002, -1e-9, 0.0, 1e-9, 0.002, 0.01, 1.0}) {
            auto mpc = controller(0.01, 0.01, physical[0], physical[1], physical[2]);
            std::vector<double> positions, velocities;
            mpc.predictTrajectory(0.0, initial, std::vector<double>(20, 0.0), positions, velocities);
            double previous = initial;
            for (double velocity : velocities) {
                check(std::isfinite(velocity));
                check(velocity * initial >= 0.0);
                check(std::abs(velocity) <= std::abs(previous) + 1e-15);
                previous = velocity;
            }
        }
    }

    // 非整倍数的请求步长仍需完整覆盖每个控制周期。
    auto linear = controller(0.0073, 0.0008, 1.0, 0.0, 0.0);
    std::vector<double> positions, velocities;
    linear.predictTrajectory(1.3, 0.2, std::vector<double>(20, 0.4), positions, velocities);
    for (int k = 0; k < 20; ++k) {
        const double elapsed = (k + 1) * 0.0073;
        const double exact_velocity = 0.2 + 0.4 * elapsed;
        const double exact_position = 1.3 + 0.2 * elapsed + 0.5 * 0.4 * elapsed * elapsed;
        check(std::abs(velocities[k] - exact_velocity) < 1e-12);
        check(std::abs(positions[k] - exact_position) <= 0.5 * 0.4 * elapsed * 0.0008 + 1e-12);
    }

    // diagnostic_5731 在 65.0094s 的真实反馈和力矩，覆盖正反向对称情况。
    double max_position_error = 0.0, max_velocity_error = 0.0;
    for (double direction : {-1.0, 1.0}) {
        auto mpc = controller(0.01, 0.01, 0.016541, 0.097297, 0.0321);
        const double initial = direction * 0.0019999995827674893;
        const double torque = direction * -0.0011845083208754659;
        mpc.predictTrajectory(0.0, initial, std::vector<double>(20, torque), positions, velocities);
        std::array<double, 2> reference{0.0, initial};
        for (int k = 0; k < 20; ++k) {
            for (int step = 0; step < 1000; ++step)
                reference = referenceStep(reference, torque, 1e-5, 0.016541, 0.097297, 0.0321);
            // 一阶积分的位置误差按步长与本段速度变化量约束。
            check(std::abs(positions[k] - reference[0]) <=
                  0.001 * std::abs(initial - reference[1]) + 1e-12);
            max_position_error = std::max(max_position_error, std::abs(positions[k] - reference[0]));
            max_velocity_error = std::max(max_velocity_error, std::abs(velocities[k] - reference[1]));
        }
    }
    check(max_velocity_error < 2e-5);

    for (const auto& invalid : {std::array<double, 5>{0.0, 0.001, 1.0, 0.1, 0.1},
        std::array<double, 5>{0.01, 0.0, 1.0, 0.1, 0.1},
        std::array<double, 5>{0.01, 0.001, 0.0, 0.1, 0.1},
        std::array<double, 5>{0.01, 0.001, 1.0, -0.1, 0.1},
        std::array<double, 5>{0.01, 0.001, 1.0, 0.1, -0.1},
        std::array<double, 5>{0.01, std::numeric_limits<double>::quiet_NaN(), 1.0, 0.1, 0.1}}) {
        bool rejected = false;
        try {
            auto mpc = controller(invalid[0], invalid[1], invalid[2], invalid[3], invalid[4]);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        check(rejected);
    }
    std::printf("MPC 积分验证通过，位置最大误差 %.9g rad，速度最大误差 %.9g rad/s\n",
                max_position_error, max_velocity_error);
}
