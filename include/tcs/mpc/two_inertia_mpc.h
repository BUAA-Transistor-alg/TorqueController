#pragma once

#if IS_INFANTRY_2

#include "tcs/communication/FusionFilter.h"
#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <vector>

namespace tcs {

// 力矩与角度采用实测辨识时的指令单位和输出轴坐标。
struct TwoInertiaParams {
    double motor_inertia = 0.0003368463650464145;
    double head_inertia = 0.00404806456542336;
    double stiffness = 5.907355477778722;
    double damping = 0.06573253807219884;
    double motor_viscous = 0.0010575488909165386;
    double head_viscous = 2.4270527145653777e-13;
    double motor_coulomb = 0.012772089259408804;
    double head_coulomb = 0.002402237953099743;
    double constant_torque = -0.00016393048494164894;
    double input_delay = 0.007824387982096384;
    double initial_gyro_bias = 0.0006896041577434441;
    double velocity_weight = 0.02;
    double relative_velocity_weight = 0.05;
    double twist_weight = 0.1;
    double observation_timeout = 0.05;

    void validate() const;
    double integrationStep() const;

    template<class T>
    std::array<T,4> derivative(const std::array<T,4>& x, const T& u, double disturbance,
                              double chassis_acceleration=0) const {
        const T belt = stiffness*(x[0]-x[2])+damping*(x[1]-x[3]);
        return {x[1], (u+constant_torque+disturbance-motor_viscous*x[1]-
            motor_coulomb*tanh(100.0*x[1])-belt)/motor_inertia-chassis_acceleration,
            x[3], (belt-head_viscous*x[3]-head_coulomb*tanh(100.0*x[3]))/head_inertia-chassis_acceleration};
    }

    template<class T>
    std::array<T,4> integrate(const std::array<T,4>& x, const T& u, double disturbance, double dt,
                             double chassis_acceleration=0) const {
        const auto shifted = [&](const std::array<T,4>& slope,double scale) {
            std::array<T,4> value;
            for (int i=0;i<4;++i) value[i]=x[i]+scale*slope[i];
            return value;
        };
        const auto a=derivative(x,u,disturbance,chassis_acceleration);
        const auto b=derivative(shifted(a,dt/2),u,disturbance,chassis_acceleration);
        const auto c=derivative(shifted(b,dt/2),u,disturbance,chassis_acceleration);
        const auto d=derivative(shifted(c,dt),u,disturbance,chassis_acceleration);
        std::array<T,4> value;
        for (int i=0;i<4;++i) value[i]=x[i]+dt/6*(a[i]+2.0*b[i]+2.0*c[i]+d[i]);
        return value;
    }
};

class TwoInertiaMpcController {
public:
    using Time=std::chrono::steady_clock::time_point;
    struct Estimate {
        std::array<double,4> motion{}; // 电机位置、速度，头部位置、速度
        double heading_bias=0;
        double gyro_bias=0;
        double disturbance=0;
        double chassis_acceleration=0;
        Time time{};
    };
    struct Result {
        double torque=0;
        std::array<double,4> next{};
        std::vector<double> head_prediction;
        std::vector<double> motor_prediction;
    };

    TwoInertiaMpcController(double dt,int horizon,double max_torque,double max_torque_rate,
        double Q,double R,double Rd,int max_iter,double smooth_eps,double integral_gain,
        const TwoInertiaParams& parameters);

    Estimate observe(const YawChassisFusion::McuPrimaryOutput& motor,
        const YawChassisFusion::StrictPose& imu,Time time,bool integral_enable);
    Result step(const Estimate& state,const std::vector<double>& head_reference);
    Result zeroCommand(const Estimate& state);
    void commandSent(double torque,Time submitted_at);
    const TwoInertiaParams& parameters() const { return p_; }

    // 使用已提交的历史力矩处理输入延迟；未来序列以 state.time 为起点。
    std::vector<std::array<double,4>> predict(const Estimate& state,const std::vector<double>& torque) const;

private:
    friend class TwoInertiaCost;
    // 电机角度/速度、头部角度/速度、航向偏差、陀螺仪偏置、附加扰动力矩。
    using Vector=Eigen::Matrix<double,7,1>;
    using Matrix=Eigen::Matrix<double,7,7>;
    struct Filter {
        Time time{};
        Vector x=Vector::Zero();
        Matrix covariance=Matrix::Zero();
        Time chassis_time{};
        double chassis_rate=0,chassis_acceleration=0;
    };
    struct Measurement { Time time; bool motor; double angle; double rate; double chassis_rate; };
    struct Command { Time time; double torque; };
    struct Segment { double dt; int index; double torque; bool endpoint; };

    double commandAt(Time time) const;
    Time nextCommandEffect(Time time,Time end) const;
    void propagate(Filter& filter,Time end,bool integral_enable) const;
    void correct(Filter& filter,const Measurement& measurement) const;
    std::vector<Segment> integrationPlan(Time start) const;

    template<class T>
    void rollout(const Estimate& initial,const std::vector<T>& torque,const std::vector<Segment>& plan,
                 std::vector<std::array<T,4>>& output) const {
        std::array<T,4> x;
        for (int i=0;i<4;++i) x[i]=T(initial.motion[i]);
        output.clear(); output.reserve(N_);
        for (const auto& segment:plan) {
            const T u=segment.index<0?T(segment.torque):torque[segment.index];
            x=p_.integrate(x,u,initial.disturbance,segment.dt,initial.chassis_acceleration);
            if (segment.endpoint) output.push_back(x);
        }
    }

    TwoInertiaParams p_;
    double dt_,max_torque_,rate_step_,Q_,R_,Rd_,smooth_eps_,integral_gain_;
    int N_,max_iter_;
    double max_step_,previous_torque_=0,decision_latency_=0;
    bool initialized_=false;
    Filter anchor_;
    Time last_motor_{},last_imu_{};
    std::deque<Command> commands_;
    std::deque<Measurement> measurements_;
    std::vector<double> previous_sequence_;
};

} // namespace tcs
#endif
