AI生成的说明，看了一下基本没有问题，主要用RobotController就行了，C API和python那些是测试用的，基本不用管

# TorqueController — 云台偏航轴力矩控制系统

RoboMaster 云台偏航轴（yaw）力矩控制系统：上位机通过 USB 串口与电控 MCU、独立 IMU 通信，以 MCU 编码器提供实时反馈，结合头部 IMU 修正底盘姿态，用 **MPC（模型预测控制）** 求解力矩指令，并通过 C++ / Python 两种方式驱动实车。

核心：**`RobotController` 一体化封装类** —— 外部程序只需实例化一个类即可完成"通信 + 融合 + MPC 求解 + 后台发送（周期由 `mpc_loop_period` 指定，默认示例 100Hz）"的全部控制闭环。

---

## 1. 模块标识与"作为子模组共存"（pfx = `tcs`）

本仓库可作为**子模组**与其它子模组（例如同源的双级 yaw 仓库 `TorqueControllerForBigSmallYaw`，
pfx = `tcbs`）一起被父工程 `add_subdirectory()` 引入，并在同一进程内同时加载两个 `.so`
而不互相干扰。为此全仓库统一前缀化，约定如下：

| 项目 | 约定 | 本仓库示例 |
|---|---|---|
| CMake target | `tcs_<原名>`，并加 ALIAS `tcs::<原名>` | `tcs_communication` / `tcs::communication`、`tcs_robot_comm_c` / `tcs::robot_comm_c` |
| 产物文件名 | 库使用 `tcs_` 前缀，控制演示与标定程序保留原名 | `libtcs_robot_comm_c.so`、`libtcs_communication.a`、`control_demo`、`pitch_calibration` |
| ctest 名 | `tcs_<原名>` | `tcs_c_api_smoke` |
| C ABI 符号 | `tcs_` 前缀 | `tcs_robot_comm_create`、`tcs_mpc_controller_step` |
| C 类型 / 宏 | `Tcs` 驼峰 / `TCS_` 前缀 | `TcsRobotLatestData_C`、`TCS_ROBOT_CONTROLLER_H` |
| 头文件路径 | 物理位于 `include/tcs/...`，一律 `#include "tcs/..."` | `#include "tcs/RobotController.h"` |
| C++ 命名空间 | 全部在 `namespace tcs` 内（`mcu`/`imu` 成为子命名空间） | `tcs::RobotController`、`tcs::mcu::SendPacket` |
| C API 头 | **例外**：`include/tcs/c_api/RobotCommunicationC.h` 保持合法 C11 + `extern "C"`，不进 C++ 命名空间 | — |
| CMake cache 变量 | `TCS_` 前缀 | `TCS_UDEV_LIBRARY` |
| Python 类名 | `Tcs` 前缀 | `TcsRobotCommunication`、`TcsRobotLatestData` |
| Python 库路径环境变量 | `TCS_LIB` 优先，`TORQUE_CONTROLLER_LIB` 兼容 | — |

父工程侧用法：

```cmake
add_subdirectory(<本仓库路径> ${CMAKE_BINARY_DIR}/tcs EXCLUDE_FROM_ALL)
target_link_libraries(your_target PRIVATE tcs::robot_comm_c)
```

作为子目录时本仓库**不**调用 `project()` / `enable_testing()`，也**不**使用
`add_compile_options` / `include_directories` / 全局 `CMAKE_*` 设置；C++17 通过
`target_compile_features(... cxx_std_17)` 逐 target 指定，include 目录只暴露 `include`
这一层（不再暴露 `include/communication`、`include/mpc` 等二级目录，避免裸路径撞车）。

---

## 2. 构建

依赖：Linux、libudev、Ceres（`find_package(Ceres)`）、g++（C++17）；`test_control` 还需 SDL2、OpenGL、FreeType 开发库和 DejaVu Sans Mono 字体；Python 侧还需 `pygame`、`numpy`、`torch`（仅辨识用）。

```bash
bash ./build.sh            # 等价于 cmake + make -j$(nproc)
```

IMU 固定采用绕 Y 轴旋转 180° 的安装补偿，在子模组目录执行：

```bash
cmake -S . -B build
cmake --build build -j2
ctest --test-dir build --output-on-failure
```

`ImuCommunication` 在报文通过 CRC 校验后统一转换数据，
`control_demo`、`pitch_calibration`、`test_control` 和 `RobotController` 均使用转换后的数据。
角速度和加速度的 X、Z 分量反向，Y 分量保持原值；ZXY 姿态右乘 `Ry(π)`，
`euler_yaw`、`euler_pitch` 保持原值，`euler_roll` 增加 π 并归一化到 `(-π, π]`。
报文布局保持原值，输出结构体的 `crc32` 保留接收值，仅用于记录原始报文的校验值。

产物（`build/`）：

| 产物 | 说明 |
|---|---|
| `libtcs_robot_comm_c.so` | C API + `tcs::RobotController` 动态库（供 Python ctypes 与外部 cpp 链接） |
| `libtcs_communication.a` | 通信静态库（工具程序用） |
| `control_demo` | 正弦目标控制演示（使用 `tcs::RobotController`） |
| `tcs_test_serial` | 串口通信测试 |
| `test_control` | 只接收 IMU/MCU，实时显示底盘和云台姿态；支持 `--demo` 模拟数据 |
| `pitch_calibration` | pitch 轴标定 |
| `fold_demo` | 接收 MCU 的 `fold` 字段，首次接收及状态变化时显示：`0` 为云台折叠，`1` 为云台升起；运行 `./build/fold_demo`，Ctrl+C 退出 |
| `tcs_test_c_api_smoke` | C ABI / 命名空间自检（ctest 名 `tcs_c_api_smoke`，无硬件可跑） |

---

## 3. `RobotController` 使用方法（核心）

头文件：`include/tcs/RobotController.h`（链接 `libtcs_robot_comm_c.so`；类在 `namespace tcs` 内）。

### 3.1 构造

MCU 主导位姿重建直接采用编码器角度与角速度。头部 IMU 更新时，将 MCU yaw
参考按角速度外推到 IMU 采样时刻，再以 0.5Hz 带宽修正底盘航向偏差和 pitch/roll。
`getState().strict` 使用 Ceres 联合求解底盘姿态与关节角，保持原始头部 IMU 姿态，
并严格满足 `R_head = R_chassis Rz(yaw_joint) Rx(pitch_joint)`。
底盘参考局部 x/y/z 旋转置信尺度分别为 0.30°、0.30°、0.20°。
`mcu_at_imu` 保存与 IMU 同时刻的参考；两类测量到齐后该字段有效。
双惯量状态估计使用编码器电机角度/速度和 IMU 头部角度/速度，联合估计航向偏差、
gyro 偏置及附加扰动力矩。世界目标减去外推后的底盘航向，得到头部关节参考；
头部观测已包含联合姿态的 yaw 修正。发送 pitch 时减去同一姿态快照的 pitch 修正量。

构造函数末尾的 `MPCController::Parameters` 接收电机、头部惯量，传动刚度与阻尼，两侧摩擦，
输入延迟及头部速度、相对速度、扭转角的代价权重。更换车辆时传入对应的参数即可。
`MPCController::defaultParameters()` 返回最新实测辨识值，调用方可以修改该副本后传入控制器。
内部参数存储、校验、动力学方程与 RK4 积分封装在 `MPCController` 的 `private` 中。
控制端按各自报文时间更新观测，超过 `observation_timeout` 时立即报告错误。
预测使用成功提交的实际力矩历史处理输入延迟；RK4 子步上限为 1ms，并满足摩擦及弹性模态尺度。
MPC 跟踪头部位置与速度，发送电机侧位置/速度预测，力矩同时受幅值及变化率约束。
`integral_enable` 开启附加慢速扰动力矩估计，`integral_gain` 为该状态的过程噪声尺度。

```cpp
#include "tcs/RobotController.h"

// 所有 C++ 类型都在 namespace tcs 内（本仓库源码内部用 tcs:: 全限定名，下同）
// dt_control: 控制周期（秒）；N: MPC 预测步数
// parameters：双惯量辨识参数、输入延迟与附加代价，见 tcs::MPCController::Parameters。
// max_torque/max_torque_rate: 约束（N·m / N·m/s）
// Q/R/Rd/max_iter: MPC 代价权重与迭代上限
//   （目标函数: 位置跟踪误差 = Q·sqrt(err²+smooth_eps)（平滑绝对值），
//    控制量 = R·u²、力矩变化率 = Rd·Δu²（均方误差））
// smooth_eps: 位置误差平滑绝对值常数 a（sqrt(err²+a) 中的 a，很小的正数，
//             默认 1e-4；可省略）
// integral_gain：附加扰动力矩估计的过程噪声尺度（必须传参）
// mpc_loop_period: McuMpcController 后台 loop 周期（秒，必须传参，无默认值；
//                   0.01 = 100Hz）
// mcu_linear_params: MCU 数据线性映射标定参数（默认构造为当前标定值）
// sequence_mode: 是否选择序列模式（默认 false）
tcs::RobotController rc(0.01, 20,
                        1.0, 40.0, 5.0, 0.05, 0.1, 30,
                        0.01,
                        0.01,
                        tcs::McuDataPreprocessor::LinearParams{});
// 显式指定模型：构造函数末尾传入 sequence_mode、smooth_eps、MPCController::Parameters。
```

构造内部自动完成：建立 MCU/IMU 串口通信与融合滤波器（`tcs::RobotCommunication`）、建立 yaw MPC 封装（`tcs::McuMpcController`，含参考序列 + 求解 + **后台发送线程**，周期 = `mpc_loop_period`，线程已自动启动）。

### 3.2 设置目标（直通 `tcs::McuMpcController::set`）

```cpp
// 参数顺序: auto_aim_enable, yaw_torque_only_mode, target_yaw, pitch_target_angle,
//           fire, integral_enable（必须传参）
// target_yaw 会自动转换到与 strict.worldYawReference() 接近的等效角。
// integral_enable=true：估计附加慢速扰动力矩并纳入模型预测。
// integral_enable=false：关闭附加扰动力矩估计。
rc.set(true,   // auto_aim_enable
       true,   // yaw_torque_only_mode，仅施加求解力矩
       1.57,   // target_yaw (rad，多圈语义)
       0.1,    // pitch_target_angle (rad)
       false,  // fire
       false); // integral_enable，附加扰动估计开关
```

每次调用即更新目标，后台发送线程（周期 = `mpc_loop_period`，默认示例 100Hz）持续读取最新目标、求解 MPC 并发送 MCU。

（C ABI 用户注意：C 侧导出的是 `tcs_robot_comm_*` / `tcs_mcu_mpc_*` / `tcs_mpc_controller_*`，
结构体为 `Tcs*_C`，见 `include/tcs/c_api/RobotCommunicationC.h`。）

### ⚠️ 重点：yaw 轴控制延后 dt_control × N

- **yaw 轴**：传入 `set` 的 `target_yaw` 会进入**内部延迟缓冲**（保留最近 N 个目标，即延迟 `dt_control × N` = 0.01 × 20 = **0.2s**）。MPC 的参考序列使用**延迟后的目标**（可通过 `st.mpc.delayed_target` 查看当前实际参考）。因此 **yaw 的实际响应相对输入目标延后约 0.2s**（有意设计：MPC 在预测窗口内跟踪延迟目标，模拟目标前瞻语义）。
- `pitch_target_angle` 减去联合姿态的 `pitch_correction` 后发送；`auto_aim_enable`、`yaw_torque_only_mode`、`fire` 使用最新设置值发送。

若需调整 yaw 延迟时长，改变构造参数 `N`（或 `dt_control`）即可：延迟 = `dt_control × N`。

### 3.3 获取统一状态（按来源分组）

```cpp
auto st = rc.getState();

st.mcu    // MCU 原始数据（经预处理）：yaw_angle 多圈、yaw_omega、pitch_angle、chassis_imu_*、温度等
st.imu    // IMU 原始数据：gx/gy/gz、ax/ay/az、euler_yaw/pitch/roll、dt_one_tenth_ms
st.fused  // MCU 实时输出：yaw_pos/yaw_rate、chassis_yaw/pitch/roll、world_yaw、chassis_imu_omega
st.strict // 联合姿态、mcu_at_imu、yaw/pitch_correction、base_correction、rotation_residual
st.mpc    // MPC 状态：yaw_target_angle / yaw_target_velocity / yaw_torque / delayed_target
          //   + integral      （所估计附加扰动力矩的相反数）
          //   + loop_fps      （McuMpcController 后台 loop 真实帧率，滑动平均，帧/秒）
          //   + ref_sequence  （头部关节目标序列，N 个）
          //   + pred_sequence （头部预测位置序列，N 个，与 ref 逐点对应）
```

### 3.4 完整示例

```cpp
#include "tcs/RobotController.h"
#include <cmath>
#include <thread>
#include <chrono>

int main() {
    tcs::RobotController rc(0.01, 20,
                            1.0, 40.0, 5.0, 0.05, 0.1, 30,
                            0.01, 0.01, tcs::McuDataPreprocessor::LinearParams{});
    // 等待融合就绪
    while (!rc.getState().fused.valid)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

    double t = 0;
    while (true) {
        rc.set(true, true, 0.5 * std::sin(t), 0.1, false, false);   // 正弦目标
        auto st = rc.getState();
        // 用 st.mcu / st.imu / st.fused / st.mpc 做任何事
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        t += 0.01;
    }
}
```

更完整的正弦单轴演示见 `src/control_demo.cpp`（其中演示了 `using namespace tcs;` 的写法）。

---

## 4. 其他可运行程序

### 4.1 C++ 程序（`build/`）

| 程序 | 说明 |
|---|---|
| **`control_demo`** | 使用 `tcs::RobotController` 的正弦控制演示：3s 周期正弦控制 `target_yaw`（±30°）与 `pitch_target_angle`（−10°~+20°），两者相位差 90°。Ctrl+C 退出 |
| **`tcs_test_serial`** | 串口通信自检：打印 MCU 回传的 yaw/pitch/温度/底盘 IMU 等字段，验证通信链路 |
| **`test_control`** | 只接收 IMU/MCU 数据，显示融合姿态；圆锥台表示底盘，长方体表示云台，白色线框表示安装补偿后的 IMU 朝向 |
| **`pitch_calibration`** | pitch 轴标定工具：采集 IMU pitch 与 MCU pitch 对应关系，用于生成 `tcs::McuDataPreprocessor` 的线性标定参数 |
| **`tcs_test_c_api_smoke`** | C ABI / 命名空间自检（`ctest -R tcs_c_api_smoke`）：协议布局、CRC 数值、C API 句柄与 MPC 求解器、`tcs::RobotController` 全链路，无硬件可跑 |

运行姿态调试程序：`./build/test_control`。鼠标左键拖动旋转视角，滚轮缩放，`R` 重置视角，`F` 显示融合姿态，`S` 显示严格反解姿态，`Esc` 退出。右侧显示安装补偿后的 IMU、原始 MCU、标定后的 MCU、融合与严格反解数据，以及接收计数和数据年龄；超过 0.5 秒未更新时显示 `STALE`。

模型使用 ZXY 旋转约定，pitch 绕 x 轴，云台朝向为 +Y。IMU 安装补偿自动应用于融合输入和白色线框。车辆世界位置固定，几何尺寸与关节高度为示意值，集中定义在 `src/test_control.cpp` 开头。程序没有串口发送调用。默认字体路径为 `/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf`，可以通过 `--font PATH` 指定；`--frames N --screenshot PATH.bmp` 可在运行指定帧数后保存窗口截图并退出。

查看模型效果：`./build/test_control --demo`。该模式按照当前安装选项生成模拟 IMU 数据，经过安装补偿与实际融合滤波器后显示，窗口标注 `DEMO`，不打开串口。

独立构建默认启用姿态窗口；在父工程中构建时传入 `-DTCS_BUILD_POSE_VIEWER=ON`，然后执行 `cmake --build build --target tcs_test_control`。依赖包为 `libsdl2-dev`、`libgl-dev`、`libfreetype6-dev`、`fonts-dejavu-core`。

### 4.2 Python 脚本（`python/scripts/`，用 `PYTHONPATH=python python3 python/scripts/xxx.py` 运行）

| 脚本 | 说明 |
|---|---|
| **`pygame_control_mpc.py`** | 实车 MPC 控制：鼠标控制 yaw（MPC，可选 TrajectoryPlanner 平滑，目标延迟在 C++ 内）+ pitch，上方角度视图 + 下方 Angle/Velocity/Torque 波形。点击锁定持续捕获鼠标，TAB 切换相对/绝对模式 |
| **`pygame_control.py`** | 非 MPC 演示：yaw 用 TrajectoryPlanner 平滑轨迹（位置+速度跟踪模式，力矩为 0）+ pitch，结构与上者类似 |
| **`trajectory_viz.py`** | TrajectoryPlanner 轨迹规划器可视化（位置/速度/加速度/jerk 波形） |
| **`collect_sysid_data.py`** | 系统辨识数据采集：按目标轨迹驱动云台，100Hz 精确采样力矩/位置/角速度到 `data/sysid_samples/` |
| **`param_ident.py`** | 系统辨识：PyTorch 可微分仿真 + 梯度优化，拟合 J/τ_c/b/τ_d；终端打印参数，使用 `--output-dir` 保存参数、训练历史和对比图 |

在父工程根目录运行参数辨识：

```bash
python3 sub_module/TorqueController/python/scripts/param_ident.py \
  --data-dir /path/to/samples --initial-params 0.0056 0.006 0.0001 0 \
  --epochs 50000 --patience 1000 --output-dir analysis/sysid_fit --no-show
```

`--initial-params` 依次设置 `J`、`tau_c`、`b`、`tau_d` 的初始值，
默认值为 `0.0056 0.006 0.0001 0`；前三个初始值必须为正。
每轮在全部训练文件的固定 0.1 秒窗口上评估损失；累计改善至少 `--min-delta`
（默认 `1e-6`）时重置等待计数，连续 `--patience` 轮无充分改善时结束训练。
默认最大轮数为 50000，默认 patience 为 1000。最终返回固定窗口损失最低时的参数。
固定窗口来自训练数据。输出目录包含 `best_parameters.json`、`fit_result.json`、
`training_history.npz` 和 `fit_comparison.png`；
省略 `--no-show` 时显示绘图窗口。

### 4.3 Python 底层接口（`python/torque_controller/`）

`TcsRobotCommunication`（ctypes 封装 C API，动态库为 `build/libtcs_robot_comm_c.so`）提供：

```python
from torque_controller import TcsRobotCommunication
r = TcsRobotCommunication()
r.get_latest_data()          # MCU/IMU 原始数据
r.get_fused_data()           # 融合滤波器输出（yaw_pos/yaw_rate/chassis/imu_yaw）
r.send_to_mcu(pkt)           # 手动发送 McuSendPacket
r.create_mpc(**kw)           # yaw MPC 求解器（返回发送值，不发送）
r.create_mcu_mpc(**kw)       # 实车 MPC 控制封装（后台自动发送，周期默认 100Hz）
```

---

## 5. 目录结构

```
include/tcs/         # 唯一对外暴露的 include 根（一律 #include "tcs/..."）
  communication/   # 通信头文件（协议/串口/预处理/融合滤波器）
  mpc/             # MPC 头文件（求解器 / yaw MPC / MCU 控制封装）
  common/          # 通用工具（FrameRateCounter 帧率计数器）
  c_api/           # C 接口头文件（纯 C11 + extern "C"）
  RobotController.h  # 一体化封装类
tests/             # 自检程序（ctest 名带 tcs_ 前缀）
src/
  communication/   # 通信实现
  mpc/             # MPC 实现
  common/          # 通用工具实现
  c_api/           # C 接口实现
  RobotController.cpp
  control_demo.cpp / test_serial.cpp / pitch_calibration.cpp   # 工具程序
python/
  torque_controller/   # Python ctypes 封装
  scripts/             # 控制/采集/辨识/可视化脚本
mpc/（历史目录已并入 src/mpc + include/tcs/mpc）
```

---

## 6. 数据流

```mermaid
flowchart TD
    MCU[MCU 编码器与底盘航向] --> Fusion[MCU 主导位姿重建]
    IMU[头部 IMU] --> Fusion
    Fusion --> Fused[实时编码器反馈与重建姿态]
    Fusion --> Strict[Ceres 底盘姿态与关节角联合优化]
    Strict --> Vision[视觉姿态与弹道计算]
    Vision --> Target[世界目标序列]
    Strict --> Reference[头部关节参考转换]
    Target --> Reference
    Reference --> MPC[MPC 求解]
    Fused --> Observer[双惯量状态估计]
    Strict --> Observer
    Observer --> MPC
    MPC --> Send[MCU 指令发送]
```

## 7. 注意事项

- **yaw 轴单目标模式延后 `dt_control × N`（默认 0.2s）**：`set` 的 `target_yaw` 经内部延迟缓冲后进入 MPC 参考序列；pitch 目标减去姿态修正量后发送。
- `target_yaw` 为多圈连续角度，`set` 内自动卷绕到与 `strict.worldYawReference()` 接近的等效角
- 底盘 pitch/roll 通过头部 IMU 与关节编码器反解后低通修正，底盘航向使用 `chassis_imu_yaw/omega`。
- 实机使用前建议先运行 `tcs_test_serial` 确认通信，再运行 `control_demo` 验证控制，最后使用 `pygame_control_mpc.py` 交互控制。
- 主程序通过 `robot_controller.two_inertia` 配置构造 `MPCController::Parameters`；约束及 Q/R/Rd 在 `robot_controller` 中配置。
- 所有 C++ 类型都在 `namespace tcs` 内（`tcs::RobotController`、`tcs::YawChassisFusion`、
  `tcs::mcu::SendPacket` …），C ABI 符号带 `tcs_` 前缀、C 类型带 `Tcs` 前缀——与子模组
  `tcbs` 同进程共存时不会串符号。父工程若原先写的是 `RobotController::State`，
  现应改为 `tcs::RobotController::State`
