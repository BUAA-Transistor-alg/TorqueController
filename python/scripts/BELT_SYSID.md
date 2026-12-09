# 多频及瞬态双惯量辨识采集

停止自瞄主程序及其他串口控制程序，保持底盘静止、云台升起，开启遥控自瞄开关。
动态库需要包含逐包接收队列接口；主仓库 `./build.sh` 提供对应的构建产物。
Python 环境需要安装 NumPy。

在主仓库目录查看计划，此命令不连接设备：

```bash
python3 sub_module/TorqueController/python/scripts/collect_belt_sysid_data.py
```

执行采集：

```bash
TCS_LIB="$PWD/build/libtcs_robot_comm_c.so" python3 sub_module/TorqueController/python/scripts/collect_belt_sysid_data.py --run
```

## 默认计划

总时长约 **76.84 秒**，不包含连接设备与文件处理耗时。默认计划为 24 个试验，
按 0.05、0.1、0.2、0.4 四档指令力矩幅值递增组织，每档有两组不同波形。
每组包括以下片段，片段之间持续发送并记录一秒零力矩：

| 片段 | 输入 | 时长 |
| --- | --- | ---: |
| 多频叠加 | 同时包含全部 20 个频率，两端各一秒五次多项式包络、平台四秒 | 6 秒 |
| 快速平衡脉冲 | +A 40 ms、−A 80 ms、+A 40 ms | 0.16 秒 |
| 较长平衡脉冲 | +A 80 ms、−A 160 ms、+A 80 ms | 0.32 秒 |

第二组多频信号整体反相，脉冲极性反转，用于留出验证与方向响应比较，并减少累计偏转。
两组属于反相重复试验；增加组数时，每两组使用新的相位组合。
相同组号的多频相位在各档振幅之间保持一致，便于检查振幅相关的增益、相位与谐波。
平衡脉冲的理想输入面积及一阶时间矩均为零；实际位移仍受摩擦、底盘运动及其他动态影响。
多频信号同时包含包络导数补偿项，使整段理想输入面积及一阶时间矩也为零。
平台段保持原始多频叠加；补偿项仅出现在启动和停止包络中，用于减少累计偏转。

默认多频信号同时覆盖 **1、2、3、4、5、6、8、10、12、16、18、20、22、23、24、25、26、28、30、35 Hz**。
每次多频运动即包含所有这些频率，用于补充 22–23 Hz 附近的响应信息。
发送频率为 500 Hz，使用真实发送时间重建实际输入。

`--amplitudes` 表示整段多频信号的名义峰值；每个频率分量的幅值为
`amplitude * component_scale`。程序在计划阶段选择较低峰值因子的相位并缩放信号，
缩放系数及各频率相位完整保存到计划。名义峰值通过高密度时间网格估计。
发送过程中不进行力矩幅值裁剪，也不限制力矩变化率；脉冲边沿按计划直接发送。

## 自定义计划

只修改力矩幅值，其余保持默认：

```bash
TCS_LIB="$PWD/build/libtcs_robot_comm_c.so" python3 sub_module/TorqueController/python/scripts/collect_belt_sysid_data.py --run --amplitudes 0.1 0.2 0.4
```

自定义频率与脉冲宽度：

```bash
python3 sub_module/TorqueController/python/scripts/collect_belt_sysid_data.py --frequencies 2 4 6 8 10 12 16 18 20 22 24 26 28 30 35 --pulse-widths 0.04 0.08
```

`--repeats` 指定每档组数，`--seed` 决定相位搜索；`--minimum-duration` 和 `--cycles`
决定多频平台时长，取最低频率所需周期时长与最短平台时长中的较大值。
`--ramp`、`--rest` 分别指定多频包络时长与零力矩记录时长。
`--waveform sine` 使用逐频、正反相位试验；该模式不附带平衡脉冲。

## 采集与中止

采集直接发送 yaw 力矩，固定 pitch 到启动时的测量角度；可通过 `--pitch-angle`
指定关节角。角度、速度、温度、底盘运动、反馈超时和发送调度超时触发终止，
已经采集的数据保留。角度与速度中止阈值分别通过 `--max-angle-deg`、`--max-speed` 设置。
这些中止条件不会修改发送波形。Ctrl+C 退出也执行零力矩发送并关闭自瞄。

## 数据记录

数据默认保存到子模组 `data/belt_sysid/run_<时间戳>/`：

- `session.json`：schema_version=2，完整试验计划、频率、相位、分量缩放、波形用途、标定值、完成状态、退出发送结果及记录数量。
- `records.jsonl`：MCU、IMU 逐包记录及实际发送指令，按 `kind` 区分。

MCU 保留原始编码器、pitch、底盘航向与角速度、温度、自瞄和折叠状态；IMU 同时保留原始报文和
`Ry(pi)` 安装补偿后的测量。每条接收记录有独立样本编号与 C++ 接收时间，时间统一使用
Linux CLOCK_MONOTONIC 纳秒。指令保留 `requested_torque`、float32 `sent_torque`、
`submitted_at_ns`、`finished_at_ns`、`scheduled_at_ns`，并增加 `waveform` 和 `phase_name`。

计划中的 `purpose=identification` 对应第一组；后续组标记为 `validation`。
`multisine`、`balanced_pulse` 与 `sine` 使用各自的计划字段，分析时按波形类型读取。
零力矩记录的 `trial` 为 null，仍保留发送时间与传感器反馈。

后续辨识以实际 `sent_torque` 的保持输入及各传感器时间为准，检查执行动态、两侧运动、
制动与换向响应，同时对独立组做自由预测验证。发送成功表示主机串口提交成功，
当前协议没有电控实际执行力矩及执行时间反馈，参数采用指令单位下的等效数值。
