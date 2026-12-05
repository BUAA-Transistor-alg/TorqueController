# 皮带传动辨识采集

`collect_belt_sysid_data.py` 独立运行，发送多频正弦叠加的 yaw 力矩。每次执行采集一组记录，底盘需要固定，其他控制程序需要停止发送指令。

在 UnifiedAutoAimPipeline 根目录执行：

```bash
cmake --build build --target tcs_robot_comm_c -j2
TCS_LIB="$PWD/build/libtcs_robot_comm_c.so" python3 sub_module/TorqueController/python/scripts/collect_belt_sysid_data.py
```

默认控制周期为 10ms，力矩峰值为 0.25N·m，变化率上限为 15N·m/s。激励包含 0.5、0.75、1、1.5、2、3、4、5、6、8、10、12Hz，使用 Schroeder 相位和首尾渐变包络。执行过程包含 2 秒编码器位置保持、2 秒零力矩、24 秒激励、6 秒零力矩衰减记录，结束时发送零力矩。实际发送值经过幅值与变化率限制，辨识输入应当使用 `sent_torque_nm`。

参数通过 `--help` 查看，例如：

```bash
TCS_LIB="$PWD/build/libtcs_robot_comm_c.so" python3 sub_module/TorqueController/python/scripts/collect_belt_sysid_data.py --amplitude 0.25 --duration 24 --max-excursion-deg 25
```

程序要求 MCU 自瞄开关开启且云台展开。温度达到 55°C、编码器相对起始位置转动超过 25°、传感器报文超过 50ms 未更新、原始记录丢失或发送失败时，程序终止采集并发送零力矩。上述阈值通过命令行参数设置。异常退出时保存已有记录，并将 `metadata.complete` 标记为 `false`。

输出位于 TorqueController 的 `data/belt_sysid_samples/`，每个 NPZ 包含：

- `imu`：每个有效 IMU 报文的样本编号、C++ 接收时间、完整原始协议包与安装补偿后的协议包。
- `mcu`：每个有效 MCU 报文的样本编号、C++ 接收时间、完整原始协议包与单位转换后的协议包。
- `commands`：计划发送时间、发送调用开始和结束时间、请求力矩、实际发送力矩、实验阶段、发送结果。
- `metadata`：JSON 字符串，包含参数、频率、阶段名称、完成状态及异常原因。

接收时间和发送时间均来自 C++ `steady_clock`，单位为纳秒。IMU 与 MCU 按照各自原始接收频率保存；Python 批量取出 C++ 接收队列。发送成功表示通信接口返回成功，记录不包含电机实际输出力矩反馈。安装补偿后的陀螺仪与 MCU 单位转换后的角度、角速度可用于比较云台负载侧和编码器侧运动。

离线检查文件完整性：

```bash
TCS_LIB="$PWD/build/libtcs_robot_comm_c.so" python3 sub_module/TorqueController/python/scripts/collect_belt_sysid_data.py --check-file sub_module/TorqueController/data/belt_sysid_samples/belt_sysid_时间戳.npz
```
