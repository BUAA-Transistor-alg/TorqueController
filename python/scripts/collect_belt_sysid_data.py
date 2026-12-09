"""直接力矩激励采集：多频叠加、平衡脉冲及独立验证波形。

默认输出试验计划；显式传入 --run 后连接设备。原始报文来自 C++ 接收队列，
时间统一使用 Linux CLOCK_MONOTONIC 纳秒。退出时发送零力矩并关闭自瞄。
"""

import argparse
import ctypes
import json
import math
from pathlib import Path
import random
import sys
import time

import numpy as np


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", action="store_true", help="连接设备并执行采集")
    parser.add_argument("--waveform", choices=["multisine", "sine"], default="multisine",
                        help="multisine 同时激励全部频率；sine 逐频采集")
    parser.add_argument("--amplitudes", type=float, nargs="+", default=[.05, .1, .2, .4],
                        help="整段多频信号的名义峰值，或单频及脉冲幅值；发送时不裁剪")
    parser.add_argument("--frequencies", type=float, nargs="+",
                        default=[1, 2, 3, 4, 5, 6, 8, 10, 12, 16, 18, 20, 22, 23, 24, 25, 26, 28, 30, 35])
    parser.add_argument("--repeats", type=int, default=2)
    parser.add_argument("--cycles", type=int, default=4, help="平台段至少包含的最低频率周期数")
    parser.add_argument("--minimum-duration", type=float, default=4)
    parser.add_argument("--rate", type=float, default=500, help="指令发送频率，Hz")
    parser.add_argument("--ramp", type=float, default=1, help="两端输入包络时长，秒")
    parser.add_argument("--rest", type=float, default=1, help="试验间零力矩记录时长，秒")
    parser.add_argument("--pulse-widths", type=float, nargs="+", default=[.04, .08],
                        help="多频试验附带的平衡脉冲基础宽度，秒；每段总长为四倍宽度")
    parser.add_argument("--max-angle-deg", type=float, default=75, help="相对启动位置的最大偏转")
    parser.add_argument("--max-speed", type=float, default=8, help="编码器及头部投影角速度上限，rad/s")
    parser.add_argument("--max-temperature", type=float, default=55)
    parser.add_argument("--max-chassis-speed", type=float, default=.3)
    parser.add_argument("--timeout", type=float, default=.05)
    parser.add_argument("--max-lateness", type=float, default=.02)
    parser.add_argument("--pitch-angle", type=float, help="固定 pitch 关节角，rad；省略时保持启动测量")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parents[2] / "data/belt_sysid")
    args = parser.parse_args()
    positive = [*args.amplitudes, *args.frequencies, *args.pulse_widths, args.rate, args.ramp, args.rest,
                args.minimum_duration, args.max_angle_deg,
                args.max_speed, args.max_temperature, args.max_chassis_speed, args.timeout, args.max_lateness]
    if any(not math.isfinite(x) or x <= 0 for x in positive) or args.repeats < 1 or args.cycles < 3:
        parser.error("振幅、频率、时长和保护阈值必须为有限正数，至少采集三个周期")
    if max(args.frequencies) * 10 > args.rate:
        parser.error("指令发送频率至少为最高激励频率的十倍")
    if min(args.pulse_widths) * args.rate < 5:
        parser.error("每个脉冲基础宽度至少包含五个发送周期")
    if args.pitch_angle is not None and not math.isfinite(args.pitch_angle):
        parser.error("pitch 关节角必须有限")
    return args


def envelope_terms(elapsed, duration, ramp):
    if ramp <= elapsed <= duration - ramp:
        return 1.0, 0.0, 0.0
    rising = elapsed < ramp
    s = (elapsed if rising else duration - elapsed) / ramp
    value = s**3 * (10 - 15*s + 6*s*s)
    slope = 30*s*s*(1-s)**2 / ramp * (1 if rising else -1)
    acceleration = 60*s*(1-3*s+2*s*s) / (ramp*ramp)
    return value, slope, acceleration


def multisine_template(args, repeat):
    frequencies = sorted(set(args.frequencies))
    duration = 2 * args.ramp + max(args.cycles / min(frequencies), args.minimum_duration)
    grid_rate = max(2000, 64 * max(frequencies))
    grid = np.linspace(0, duration, math.ceil(duration * grid_rate) + 1)
    omega = 2 * math.pi * np.asarray(frequencies)
    angles = grid[:, None] * omega[None, :]
    window = np.asarray([envelope_terms(float(t), duration, args.ramp) for t in grid])
    rng = np.random.default_rng(args.seed + repeat // 2)
    best = None
    indices = np.arange(len(frequencies))
    # 搜索较低峰值因子的相位，使各频率在给定整段振幅下获得更多激励能量。
    for candidate in range(32):
        if candidate == 0:
            phases = -math.pi * indices * (indices - 1) / len(frequencies) + rng.uniform(-math.pi, math.pi)
        else:
            phases = rng.uniform(-math.pi, math.pi, len(frequencies))
        sine, cosine = np.sin(angles + phases), np.cos(angles + phases)
        values = (window[:, 0] * sine.sum(axis=1) - 2 * window[:, 1] * (cosine/omega).sum(axis=1)
                  - window[:, 2] * (sine/(omega*omega)).sum(axis=1))
        peak = float(np.max(np.abs(values)))
        crest = peak / float(np.sqrt(np.mean(values * values)))
        if best is None or crest < best[0]:
            best = (crest, peak, phases)
    # 相邻两组整体反相，减少摩擦等方向相关效应造成的累计偏转。
    phases = best[2] + (math.pi if repeat % 2 else 0)
    return dict(waveform="multisine", duration=duration, ramp=args.ramp,
                envelope="balanced_quintic",
                frequencies_hz=frequencies, phases_rad=phases.tolist(),
                component_scale=1 / best[1], crest_factor=best[0], peak_grid_hz=grid_rate)


def make_plan(args):
    rng = random.Random(args.seed)
    plan = []
    templates = [multisine_template(args, repeat) for repeat in range(args.repeats)] if args.waveform == "multisine" else []
    for amplitude in sorted(set(args.amplitudes)):
        for repeat in range(args.repeats):
            purpose = "identification" if repeat == 0 else "validation"
            if args.waveform == "multisine":
                plan.append(dict(**templates[repeat], trial=len(plan), amplitude=amplitude,
                                 repeat=repeat, purpose=purpose))
                # +A、-A、+A 的持续时间为 T、2T、T，理想输入的面积和一阶时间矩均为零。
                for width in sorted(set(args.pulse_widths)):
                    plan.append(dict(waveform="balanced_pulse", trial=len(plan), amplitude=amplitude,
                                     repeat=repeat, purpose=purpose, duration=4 * width,
                                     pulse_width_s=width, polarity=1 if repeat % 2 == 0 else -1))
                continue
            frequencies = sorted(set(args.frequencies))
            rng.shuffle(frequencies)
            for frequency in frequencies:
                # 平台段包含完整周期；包络两端留足时间，避免引入力矩阶跃。
                duration = 2 * args.ramp + max(args.cycles / frequency, args.minimum_duration)
                for phase in (0.0, math.pi):
                    plan.append(dict(waveform="sine", trial=len(plan), amplitude=amplitude, frequency=frequency,
                                     repeat=repeat, purpose=purpose, phase=phase, duration=duration, ramp=args.ramp))
    return plan


def excitation(trial, elapsed):
    if not 0 <= elapsed <= trial["duration"]:
        raise ValueError("激励时间超出当前试验")
    if trial["waveform"] == "balanced_pulse":
        if elapsed == trial["duration"]:
            return 0.0
        width = trial["pulse_width_s"]
        sign = 1 if elapsed < width or elapsed >= 3 * width else -1
        return trial["amplitude"] * trial["polarity"] * sign
    if trial["waveform"] == "multisine":
        envelope, slope, acceleration = envelope_terms(elapsed, trial["duration"], trial["ramp"])
        value = 0.0
        # 对端点位置、速度均为零的辅助函数求二阶导数，使输入面积和一阶时间矩为零。
        for f, phase in zip(trial["frequencies_hz"], trial["phases_rad"]):
            omega = 2 * math.pi * f
            sine, cosine = math.sin(omega * elapsed + phase), math.cos(omega * elapsed + phase)
            value += envelope*sine - 2*slope*cosine/omega - acceleration*sine/(omega*omega)
        return trial["amplitude"] * trial["component_scale"] * value
    edge = min(elapsed, trial["duration"] - elapsed, trial["ramp"])
    envelope = .5 - .5 * math.cos(math.pi * edge / trial["ramp"])
    return trial["amplitude"] * envelope * math.sin(2 * math.pi * trial["frequency"] * elapsed + trial["phase"])


def phase_name(trial, elapsed):
    if trial is None:
        return "rest"
    if trial["waveform"] == "balanced_pulse":
        width = trial["pulse_width_s"]
        if elapsed >= trial["duration"]:
            return "pulse_end"
        return "pulse_outer" if elapsed < width or elapsed >= 3 * width else "pulse_reverse"
    if elapsed < trial["ramp"]:
        return "ramp_up"
    return "ramp_down" if elapsed > trial["duration"] - trial["ramp"] else "plateau"


def collect(args, plan):
    if sys.platform != "linux":
        raise RuntimeError("采集程序需要 Linux，以统一 C++ 接收时间和 Python 指令时间")
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from torque_controller import TcsRobotCommunication, TcsMcuSendPacket

    directory = args.output / f"run_{time.time_ns()}"
    directory.mkdir(parents=True, exist_ok=False)
    metadata = dict(schema_version=2, clock="CLOCK_MONOTONIC", status="incomplete",
                    arguments={k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()},
                    plan=plan, yaw_omega_offset=.05,
                    recv_pitch_scale=.043528, recv_pitch_offset=-1.200446,
                    send_pitch_scale=23.892378, send_pitch_offset=28.887766,
                    imu_mount="Ry(pi)", torque_unit="MCU command unit")
    def save_metadata():
        (directory / "session.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
    save_metadata()
    robot = TcsRobotCommunication()
    pitch = 0.0
    latest = {}
    counts = dict(mcu=0, imu=0, command=0)
    try:
        robot.recording()
        with (directory / "records.jsonl").open("x", encoding="utf-8") as stream:
            def write(record):
                stream.write(json.dumps(record, ensure_ascii=False, allow_nan=False) + "\n")
                counts[record["kind"]] += 1

            def drain():
                for record in robot.take_records():
                    kind = record["kind"]
                    if kind in latest and record["sample_id"] != latest[kind]["sample_id"] + 1:
                        raise RuntimeError(f"{kind} 接收样本编号不连续")
                    latest[kind] = record
                    write(record)

            deadline = time.monotonic() + 10
            while len(latest) < 2:
                drain()
                if time.monotonic() > deadline:
                    raise TimeoutError("等待 MCU/IMU 接收数据超时")
                time.sleep(.005)
            data = robot.get_latest_data()
            origin = data.mcu_packet.yaw_angle
            pitch = data.mcu_packet.pitch_angle if args.pitch_angle is None else args.pitch_angle
            metadata.update(origin_yaw=origin, pitch_angle=pitch, started_at_ns=time.monotonic_ns())
            save_metadata()
            print(f"记录目录：{directory}；试验数量：{len(plan)}", flush=True)

            def check():
                now = time.monotonic_ns()
                for kind in ("mcu", "imu"):
                    age = (now - latest[kind]["received_at_ns"]) * 1e-9
                    if age < 0 or age > args.timeout:
                        raise RuntimeError(f"{kind} 接收数据超时或时钟不一致")
                data = robot.get_latest_data()
                m, i = data.mcu_packet, data.imu_packet
                head_rate = i.gy * math.sin(m.pitch_angle) + i.gz * math.cos(m.pitch_angle)
                values = [m.yaw_angle, m.yaw_omega, m.pitch_angle, head_rate, m.chassis_imu_omega]
                if not all(math.isfinite(v) for v in values):
                    raise RuntimeError("接收反馈出现非有限数值")
                if m.auto_aim_switch != 1 or m.fold != 1:
                    raise RuntimeError("遥控自瞄开关未开启或云台未升起")
                if (abs(m.yaw_angle - origin) > math.radians(args.max_angle_deg) or
                        max(abs(m.yaw_omega), abs(head_rate)) > args.max_speed or
                        m.yaw_temperature >= args.max_temperature or
                        abs(m.chassis_imu_omega) > args.max_chassis_speed):
                    raise RuntimeError("角度、速度、温度或底盘运动超过采集保护阈值")

            def segment(trial, duration):
                start = time.monotonic_ns()
                ticks = math.ceil(duration * args.rate)
                for tick in range(ticks + 1):
                    scheduled = start + round(min(tick / args.rate, duration) * 1e9)
                    remaining = (scheduled - time.monotonic_ns()) * 1e-9
                    if remaining > 0:
                        time.sleep(remaining)
                    drain()
                    check()
                    now = time.monotonic_ns()
                    if (now - scheduled) * 1e-9 > args.max_lateness:
                        raise RuntimeError("发送调度超时，当前试验终止")
                    elapsed = min((now - start) * 1e-9, duration)
                    requested = excitation(trial, elapsed) if trial else 0.0
                    # 按计划原样发送，仅转换为协议要求的 float32 并保存实际值。
                    torque = ctypes.c_float(requested).value
                    if not math.isfinite(torque):
                        raise RuntimeError("发送力矩超出 float32 有限数值范围")
                    packet = TcsMcuSendPacket(auto_aim_enable=1, yaw_torque_only_mode=1,
                                             pitch_target_angle=pitch, yaw_torque=torque, fire=0)
                    submitted = time.monotonic_ns()
                    success = robot.send_to_mcu(packet)
                    write(dict(kind="command", trial=trial["trial"] if trial else None,
                               requested_torque=requested, sent_torque=torque, submitted_at_ns=submitted,
                               finished_at_ns=time.monotonic_ns(), scheduled_at_ns=scheduled,
                               success=success, elapsed_s=elapsed,
                               waveform=trial["waveform"] if trial else "rest",
                               phase_name=phase_name(trial, elapsed)))
                    if not success:
                        raise RuntimeError("力矩指令发送失败")
                    if tick % max(1, round(args.rate / 2)) == 0:
                        stream.flush()

            segment(None, args.rest)
            for trial in plan:
                print(f"试验 {trial['trial']}: {trial['waveform']}，振幅={trial['amplitude']}，"
                      f"时长={trial['duration']:.3f}s，用途={trial['purpose']}", flush=True)
                segment(trial, trial["duration"])
                segment(None, args.rest)
            drain()
            metadata["status"] = "complete"
    finally:
        try:
            error = sys.exc_info()[1]
            if error is not None:
                metadata["termination_reason"] = f"{type(error).__name__}: {error}"
            stopped = robot.send_to_mcu(TcsMcuSendPacket(auto_aim_enable=0, yaw_torque_only_mode=1,
                                                       pitch_target_angle=pitch, yaw_torque=0, fire=0))
            metadata.update(stop_command_succeeded=stopped, counts=counts, finished_at_ns=time.monotonic_ns())
            save_metadata()
            if not stopped:
                raise RuntimeError("退出时零力矩指令发送失败")
        finally:
            robot.stop()
            robot.close()


def main():
    args = arguments()
    plan = make_plan(args)
    if args.run:
        collect(args, plan)
    else:
        print(json.dumps(dict(trials=len(plan), duration_s=sum(p["duration"] + args.rest for p in plan) + args.rest,
                              plan=plan), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
