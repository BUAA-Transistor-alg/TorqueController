"""皮带传动辨识独立采集程序：多频力矩，C++ 逐包保存 IMU 与 MCU 原始记录。"""

import argparse
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from torque_controller import (
    TcsRobotCommunication, TcsMcuSendPacket, TcsImuReceiveRecord, TcsMcuReceiveRecord,
)

COMMAND_DTYPE = np.dtype([
    ('scheduled_at_ns', '<i8'), ('send_started_at_ns', '<i8'), ('send_finished_at_ns', '<i8'),
    ('requested_torque_nm', '<f8'), ('sent_torque_nm', '<f8'), ('phase', '<i4'),
    ('send_succeeded', '?'),
])
FREQUENCIES = (.5, .75, 1., 1.5, 2., 3., 4., 5., 6., 8., 10., 12.)


def record_array(records, record_type):
    return np.frombuffer(records, dtype=np.dtype(record_type), count=len(records)).copy()


def validate_records(records, name):
    if len(records) == 0:
        raise ValueError(name + ' 没有记录')
    if np.any(np.diff(records['received_at_ns']) <= 0):
        raise ValueError(name + ' 时间戳未严格递增')
    if np.any(np.diff(records['sample_id'].astype(np.int64)) != 1):
        raise ValueError(name + ' 样本编号不连续')


def validate_file(path):
    with np.load(path, allow_pickle=False) as data:
        metadata = json.loads(str(data['metadata']))
        if not metadata['complete']:
            raise ValueError('采集未完整完成：' + metadata['error'])
        for name in ['imu', 'mcu']:
            records = data[name]
            validate_records(records, name)
            if len(records) < 2:
                raise ValueError(name + ' 记录数量不足以计算采样频率')
            rate = (len(records)-1)*1e9/(records['received_at_ns'][-1]-records['received_at_ns'][0])
            print(f'{name}: {len(records)} 个原始报文，平均 {rate:.2f} Hz')
        command = data['commands']
        if len(command) < 2 or not command['send_succeeded'].all():
            raise ValueError('控制发送记录缺失或存在发送失败')
        if np.any(np.diff(command['send_started_at_ns']) <= 0):
            raise ValueError('发送时间未严格递增')
        if np.any(command['send_finished_at_ns'] < command['send_started_at_ns']):
            raise ValueError('发送结束时间早于开始时间')
        if not np.isfinite(command['sent_torque_nm']).all():
            raise ValueError('力矩记录包含非有限值')
        if command['phase'][-1] != 4 or command['sent_torque_nm'][-1] != 0:
            raise ValueError('结束时缺少零力矩指令')
        print(f'commands: {len(command)}，实际发送时间与接收记录共用 steady_clock')


def make_excitation(dt, duration, amplitude, ramp):
    t = np.arange(round(duration/dt))*dt
    frequencies = np.asarray(FREQUENCIES)
    phase = -np.pi*np.arange(len(frequencies))*(np.arange(len(frequencies))-1)/len(frequencies)
    wave = np.sin(2*np.pi*t[:, None]*frequencies+phase).sum(axis=1)
    envelope = np.clip(np.minimum(t/ramp, (t[-1]-t)/ramp), 0, 1)
    wave *= envelope
    return amplitude*wave/np.max(np.abs(wave))


class Recording:
    def __init__(self):
        self.imu, self.mcu, self.commands = [], [], []
        self.last_ids, self.last_times = {}, {}
        self.latest_mcu = None

    def drain(self, robot):
        for name, record_type, take in [
            ('imu', TcsImuReceiveRecord, robot.take_imu_records),
            ('mcu', TcsMcuReceiveRecord, robot.take_mcu_records),
        ]:
            records, dropped = take()
            if dropped:
                raise RuntimeError(f'{name} 丢失 {dropped} 个报文')
            if len(records) == 0:
                continue
            array = record_array(records, record_type)
            validate_records(array, name)
            if name in self.last_ids:
                if int(array['sample_id'][0]) != self.last_ids[name]+1:
                    raise RuntimeError(name + ' 批次之间的编号不连续')
                if int(array['received_at_ns'][0]) <= self.last_times[name]:
                    raise RuntimeError(name + ' 批次之间时间未递增')
            self.last_ids[name] = int(array['sample_id'][-1])
            self.last_times[name] = int(array['received_at_ns'][-1])
            getattr(self, name).append(array)
            if name == 'mcu':
                self.latest_mcu = array['processed'][-1]

    def save(self, path, metadata):
        arrays = {}
        for name, record_type in [('imu', TcsImuReceiveRecord), ('mcu', TcsMcuReceiveRecord)]:
            chunks = getattr(self, name)
            arrays[name] = np.concatenate(chunks) if chunks else np.empty(0, dtype=np.dtype(record_type))
        arrays['commands'] = np.array(self.commands, dtype=COMMAND_DTYPE)
        np.savez_compressed(path, **arrays, metadata=np.array(json.dumps(metadata, ensure_ascii=False)))
        print('已保存：', path)


def wait_until(robot, deadline):
    while True:
        remaining = (deadline-robot.steady_clock_now_ns())*1e-9
        if remaining <= 0:
            return
        if remaining > .001:
            time.sleep(remaining-.0005)


def acquire(args):
    excitation = make_excitation(args.dt, args.duration, args.amplitude, args.ramp)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    path = args.output_dir / f'belt_sysid_{time.time_ns()}.npz'
    recording = Recording()
    metadata = dict(schema_version=2, complete=False, error='', clock='C++ steady_clock',
                    frequencies_hz=list(FREQUENCIES), phase_names=['hold', 'settle', 'excite', 'decay', 'stop'],
                    actual_torque_feedback_available=False,
                    parameters={k: str(v) if isinstance(v, Path) else v for k,v in vars(args).items()})
    robot = TcsRobotCommunication()
    last_torque, last_send_ns = 0., None

    def send(requested, phase, deadline, immediate=False):
        nonlocal last_torque, last_send_ns
        started = robot.steady_clock_now_ns()
        elapsed = args.dt if last_send_ns is None else (started-last_send_ns)*1e-9
        desired = float(np.clip(requested, -args.amplitude, args.amplitude))
        actual = 0. if immediate else float(np.clip(desired,
            last_torque-args.max_torque_rate*elapsed, last_torque+args.max_torque_rate*elapsed))
        packet = TcsMcuSendPacket(auto_aim_enable=1, yaw_torque_only_mode=1,
                                 pitch_target_angle=math.radians(args.pitch_deg), yaw_torque=actual, fire=0)
        succeeded = robot.send_to_mcu(packet)
        finished = robot.steady_clock_now_ns()
        recording.commands.append((deadline, started, finished, requested, float(packet.yaw_torque), phase, succeeded))
        last_torque, last_send_ns = float(packet.yaw_torque), started
        if not succeeded:
            raise RuntimeError('MCU 力矩指令发送失败')

    try:
        print('等待 IMU、MCU 数据及电控自瞄开关；采集期间保持底盘固定。')
        deadline = robot.steady_clock_now_ns()+round(args.ready_timeout*1e9)
        while True:
            data = robot.get_latest_data()
            if data.imu_valid and data.mcu_valid and data.mcu_packet.auto_aim_switch == 1 and data.mcu_packet.fold == 1:
                break
            if robot.steady_clock_now_ns() > deadline:
                raise TimeoutError('等待传感器及电控开关超时')
            time.sleep(.01)
        initial_yaw = data.mcu_packet.yaw_angle
        metadata['initial_encoder_yaw_rad'] = initial_yaw
        robot.set_recording_enabled(True)
        recording.drain(robot)
        schedule = robot.steady_clock_now_ns()
        phase_values = [np.zeros(round(args.hold/args.dt)), np.zeros(round(args.settle/args.dt)),
                        excitation, np.zeros(round(args.decay/args.dt))]
        for phase, values in enumerate(phase_values):
            print(f'{metadata["phase_names"][phase]}：{len(values)*args.dt:.2f} 秒')
            for value in values:
                wait_until(robot, schedule)
                now = robot.steady_clock_now_ns()
                if now-schedule > 2*args.dt*1e9:
                    raise RuntimeError('发送循环落后超过两个控制周期')
                recording.drain(robot)
                if any(now-recording.last_times.get(name, 0) > args.stale_timeout*1e9 for name in ['imu','mcu']):
                    raise RuntimeError('传感器原始报文超时')
                packet = recording.latest_mcu
                if packet['yaw_temperature'] >= args.max_temperature:
                    raise RuntimeError('电机温度达到停止阈值')
                if packet['auto_aim_switch'] != 1 or packet['fold'] != 1:
                    raise RuntimeError('电控自瞄开关关闭或云台折叠')
                if abs(float(packet['yaw_angle'])-initial_yaw) > math.radians(args.max_excursion_deg):
                    raise RuntimeError('编码器转角超过本次实验的运动范围')
                requested = args.hold_kp*(initial_yaw-float(packet['yaw_angle']))-args.hold_kd*float(packet['yaw_omega']) if phase == 0 else float(value)
                send(requested, phase, schedule)
                schedule += round(args.dt*1e9)
        metadata['complete'] = True
    finally:
        error = sys.exc_info()[1]
        try:
            send(0., 4, robot.steady_clock_now_ns(), immediate=True)
        finally:
            cleanup_error = sys.exc_info()[1]
            try:
                robot.set_recording_enabled(False)
                recording.drain(robot)
            finally:
                drain_error = sys.exc_info()[1]
                try:
                    robot.stop()
                finally:
                    stop_error = sys.exc_info()[1]
                    try:
                        robot.close()
                    finally:
                        close_error = sys.exc_info()[1]
                        failure = next((e for e in [error, cleanup_error, drain_error, stop_error, close_error]
                                        if e is not None), None)
                        metadata['error'] = '' if failure is None else repr(failure)
                        metadata['complete'] = metadata['complete'] and failure is None
                        recording.save(path, metadata)
    validate_file(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, default=Path(__file__).resolve().parents[2]/'data'/'belt_sysid_samples')
    parser.add_argument('--check-file', type=Path)
    for flag, default in [('dt',.01),('duration',24.),('amplitude',.25),('max-torque-rate',15.),
                          ('ramp',1.),('hold',2.),('settle',2.),('decay',6.),('ready-timeout',30.),
                          ('stale-timeout',.05),('max-temperature',55.),('max-excursion-deg',25.),
                          ('hold-kp',2.),('hold-kd',.2)]:
        parser.add_argument('--'+flag, type=float, default=default)
    parser.add_argument('--pitch-deg', type=float, default=0.)
    args = parser.parse_args()
    if args.check_file:
        validate_file(args.check_file)
        return
    for key,value in vars(args).items():
        if isinstance(value, float) and (not math.isfinite(value) or (key != 'pitch_deg' and value <= 0)):
            parser.error(key+' 必须为正有限值，pitch_deg 必须有限')
    if args.dt*max(FREQUENCIES) >= .5 or args.duration <= 2*args.ramp or args.duration*min(FREQUENCIES) < 4:
        parser.error('采样频率、激励时长或包络时长无法覆盖指定频率')
    acquire(args)


if __name__ == '__main__':
    main()
