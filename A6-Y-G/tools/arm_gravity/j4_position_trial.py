#!/usr/bin/env python3
"""Guarded, session-scoped J4 loop trials for the right follower only."""
import argparse
import json
import os
from pathlib import Path
import struct
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'tools/arm_diagnostics'), str(ROOT/'tools')]
from operation_lock import arm_operation
from scanner import MotorControl, load_roles, open_arm_control, status_payload, timestamp
from read_motor_position_params import IdProgrammer, REGISTERS, decode_parameter, read_frame_allowed
from teaching_logs import write_json

ROLE = 'motion_right'
SERIAL = 'EXAMPLEMR001'
BASE_KP, TRIAL_KP = 100., 80.
POSITION_ONLY = {'KP_APR': TRIAL_KP}
# Apply speed P last, then restore it first while all seven motors are disabled.
LOOP_GAINS = {'KP_APR': TRIAL_KP, 'KI_ASR': .0018, 'KP_ASR': .01}
# Interrupted two-register sessions can be restored without writing speed P.
PREVIOUS_LOOP_GAINS = {'KP_APR': 80., 'KI_ASR': .0018}
LEGACY_LOOP_GAINS = {'KP_APR': 84., 'KI_ASR': .0018}
DIRECTORY = ROOT.parent/'diagnostics/j4_position_reports'
# Only the hardware/firmware and working point read on 2026-12-23 were reviewed.
# Compare in the device's float32 representation, not rounded display decimals.
BASE = dict(MST_ID=20, ESC_ID=4, CTRL_MODE=2, hw_ver=1445998643, sw_ver=925970486,
            sub_ver=52, ACC=2., DEC=-2., MAX_SPD=600., OC_Value=.8, TIMEOUT=0,
            I_BW=1000., KP_ASR=.008, KI_ASR=.002, KP_APR=BASE_KP, KI_APR=.1,
            Deta=4., V_BW=40., IQ_c1=2500., VL_c1=100., Gr=10.,
            PMAX=12.5, VMAX=30., TMAX=10.)
LOOP_LABEL = (f"位置 P {LOOP_GAINS['KP_APR']:g} · 速度 P {LOOP_GAINS['KP_ASR']:g}"
              f" · 速度 I {LOOP_GAINS['KI_ASR']:g}")
RESTORE_LABEL = f"位置 P {BASE_KP:g}、速度 P {BASE['KP_ASR']:g}、速度 I {BASE['KI_ASR']:g}"
STATUS = {status_payload(i) for i in range(1, 8)}
GAIN_FRAMES = {p: struct.pack('<HBBf', 4, 0x55, 27, p) for p in (BASE_KP, TRIAL_KP)}
SPEED_FRAMES = {i: struct.pack('<HBBf', 4, 0x55, 26, i)
                for i in (BASE['KI_ASR'], LOOP_GAINS['KI_ASR'])}
SPEED_P_FRAMES = {p: struct.pack('<HBBf', 4, 0x55, 25, p)
                  for p in (BASE['KP_ASR'], LOOP_GAINS['KP_ASR'])}
WRITES = {'KP_APR': GAIN_FRAMES, 'KI_ASR': SPEED_FRAMES, 'KP_ASR': SPEED_P_FRAMES}
WRITE_FRAMES = frozenset(frame for table in WRITES.values() for frame in table.values())


def f32(x):
    return struct.unpack('<f', struct.pack('<f', x))[0]


def check_identity(arm):
    if (arm.get('role') != ROLE or arm.get('usb_serial') != SERIAL or
            arm.get('port') != load_roles()[ROLE]['port']):
        raise ValueError('位置环试调仅限已绑定的右运动臂 ' + SERIAL)


class TrialControl(MotorControl):
    """Restrict both readback and one-shot writes at the final send boundary."""
    def __init__(self, *args, tx, **kwargs):
        self.tx, self.allowed = tx, None
        super().__init__(*args, **kwargs)

    def send_std(self, arbitration_id, payload, *, pad_to_8=True):
        data = bytes(payload)
        allowed, self.allowed = self.allowed, None
        if arbitration_id != 0x7ff or not (
                data in STATUS or read_frame_allowed(4, arbitration_id, data) or
                (data == allowed and data in WRITE_FRAMES)):
            raise RuntimeError('已拦截非授权电机命令')
        self.tx.append(data.hex())
        super().send_std(arbitration_id, data, pad_to_8=pad_to_8)


def check_disabled(reader):
    states = [reader.read_state(i, i+16) for i in range(1, 8)]
    if states != [0]*7:
        raise RuntimeError(f'右运动臂七轴未全部失能，禁止改参数 {states}')
    return states


def snapshot(reader):
    return {name: decode_parameter(rid, reader.read_uint(4, rid, 20)[1])
            for rid, name in REGISTERS.items()}


def validate_snapshot(values, gains, *, recovering=False):
    # During recovery any subset of the planned registers may have been written.
    # Nothing outside this session's plan may differ from the known baseline.
    for name, x in BASE.items():
        expected = gains.get(name, x)
        want = expected if isinstance(expected, int) else f32(expected)
        if values[name] == want or (recovering and name in gains and values[name] == f32(x)):
            continue
        raise RuntimeError(f'右运动臂 J4 {name} 实读 {values[name]} 与预期 {want} 不一致')


def change(reader, name, old, new, record, cancelled):
    """Only one write attempt. An ACK alone cannot authorize motor enable."""
    frame = WRITES[name][new]
    rid = frame[3]
    if REGISTERS[rid] != name:
        raise RuntimeError('J4 参数映射错误')
    check_disabled(reader)
    if (decode_parameter(rid, reader.read_uint(4, rid, 20)[1]) != f32(old) or
            reader.read_state(4, 20) != 0):
        raise RuntimeError('写入前 J4 参数或使能状态变化')
    reader.clear_rx()
    if cancelled():
        raise InterruptedError('已取消 J4 试调')
    record.update(rid=rid, old=old, new=new)
    reader.control.allowed = frame
    reader.control.send_std(0x7ff, frame)
    replies = [reader.frame_data(m) for m in reader.receive() if m.arbitration_id == 20]
    record['ack'] = frame in replies
    record['readbacks'] = [decode_parameter(rid, reader.read_uint(4, rid, 20)[1])
                           for _ in range(2)]
    if not record['ack'] or record['readbacks'] != [f32(new)]*2:
        raise RuntimeError(f'J4 {name} 应答或两次独立回读未通过')


class PositionTrial:
    """Caller holds the normal per-arm lock across apply, ROS and restore."""
    def __init__(self, arm, folder, cancelled=lambda: False, *, timeout=.045, loops=False):
        check_identity(arm)
        if type(loops) is not bool:
            raise ValueError('J4 双环试调开关无效')
        self.arm, self.cancelled, self.timeout = arm, cancelled, timeout
        self.path = Path(folder)/'j4_position_trial.json'
        self.pending = DIRECTORY/'pending.json'
        self.owns_change = False
        self.report = dict(usb_serial=SERIAL, motor=4, storage='RAM',
                           applied_verified=False, restored_verified=False)
        self._set_plan(LOOP_GAINS if loops else POSITION_ONLY)

    def _set_plan(self, plan):
        self.gains = dict(plan)
        self.report.update(parameter=','.join(self.gains), baseline=BASE_KP,
                           trial=self.gains['KP_APR'], gains=self.gains,
                           baseline_gains={name: BASE[name] for name in self.gains})

    def _load_plan(self):
        saved = json.loads(self.pending.read_text())
        # A journal selects a fixed plan. It can never supply arbitrary gains.
        # The original position-only journals had no 'gains' key.
        gains = next((plan for plan in (POSITION_ONLY, LOOP_GAINS, PREVIOUS_LOOP_GAINS, LEGACY_LOOP_GAINS)
                      if plan == saved.get('gains', POSITION_ONLY)), None)
        if (saved.get('usb_serial') != SERIAL or saved.get('motor') != 4 or
                saved.get('baseline') != BASE_KP or gains is None or
                saved.get('trial') != gains['KP_APR'] or
                (self.owns_change and (self.gains != gains or saved.get('path') != str(self.path)))):
            raise RuntimeError('待恢复的 J4 记录不匹配')
        self._set_plan(gains)

    def journal(self):
        self.pending.parent.mkdir(exist_ok=True, parents=True)
        # An existing record belongs to an interrupted session. Never replace it.
        with self.pending.open('x', encoding='utf-8') as stream:
            json.dump(dict(usb_serial=SERIAL, motor=4, baseline=BASE_KP,
                           trial=self.gains['KP_APR'], gains=self.gains,
                           path=str(self.path), created=timestamp()), stream)
            stream.flush()
            os.fsync(stream.fileno())
        self.owns_change = True

    def run(self, action):
        if action not in ('apply', 'restore', 'read'):
            raise ValueError(action)
        if action == 'apply' and self.gains not in (POSITION_ONLY, LOOP_GAINS):
            raise ValueError('旧版 J4 增益仅可用于恢复')
        if action == 'apply' and self.cancelled():
            raise InterruptedError('已取消 J4 试调')
        check_identity(self.arm)
        if action == 'restore':
            self._load_plan()
        rec = self.report[action] = dict(start=timestamp(), tx=[])
        try:
            with open_arm_control(dict(self.arm, tx=rec['tx']), TrialControl) as control:
                reader = IdProgrammer(control, timeout=self.timeout, report=lambda _: None)
                rec['states_before'] = check_disabled(reader)
                rec['before'] = snapshot(reader)
                if action == 'read':
                    rec['states_after'] = check_disabled(reader)
                    return rec['before']
                restoring = action == 'restore'
                validate_snapshot(rec['before'], self.gains if restoring else {}, recovering=restoring)
                if not restoring:
                    if self.cancelled():
                        raise InterruptedError('已取消 J4 试调')
                    write_json(self.path, self.report)
                    self.journal()
                # Restore in reverse order. A rejected write, previous partial
                # restore, or power cycle may have already reset some gains.
                rec['changes'] = {}
                for name in (reversed(self.gains) if restoring else self.gains):
                    old, new = BASE[name], self.gains[name]
                    if restoring:
                        if rec['before'][name] == f32(old):
                            continue
                        old, new = new, old
                    entry = rec['changes'][name] = {}
                    try:
                        change(reader, name, old, new, entry,
                               (lambda: False) if restoring else self.cancelled)
                    finally:
                        if self.gains == POSITION_ONLY:
                            rec.update(entry)  # Legacy position-only report format.
                rec['after'] = snapshot(reader)
                validate_snapshot(rec['after'], {} if restoring else self.gains)
                rec['states_after'] = check_disabled(reader)
                self.report['restored_verified' if restoring else 'applied_verified'] = True
        except BaseException as exc:
            rec['error'] = str(exc)
            raise
        finally:
            rec['finish'] = timestamp()
            write_json(self.path, self.report)
        # A failed report write must leave a way to re-verify recovery.
        if action == 'restore':
            self.pending.unlink()
            self.owns_change = False


def main():
    parser = argparse.ArgumentParser(description='默认只读右运动臂 J4 参数。无使能、运动或 Flash 操作。')
    parser.add_argument('--restore', action='store_true', help='仅恢复当前工程未结束的右运动臂 J4 试调')
    args = parser.parse_args()
    arm = load_roles()[ROLE]
    folder = DIRECTORY/str(time.time_ns())
    folder.mkdir(parents=True)
    trial = PositionTrial(arm, folder)
    with arm_operation(arm):
        if args.restore:
            trial.run('restore')
            print('已确认右运动臂 J4 试调参数已恢复，七轴失能。', trial.report['baseline_gains'])
        else:
            print(json.dumps(trial.run('read'), indent=2))
    print(trial.path)


if __name__ == '__main__':
    main()
