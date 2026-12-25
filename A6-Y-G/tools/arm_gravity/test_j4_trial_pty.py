"""Exercise the real SLCAN transport against a private pseudo-terminal only."""
import errno
import json
import os
from pathlib import Path
import pty
import select
import struct
import tempfile
import threading
import unittest
from unittest.mock import patch

import can

import j4_position_trial as j4
from read_motor_position_params import UINT_RIDS


class J4TrialPtyTests(unittest.TestCase):
    APPLY = ((27, 80.), (26, .0018), (25, .01))
    RESTORE = ((25, .008), (26, .002), (27, 100.))

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        folder = Path(tmp.name)
        self.master, slave = pty.openpty()
        self.addCleanup(os.close, self.master)
        port = os.ttyname(slave)
        os.close(slave)
        self.assertEqual(Path(port).resolve().parent, Path('/dev/pts'))
        arm = dict(role=j4.ROLE, usb_serial=j4.SERIAL, port=port, name='PTY J4')
        self.arm, self.folder = arm, folder
        original_bus = can.interface.Bus

        def pty_only(**kwargs):
            self.assertEqual(kwargs['interface'], 'slcan')
            self.assertEqual(kwargs['channel'], port)
            # A PTY needs no USB firmware boot delay.
            return original_bus(**kwargs, sleep_after_open=0)

        for p in (patch.object(can.interface, 'Bus', pty_only),
                  patch.object(j4, 'load_roles', return_value={j4.ROLE: arm}),
                  patch.object(j4, 'DIRECTORY', folder)):
            p.start()
            self.addCleanup(p.stop)
        self.trial = j4.PositionTrial(arm, folder, timeout=.012)
        self.regs = {rid: struct.pack('<I' if rid in UINT_RIDS else '<f', j4.BASE[name])
                     for rid, name in j4.REGISTERS.items()}
        self.assertEqual(self.regs[27], struct.pack('<f', 100.))
        self.assertEqual(self.regs[26], struct.pack('<f', .002))
        self.assertEqual(self.regs[25], struct.pack('<f', .008))
        self.original = self.regs.copy()
        self.frames = []
        self.failures = []
        self.drop_ack = self.ignore_write = False
        self.drop_ack_rid = self.ignore_write_rid = None
        self.allowed_writes = {27: (80., 100.)}
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self.serve, daemon=True)
        self.worker.start()
        self.addCleanup(self.shutdown)

    def shutdown(self):
        self.stop.set()
        self.worker.join(1)
        self.assertFalse(self.worker.is_alive())
        if self.failures:
            raise self.failures[0]

    def serve(self):
        buf = b''
        try:
            while not self.stop.is_set():
                if not select.select([self.master], [], [], .01)[0]:
                    continue
                try:
                    buf += os.read(self.master, 4096)
                except OSError as exc:
                    if exc.errno != errno.EIO:
                        raise
                    self.stop.wait(.002)  # slave closed between apply and restore
                    continue
                while b'\r' in buf:
                    line, buf = buf.split(b'\r', 1)
                    if line in (b'', b'C', b'O', b'S8'):
                        continue
                    self.assertEqual(line[:5].lower(), b't7ff8', line)
                    data = bytes.fromhex(line[5:].decode('ascii'))
                    self.frames.append(data)
                    motor, op, rid, value = struct.unpack('<HBB4s', data)
                    if op == 0xCC:
                        self.assertIn(motor, range(1, 8))
                        self.assertEqual(data[3:], bytes(5))
                        reply = bytes([motor, 128, 0, 128, 0, 0, 25, 25])
                    elif op == 0x33:
                        self.assertEqual((motor, value), (4, bytes(4)))
                        reply = data[:4] + self.regs[rid]
                    else:
                        self.assertEqual((motor, op), (4, 0x55))
                        self.assertIn(rid, self.allowed_writes)
                        self.assertIn(value, [struct.pack('<f', x) for x in self.allowed_writes[rid]])
                        if not self.ignore_write and rid != self.ignore_write_rid:
                            self.regs[rid] = value
                        if self.drop_ack or rid == self.drop_ack_rid:
                            continue
                        reply = data
                    os.write(self.master, f't{motor+16:03X}8{reply.hex()}\r'.encode('ascii'))
        except Exception as exc:
            self.failures.append(exc)

    def assert_writes(self, *values):
        self.assert_register_writes(*[(27, v) for v in values])

    def assert_register_writes(self, *pairs):
        writes = [(i, d) for i, d in enumerate(self.frames) if d[2] == 0x55]
        self.assertEqual([frame for _, frame in writes],
                         [struct.pack('<HBBf', 4, 0x55, rid, v) for rid, v in pairs])
        for index, frame in writes:
            self.assertEqual(self.frames[index+1:index+3],
                             [struct.pack('<HBBI', 4, 0x33, frame[3], 0)] * 2)

    def test_position_gain_round_trip(self):
        self.trial.run('apply')
        self.assertEqual(self.regs, {**self.original, 27: struct.pack('<f', 80.)})
        self.assertTrue(self.trial.pending.is_file())
        self.trial.run('restore')
        self.assertFalse(self.trial.pending.exists())
        self.assertEqual(self.original, self.regs)
        self.assert_writes(80., 100.)
        report = json.loads(self.trial.path.read_text())
        self.assertTrue(report['applied_verified'] and report['restored_verified'])
        for phase, value in [('apply', 80.), ('restore', 100.)]:
            self.assertTrue(report[phase]['ack'])
            self.assertEqual(report[phase]['readbacks'], [value, value])
            self.assertEqual(report[phase]['states_after'], [0]*7)

    def test_missing_ack_must_not_retry_write(self):
        self.drop_ack = True
        with self.assertRaises(RuntimeError):
            self.trial.run('apply')
        self.assertFalse(self.trial.report['applied_verified'])
        self.assertFalse(self.trial.report['apply']['ack'])
        self.assertEqual(self.trial.report['apply']['readbacks'], [80., 80.])
        self.assertTrue(self.trial.pending.is_file())
        self.drop_ack = False
        self.trial.run('restore')
        self.assertEqual(self.original, self.regs)
        self.assert_writes(80., 100.)

    def test_echo_alone_cannot_verify_rejected_write(self):
        self.ignore_write = True
        with self.assertRaises(RuntimeError):
            self.trial.run('apply')
        self.assertFalse(self.trial.report['applied_verified'])
        self.assertTrue(self.trial.report['apply']['ack'])
        self.assertEqual(self.trial.report['apply']['readbacks'], [100., 100.])
        self.trial.run('restore')
        self.assertFalse(self.trial.pending.exists())
        self.assertEqual(self.original, self.regs)
        self.assert_writes(80.)  # already at baseline, no redundant restore write

    def loops_trial(self):
        self.allowed_writes = {27: (80., 100.), 26: (.0018, .002), 25: (.01, .008)}
        trial = j4.PositionTrial(self.arm, self.folder, timeout=.012, loops=True)
        self.assertEqual(trial.pending, self.trial.pending)
        return trial

    def recover(self):
        # An independent invocation must infer the profile from pending.json.
        recovery = self.folder/'recovery'
        recovery.mkdir(exist_ok=True)
        fresh = j4.PositionTrial(self.arm, recovery, timeout=.012)
        fresh.run('restore')
        self.assertTrue(fresh.report['restored_verified'])
        self.assertFalse(fresh.pending.exists())
        self.assertEqual(self.regs, self.original)

    def assert_change(self, phase, name, value, ack=True):
        change = phase['changes'][name]
        self.assertIs(change['ack'], ack)
        expected = struct.unpack('<f', struct.pack('<f', value))[0]
        self.assertEqual(change['readbacks'], [expected, expected])

    def test_loops_round_trip_and_independent_readbacks(self):
        trial = self.loops_trial()
        trial.run('apply')
        self.assertEqual(self.regs, {**self.original, 27: struct.pack('<f', 80.),
                                    26: struct.pack('<f', .0018), 25: struct.pack('<f', .01)})
        self.assertTrue(trial.pending.is_file())
        trial.run('restore')
        self.assertFalse(trial.pending.exists())
        self.assertEqual(self.regs, self.original)
        self.assert_register_writes(*self.APPLY, *self.RESTORE)
        report = json.loads(trial.path.read_text())
        self.assertTrue(report['applied_verified'] and report['restored_verified'])
        for phase, pos, speed_i, speed_p in [('apply', 80., .0018, .01), ('restore', 100., .002, .008)]:
            record = report[phase]
            self.assertEqual(set(record['changes']), {'KP_APR', 'KI_ASR', 'KP_ASR'})
            self.assert_change(record, 'KP_APR', pos)
            self.assert_change(record, 'KI_ASR', speed_i)
            self.assert_change(record, 'KP_ASR', speed_p)
            self.assertEqual(record['states_before'], [0]*7)
            self.assertEqual(record['states_after'], [0]*7)

    def test_restore_legacy_loops_but_never_write_84(self):
        trial = self.loops_trial()
        self.assertNotIn(84., j4.GAIN_FRAMES)
        self.regs[27] = struct.pack('<f', 84.)
        self.regs[26] = struct.pack('<f', .0018)
        trial.pending.write_text(json.dumps(dict(usb_serial=j4.SERIAL, motor=4,
            baseline=100., trial=84., gains={'KI_ASR': .0018, 'KP_APR': 84.})))
        trial.run('restore')
        self.assertTrue(trial.report['restored_verified'])
        self.assertEqual(self.regs, self.original)
        self.assertFalse(trial.pending.exists())
        with self.assertRaisesRegex(ValueError, '仅可用于恢复'):
            trial.run('apply')
        self.assert_register_writes((26, .002), (27, 100.))

    def test_restore_legacy_80_loops_leaves_speed_p_untouched(self):
        trial = self.loops_trial()
        self.regs[27] = struct.pack('<f', 80.)
        self.regs[26] = struct.pack('<f', .0018)
        trial.pending.write_text(json.dumps(dict(usb_serial=j4.SERIAL, motor=4,
            baseline=100., trial=80., gains={'KI_ASR': .0018, 'KP_APR': 80.})))
        self.recover()
        self.assert_register_writes((26, .002), (27, 100.))

    def test_loops_rejected_second_write_recovers_only_position(self):
        trial = self.loops_trial()
        self.ignore_write_rid = 26
        with self.assertRaises(RuntimeError):
            trial.run('apply')
        self.assertFalse(trial.report['applied_verified'])
        self.assertTrue(trial.pending.is_file())
        self.assert_change(trial.report['apply'], 'KI_ASR', .002)
        self.assertEqual(self.regs, {**self.original, 27: struct.pack('<f', 80.)})
        self.ignore_write_rid = None
        self.recover()
        self.assert_register_writes((27, 80.), (26, .0018), (27, 100.))

    def test_loops_missing_second_ack_recovers_both_without_retry(self):
        trial = self.loops_trial()
        self.drop_ack_rid = 26
        with self.assertRaises(RuntimeError):
            trial.run('apply')
        self.assertFalse(trial.report['applied_verified'])
        self.assertTrue(trial.pending.is_file())
        self.assert_change(trial.report['apply'], 'KI_ASR', .0018, ack=False)
        self.drop_ack_rid = None
        self.recover()
        self.assert_register_writes((27, 80.), (26, .0018), (26, .002), (27, 100.))

    def test_loops_rejected_speed_p_recovers_only_first_two(self):
        trial = self.loops_trial()
        self.ignore_write_rid = 25
        with self.assertRaises(RuntimeError):
            trial.run('apply')
        self.assertFalse(trial.report['applied_verified'])
        self.assert_change(trial.report['apply'], 'KP_ASR', .008)
        self.ignore_write_rid = None
        self.recover()
        self.assert_register_writes(*self.APPLY, *self.RESTORE[1:])

    def test_loops_missing_speed_p_ack_recovers_all_without_retry(self):
        trial = self.loops_trial()
        self.drop_ack_rid = 25
        with self.assertRaises(RuntimeError):
            trial.run('apply')
        self.assertFalse(trial.report['applied_verified'])
        self.assert_change(trial.report['apply'], 'KP_ASR', .01, ack=False)
        self.drop_ack_rid = None
        self.recover()
        self.assert_register_writes(*self.APPLY, *self.RESTORE)

    def test_loops_resume_after_restore_loses_speed_p_ack(self):
        trial = self.loops_trial()
        trial.run('apply')
        self.drop_ack_rid = 25
        with self.assertRaises(RuntimeError):
            trial.run('restore')
        self.assertFalse(trial.report['restored_verified'])
        self.assert_change(trial.report['restore'], 'KP_ASR', .008, ack=False)
        self.assert_register_writes(*self.APPLY, self.RESTORE[0])
        self.drop_ack_rid = None
        self.recover()
        self.assert_register_writes(*self.APPLY, *self.RESTORE)

    def test_loops_resume_after_restore_loses_speed_i_ack(self):
        trial = self.loops_trial()
        trial.run('apply')
        self.drop_ack_rid = 26
        with self.assertRaises(RuntimeError):
            trial.run('restore')
        self.assertTrue(trial.pending.is_file())
        self.assertFalse(trial.report['restored_verified'])
        self.assert_change(trial.report['restore'], 'KI_ASR', .002, ack=False)
        self.assertEqual(self.regs, {**self.original, 27: struct.pack('<f', 80.)})
        self.drop_ack_rid = None
        self.recover()
        self.assert_register_writes(*self.APPLY, *self.RESTORE)

    def test_loops_unknown_state_blocks_all_restore_writes(self):
        trial = self.loops_trial()
        trial.run('apply')
        for rid, unexpected in [(27, 84.), (26, .0019), (25, .009)]:
            with self.subTest(rid=rid), patch.dict(self.regs, {rid: struct.pack('<f', unexpected)}):
                with self.assertRaises(RuntimeError):
                    trial.run('restore')
                self.assertFalse(trial.report['restored_verified'])
                self.assertTrue(trial.pending.is_file())
                self.assert_register_writes(*self.APPLY)
        self.recover()
        self.assert_register_writes(*self.APPLY, *self.RESTORE)

    def test_loops_cancel_between_gains_rolls_back_only_position(self):
        trial = self.loops_trial()
        trial.cancelled = lambda: self.regs[27] != self.original[27]
        with self.assertRaises(InterruptedError):
            trial.run('apply')
        self.assertFalse(trial.report['applied_verified'])
        self.assertTrue(trial.pending.is_file())
        self.assert_register_writes((27, 80.))
        self.recover()
        self.assert_register_writes((27, 80.), (27, 100.))


if __name__ == '__main__':
    unittest.main()
