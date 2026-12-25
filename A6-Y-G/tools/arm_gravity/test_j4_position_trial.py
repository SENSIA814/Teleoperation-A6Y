"""No devices: test the boundary between the gain trial and teaching sessions."""
from contextlib import nullcontext
import json
from pathlib import Path
import struct
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch

from teaching_port import TeachingCoordinator
from teaching_port_session import GravityStack, PortArmSession, PortStack
from teaching import TeachingCoordinator as LifecycleCoordinator
from gravity_session import GravitySession
from gravity_config import load_model
import j4_position_trial as j4


class TrialGuards(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.arm = j4.load_roles()[j4.ROLE]
        self.values = {name: x if isinstance(x, int) else struct.unpack('<f', struct.pack('<f', x))[0]
                       for name, x in j4.BASE.items()}
        self.reader = Mock()
        self.reader.read_state.return_value = 0
        self.reader.read_uint.return_value = 20, struct.unpack('<I', struct.pack('<f', 100.))[0]
        self.open = Mock(return_value=nullcontext(Mock()))
        for p in (patch.object(j4, 'DIRECTORY', self.folder),
                  patch.object(j4, 'open_arm_control', self.open),
                  patch.object(j4, 'IdProgrammer', return_value=self.reader),
                  patch.object(j4, 'snapshot', side_effect=lambda _: self.values.copy())):
            p.start()
            self.addCleanup(p.stop)
        self.trial = j4.PositionTrial(self.arm, self.folder)

    def test_wrong_hardware_and_illegal_frames(self):
        for change in [dict(role='teaching_right'), dict(usb_serial='other'), dict(port='/dev/null')]:
            with self.assertRaises(ValueError):
                j4.PositionTrial(dict(self.arm, **change), self.folder)
        self.open.assert_not_called()
        control = j4.TrialControl(bus=Mock(), tx=[], auto_open=False)
        for data in (j4.GAIN_FRAMES[80.], j4.SPEED_P_FRAMES[.01], struct.pack('<HBBf', 4, 0x55, 28, .05),
                     struct.pack('<HBBf', 3, 0x55, 27, 80.), b'\xff'*7+b'\xfc',
                     struct.pack('<HBBI', 4, 0xAA, 27, 1)):
            with self.assertRaises(RuntimeError):
                control.send_std(0x7ff, data)
        control.bus.send.assert_not_called()

    def test_speed_p_write_allowlist_only_contains_the_trial_and_baseline(self):
        control = j4.TrialControl(bus=Mock(), tx=[], auto_open=False)
        self.assertEqual(set(j4.SPEED_P_FRAMES.values()),
                         {struct.pack('<HBBf', 4, 0x55, 25, v) for v in (.008, .01)})
        for motor, op, rid, value in [(4, 0x55, 25, .0082), (4, 0x55, 25, .011),
                                     (5, 0x55, 25, .01), (4, 0x55, 26, .01), (4, 0xAA, 25, .01)]:
            frame = struct.pack('<HBBf', motor, op, rid, value)
            control.allowed = frame
            with self.assertRaises(RuntimeError):
                control.send_std(0x7ff, frame)
            self.assertIsNone(control.allowed)
        control.bus.send.assert_not_called()

    def test_fault_or_enabled_axis_and_changed_register_block_apply(self):
        for state in (1, 8):
            self.reader.read_state.side_effect = [0]*6 + [state]
            with self.assertRaisesRegex(RuntimeError, '七轴'):
                self.trial.run('apply')
        self.reader.read_state.side_effect = None
        for key in self.values:
            with patch.dict(self.values, {key: self.values[key]+1}):
                with self.assertRaisesRegex(RuntimeError, key):
                    self.trial.run('apply')
        self.assertFalse(self.trial.pending.exists())
        self.reader.control.send_std.assert_not_called()

    def test_stop_after_journal_before_write(self):
        self.trial.cancelled = self.trial.pending.exists
        with self.assertRaises(InterruptedError):
            self.trial.run('apply')
        self.assertTrue(self.trial.owns_change)
        self.trial.run('restore')
        self.assertFalse(self.trial.pending.exists())
        self.reader.control.send_std.assert_not_called()

    def test_crash_recovery_refuses_unknown_state_and_keeps_journal_on_io_error(self):
        self.trial.journal()
        recovery = j4.PositionTrial(self.arm, self.folder)
        with self.assertRaises(FileExistsError):
            recovery.run('apply')
        self.assertFalse(recovery.owns_change)
        self.values['KP_APR'] = 90.
        with self.assertRaisesRegex(RuntimeError, 'KP_APR'):
            recovery.run('restore')
        self.values['KP_APR'] = 80.
        self.reader.read_state.side_effect = [0, 0, 0, 1, 0, 0, 0]
        with self.assertRaisesRegex(RuntimeError, '七轴'):
            recovery.run('restore')
        self.reader.read_state.side_effect = None
        self.values['KP_APR'] = 100.
        with patch.object(j4, 'write_json', side_effect=OSError('disk full')):
            with self.assertRaises(OSError):
                recovery.run('restore')
        self.assertTrue(recovery.pending.exists())
        recovery.run('restore')
        self.assertFalse(recovery.pending.exists())
        self.reader.control.send_std.assert_not_called()

    def test_group_stop_cancels_preflight_and_mock_has_no_trial(self):
        s = PortArmSession()
        s.model = dict(role=j4.ROLE, arm=self.arm, joints={'joint4': {'motor_id': 4}})
        s.params, s.namespace, s.j4_trial = {}, '/test', True
        s.trial_stop = threading.Event()
        self.assertIsNone(s._create_stack(self.folder, False).trial)
        s.update(mock=False)
        stack = s._create_stack(self.folder, False)
        s.trial_stop.set()
        with patch.object(GravityStack, 'start') as launch, self.assertRaises(InterruptedError):
            stack.start()
        launch.assert_not_called()
        self.open.assert_not_called()
        self.reader.control.send_std.assert_not_called()

    def test_startup_failure_restores_only_after_manager_exits(self):
        stack = PortStack({'role': j4.ROLE}, {}, self.folder, '/test', False, False)
        trace = []
        trial = stack.trial = Mock(owns_change=False)
        trial.cancelled.return_value = False
        def gain(action):
            trial.owns_change = action == 'apply'
            trace.append(action)
        trial.run.side_effect = gain
        stack.trial_update = Mock()
        def fail():
            trace.append('launch')
            raise RuntimeError('startup')
        with patch.object(GravityStack, 'start', side_effect=fail), \
             patch.object(GravityStack, 'close', side_effect=lambda: trace.append('close')):
            with self.assertRaisesRegex(RuntimeError, 'startup'):
                stack.start()
            stack.close()
        self.assertEqual(trace, ['apply', 'launch', 'close', 'restore'])
        trial.owns_change = True
        child = Mock()
        child.poll.return_value = None
        stack.control_children = [('manager', child)]
        with patch.object(GravityStack, 'close'), self.assertRaisesRegex(RuntimeError, '仍在占用'):
            stack.close()
        self.assertTrue(stack.trial_update.call_args.kwargs['j4_restore_failed'])
        self.assertEqual(trace.count('restore'), 1)

    def test_unresolved_gain_blocks_regular_start_and_release_success(self):
        self.trial.journal()
        stack = PortStack({'role': j4.ROLE}, {}, self.folder, '/test', False, False)
        with patch.object(GravityStack, 'start') as launch, self.assertRaisesRegex(RuntimeError, '待核验'):
            stack.start()
        launch.assert_not_called()
        c = TeachingCoordinator()
        s = c.sessions[j4.ROLE] = PortArmSession()
        s.update(release_confirmed=True, j4_restore_failed=True, j4_status='恢复异常')
        c._finish_release()
        self.assertTrue(c.snapshot()['close_failed'])
        self.assertEqual(c.snapshot()['close_error'], '恢复异常')

    def test_trial_only_for_right_follower(self):
        c = TeachingCoordinator()
        with self.assertRaisesRegex(ValueError, '右运动臂'):
            c.start([('teaching_left', 'motion_left')], j4_position_trial=True)
        self.assertFalse(c._parameters_for_role(j4.ROLE).get('j4_position_trial'))
        c.j4_position_trial = True
        for role in c.roles:
            self.assertEqual(c._parameters_for_role(role).get('j4_position_trial', False), role == j4.ROLE)

    def test_loops_preset_reaches_only_the_right_hardware_stack(self):
        c = TeachingCoordinator()
        pair = [('teaching_right', 'motion_right')]
        options = dict(j4_position_trial=True, j4_loops=True)
        with patch.object(LifecycleCoordinator, 'start') as launch:
            for pairs, flags in [(pair, dict(options, j4_position_trial=False)),
                                 (pair, dict(options, j4_damping=True)),
                                 (pair, dict(options, j4_loops='true')),
                                 ([('teaching_left', 'motion_right')], options),
                                 (pair+[('teaching_left', 'motion_left')], options)]:
                with self.assertRaises(ValueError):
                    c.start(pairs, **flags)
            launch.assert_not_called()
            c.start(pair, **options)
            self.assertFalse(c.j4_damping)
            self.assertFalse(c.snapshot()['j4_feedback_status'])
            for role in c.roles:
                self.assertEqual(c._parameters_for_role(role).get('j4_loops', False), role == j4.ROLE)
            params = c._parameters_for_role(j4.ROLE)
            c.start(pair, j4_position_trial=True, j4_damping=True)
            self.assertNotIn('j4_loops', c._parameters_for_role(j4.ROLE))
        s = PortArmSession()
        s.model, s.params, s.namespace = load_model(j4.ROLE), {}, '/test'
        with patch.object(GravitySession, 'start') as arm_start:
            s.start(j4.ROLE, parameters=params)
            self.assertIsNone(s._create_stack(self.folder, False).trial)
            s.start(j4.ROLE, mock=False, parameters=params)
            self.assertNotIn('j4_loops', arm_start.call_args.args[3])
            s.update(mock=False)
            stack = s._create_stack(self.folder, False)
            self.assertEqual(stack.trial.gains, {'KP_APR': 80., 'KI_ASR': .0018, 'KP_ASR': .01})
            self.assertEqual(stack.trial.report['baseline_gains'],
                             {'KP_APR': 100., 'KI_ASR': .002, 'KP_ASR': .008})
        self.open.assert_not_called()

    def test_old_journal_recovers_and_unrecognized_plan_never_opens_port(self):
        self.trial.journal()
        pending = self.trial.pending
        old = json.loads(pending.read_text())
        old.pop('gains')
        for changes in [dict(gains={'KP_APR': 84., 'KI_ASR': .0025}, trial=84.),
                        dict(gains={'KP_APR': 80., 'KI_ASR': .0018, 'KP_ASR': .011}),
                        dict(gains={'KP_APR': 80., 'KP_ASR': .003}),
                        dict(trial=84.), dict(motor=5)]:
            pending.write_text(json.dumps(dict(old, **changes)))
            with self.assertRaises(RuntimeError):
                j4.PositionTrial(self.arm, self.folder).run('restore')
            self.assertTrue(pending.exists())
        self.open.assert_not_called()
        pending.write_text(json.dumps(old))
        j4.PositionTrial(self.arm, self.folder).run('restore')
        self.assertFalse(pending.exists())
        self.reader.control.send_std.assert_not_called()


if __name__ == '__main__':
    unittest.main()
