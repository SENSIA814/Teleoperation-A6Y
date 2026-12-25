import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from compare_j4_holds import (ROLE, band_peak, damping_metrics, damping_report, damping_trace,
                              fitted_lag, latest_trial, measure, metadata)


class J4HoldTests(unittest.TestCase):
    def test_damping_profile_requires_valid_trace(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)/'j4_damping.csv'
            header = 'time_s,feedback_s,valid,velocity_rad_s,offset_rad\n'
            p.write_text(header+'1,0,0,0,0\n1.01,1.009,1,0.4,-0.001\n')
            self.assertEqual(damping_trace(p.parent), (2,1,1,.001))
            for bad in ('1,0,0,0,0','1,.999,1,0.2,.001','1,.999,1,0.2,-.01','1,.97,1,.2,-.001'):
                p.write_text(header+bad+'\n')
                with self.assertRaises(ValueError):damping_trace(p.parent)

    def test_motion_cost_ring_down_and_settling(self):
        t = np.arange(0, 6, .004)
        cmd = .1*np.clip(t-2, 0, 1)
        vibration = .012*np.sin(2*np.pi*6*t)*((t >= 3) & (t < 3.4))
        actual = cmd - .01*((t > 2) & (t < 3)) + vibration
        holds, (speed, cost) = measure(t, cmd, t+.003, actual)
        self.assertEqual(len(holds), 1)
        start, _, span, pp, settled = holds[0]
        self.assertAlmostEqual(start, 3., delta=.01)
        self.assertAlmostEqual(span, .1, delta=.001)
        self.assertAlmostEqual(pp, np.degrees(.024), delta=.01)
        self.assertAlmostEqual(settled, .4, delta=.02)
        self.assertAlmostEqual(speed, .1)
        self.assertAlmostEqual(cost, np.degrees(.01))

    def test_no_motion_gaps_and_ongoing_motion(self):
        t = np.arange(0, 4, .004)
        self.assertEqual(measure(t, t*0, t, t), ([], None))
        self.assertFalse(measure(t, t, t, t)[0])
        cmd = .1*np.clip(t-2, 0, 1)
        keep = (t < 3.45) | (t > 3.55)
        self.assertFalse(measure(t[keep], cmd[keep], t[keep], cmd[keep])[0])
        self.assertIsNone(measure(t, cmd, t, cmd+.01)[0][0][-1])

    def test_latest_requires_real_complete_verified_record(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            folder, arm = root/'teaching_demo', root/'arms'/'right_1'
            folder.mkdir()
            arm.mkdir(parents=True)
            session = dict(mock=False, pairs=[['teaching_right', ROLE]], j4_position_trial=True,
                           roles={ROLE: dict(port='/dev/serial/by-id/test')})
            quality = dict(following_start_monotonic=1., following_stop_monotonic=4., complete=True)
            (folder/'result.json').write_text(json.dumps(dict(arms={ROLE: dict(directory='/orig/right_1')})))
            (folder/'step_arms.csv').touch()
            for mock, verified, complete, physical in [(True, True, True, True), (False, False, True, True),
                    (False, True, False, True), (False, True, True, False), (False, True, True, True)]:
                session['roles'][ROLE]['port'] = '/dev/serial/by-id/test' if physical else '/dev/pts/1'
                (folder/'session.json').write_text(json.dumps(dict(session, mock=mock)))
                (folder/'step_quality.json').write_text(json.dumps(dict(quality, complete=complete)))
                (arm/'j4_position_trial.json').write_text(json.dumps(dict(applied_verified=verified)))
                expected = folder if not mock and verified and complete and physical else None
                self.assertEqual(latest_trial(root, root/'baseline'), expected)
            self.assertTrue(metadata(folder)[2])
            self.assertIsNone(latest_trial(root, folder))


    def test_damped_trial_does_not_replace_regular_trial(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            arm = root/'arms'/'right'
            arm.mkdir(parents=True)
            proof = arm/'j4_position_trial.json'
            proof.write_text(json.dumps(dict(applied_verified=True, trial=80, apply=dict(readbacks=[80, 80]))))
            base, trial = root/'teaching_older', root/'teaching_new'
            for p in (base, trial):
                p.mkdir()
                session = dict(mock=False, pairs=[['teaching_right', ROLE]], j4_position_trial=True,
                               roles={ROLE: dict(port='/dev/serial/by-id/test')})
                if p == trial:
                    session['j4_damping'] = True
                (p/'session.json').write_text(json.dumps(session))
                (p/'result.json').write_text(json.dumps(dict(arms={ROLE: dict(directory='/original/right')})))
                (p/'step_quality.json').write_text(json.dumps(dict(complete=True, following_start_monotonic=1.,
                                                                  following_stop_monotonic=6.)))
                (p/'step_arms.csv').touch()
                (p/'step_targets.csv').touch()
            self.assertEqual(latest_trial(root, root/'original'), base)
            self.assertEqual(latest_trial(root, base, damping=True), trial)
            self.assertTrue(metadata(base, damping=False, p80=True)[2])
            with self.assertRaises(ValueError):
                metadata(trial, damping=False, p80=True)
            proof.write_text(json.dumps(dict(applied_verified=True, trial=80, apply=dict(readbacks=[100, 80]))))
            self.assertIsNone(latest_trial(root, base, damping=True))

    def test_raw_reference_separate_clocks_and_unfiltered_tail(self):
        st, ft = np.arange(0, 6, .01), np.arange(0, 6, .004)+.001
        raw = .1*np.clip(st-2, 0, 1)
        pos = raw[st.searchsorted(ft, side='right')-1] - .01
        pos[(ft >= 3) & (ft < 3.2)] += .25  # The initial approach is not ring-down.
        tail = (ft >= 3.2) & (ft < 3.6)
        pos[tail] += .004*np.sin(2*np.pi*5*ft[tail])
        vel = .2*np.sin(2*np.pi*6*ft)
        corrected = raw + .05*np.sin(2*np.pi*6*st)
        axis = dict(raw=(st, raw, None), actual=(ft, pos, vel),
                    safe=(st, corrected, None), sent=(st, corrected, None))
        holds, (speed, error), peak = damping_metrics(axis, 6.)
        self.assertEqual(len(holds), 1)
        self.assertAlmostEqual(holds[0][0], 3.)
        self.assertAlmostEqual(holds[0][3], np.degrees(np.ptp(pos[tail])))
        self.assertAlmostEqual(holds[0][4], np.sqrt(np.mean(vel[tail]**2)))
        self.assertAlmostEqual(error, np.degrees(.01))
        self.assertAlmostEqual(speed, .1)
        self.assertAlmostEqual(peak[1], .2/np.sqrt(2), delta=.01)

    def test_loop_trial_requires_speed_p_write_and_matching_snapshot(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            p, arm = root/'teaching_loops', root/'arms'/'right'
            p.mkdir()
            arm.mkdir(parents=True)
            (p/'step_arms.csv').touch()
            (p/'step_targets.csv').touch()
            session = dict(mock=False, pairs=[['teaching_right', ROLE]], j4_position_trial=True,
                           j4_loops=True, roles={ROLE: dict(port='/dev/serial/by-id/test')})
            (p/'result.json').write_text(json.dumps(dict(arms={ROLE: dict(directory=str(arm))})))
            (p/'step_quality.json').write_text(json.dumps(dict(complete=True, following_start_monotonic=1.,
                                                                 following_stop_monotonic=6.)))
            def record(kp, enabled, *, ack=True, last_i=.0018, write_p=False,
                       speed_ack=True, speed_rid=25, last_p=.01, snapshot_p=None):
                (p/'session.json').write_text(json.dumps(dict(session, j4_damping=enabled)))
                changes = dict(KP_APR=dict(rid=27, ack=ack, readbacks=[kp,kp]),
                               KI_ASR=dict(rid=26, ack=True, readbacks=[float(np.float32(i)) for i in (.0018,last_i)]))
                if write_p:
                    changes['KP_ASR'] = dict(rid=speed_rid, ack=speed_ack,
                                             readbacks=[float(np.float32(i)) for i in (.01,last_p)])
                if snapshot_p is None:
                    snapshot_p = .01 if write_p else .008
                after = dict(KP_APR=kp, KI_ASR=float(np.float32(.0018)), KP_ASR=float(np.float32(snapshot_p)))
                (arm/'j4_position_trial.json').write_text(json.dumps(dict(applied_verified=True, trial=kp,
                                                                   apply=dict(changes=changes, after=after))))

            base = root/'older'
            record(84., True)
            self.assertTrue(metadata(p, damping=True, loops=True)[2])
            self.assertIsNone(latest_trial(root, base, damping=True))
            self.assertIsNone(latest_trial(root, base, loops=True))
            for kp, enabled in [(80., True), (84., False)]:
                record(kp, enabled)
                self.assertFalse(metadata(p, damping=enabled, loops=True)[2])
            record(80., False)
            self.assertTrue(metadata(p, damping=False, loops=True, speed_p=.008)[2])
            self.assertTrue(metadata(p, damping=False, loops=True)[2])
            self.assertIsNone(latest_trial(root, base, loops=True))
            record(80., False, snapshot_p=.01)
            self.assertFalse(metadata(p, damping=False, loops=True, speed_p=.008)[2])
            self.assertIsNone(latest_trial(root, base, loops=True))
            for kwargs in [dict(ack=False), dict(last_i=.002), dict(speed_ack=False),
                           dict(speed_rid=26), dict(last_p=.008), dict(snapshot_p=.008)]:
                with self.subTest(**kwargs):
                    record(80., False, write_p=True, **kwargs)
                    self.assertIsNone(latest_trial(root, base, loops=True))
            record(80., False, write_p=True)
            self.assertFalse(metadata(p, damping=False, loops=True, speed_p=.008)[2])
            self.assertEqual(latest_trial(root, base, loops=True), p)
            self.assertIsNone(latest_trial(root, base))
            self.assertFalse(metadata(p, damping=False, p80=True)[2])
            (p/'j4_damping.csv').touch()
            self.assertIsNone(latest_trial(root, base, loops=True))

    def test_motor_only_report_does_not_require_a_software_trace(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            (p/'session.json').write_text(json.dumps(dict(pairs=[['teaching_right', ROLE]])))
            config = p/'motion_right_teleop.yaml'
            config.write_text('{}')
            t = np.arange(0., 5., .004)
            a = dict.fromkeys(('master','actual','sent','raw'), (t,t*0,t*0))
            with patch('compare_j4_holds.metadata', return_value=(0.,5.,True)), \
                 patch('compare_j4_holds.read_data', return_value=([a]*7, {}, [], 5.)), \
                 patch('builtins.print') as output:
                ref = damping_report(p, loops=True)
                damping_report(p, reference=ref, loops=True)
                for speed_p in (.008,.01):
                    self.assertIn(f'位置 P = 80、速度 P = {speed_p:g}、速度 I = 0.0018 已回读，软件阻尼关闭',
                                  str(output.call_args_list))
                config.write_text('j4_damping: {}')
                with self.assertRaisesRegex(ValueError, '关闭软件阻尼'):
                    damping_report(p, reference=([],None), loops=True)

    def test_lag_fit_and_gap_rejection(self):
        t = np.arange(0, 5, .004)
        q = np.sin(2*t)
        axis = dict(raw=(t,q,None), sent=(t,q,None), master=(t,q,None),
                    actual=(t+.1195,q,None))
        ms, before, after = fitted_lag(axis)
        self.assertIn(ms, range(116,121))
        self.assertGreater(before, 10.)
        self.assertAlmostEqual(after, 0.)
        keep = (t<2.) | (t>2.05)
        axis['sent'] = t[keep],q[keep],None
        self.assertIsNone(fitted_lag(axis))

    def test_frequency_excludes_bad_gaps_and_startup(self):
        ft = np.arange(0, 8, .004)
        vel = np.sin(2*np.pi*6*ft)*((ft >= 4.) & (ft < 5.))
        when, rms = band_peak(ft, vel, 8.)
        self.assertTrue(3.9 <= when <= 4.5)
        self.assertGreater(rms, .6)
        keep = (ft < 4.4) | (ft > 4.45)
        self.assertIsNone(band_peak(ft[keep], vel[keep], 8.))
        self.assertIsNone(band_peak(ft[:500], vel[:500], 2.))
