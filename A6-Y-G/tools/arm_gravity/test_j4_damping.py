"""Exercise the installed mapper without connecting to the ROS graph or motors."""
import math
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from control_msgs.msg import DynamicJointState, InterfaceValue
from a6_y_teleop.j4_damping import J4Damping, PROFILE
from a6_y_teleop.leader_follower_teleop import load_config, validate_config
from gravity_config import load_model
from teaching_port import TeachingCoordinator
from teaching_port_config import write_mapper_config
from test_teaching_command_reference import mapper, tick


def feedback(t, v, **kwargs):
    row = dict(feedback_receive_time=t, velocity=v, position_age=.002, position_valid=1.,
               has_feedback=1., fault=0., motor_error=1., enabled=1., sent_mode=2.)
    row.update(kwargs)
    data = InterfaceValue(interface_names=list(row),values=list(map(float, row.values())))
    return DynamicJointState(joint_names=['joint4','joint1'],interface_values=[data, InterfaceValue()])


class DampingTest(unittest.TestCase):
    def test_direction_amplitude_frequency_selectivity_and_rest(self):
        def run(freq, v_peak):
            d = J4Damping()
            out = []
            for i in range(400):
                t = 1+i*.01
                v = v_peak*math.sin(2*math.pi*freq*t)
                d.feedback(feedback(t,v))
                change = d.correction(t+.003, .53)
                self.assertLessEqual(change*v, 0.)
                self.assertLessEqual(abs(change),.002)
                out.append(change)
            d.feedback(feedback(t+.01,0.))
            self.assertEqual(d.correction(t+.012,.53),0.)
            return max(map(abs,out[100:]))
        # At the center frequency the 3.0 ms gain should act below the cap.
        self.assertAlmostEqual(run(5.6,.6), (.6-.04)*.0030, delta=.00002)
        self.assertLess(run(.5,.6),.0001)
        self.assertEqual(run(5.6,10.),.002)
        self.assertEqual(run(5.6,.035),0.)

    def test_no_bias_on_steady_motion_or_after_feedback_gap(self):
        d=J4Damping()
        for i in range(100):
            t=1+i*.01
            d.feedback(feedback(t,.65))
            self.assertAlmostEqual(d.correction(t+.001,.5),0.)
        self.assertEqual(d.correction(t+.005,.5),0.)
        self.assertFalse(d.valid)
        d.feedback(feedback(t+.3,-.7))
        self.assertEqual(d.correction(t+.302,.5),0.)
        self.assertFalse(d.valid)

    def test_freshness_guards_and_rate_limited_engagement(self):
        for patch in [dict(fault=1),dict(enabled=0),dict(motor_error=8),dict(sent_mode=1),
                      dict(position_valid=0),dict(position_age=.04),dict(has_feedback=0),
                      dict(feedback_receive_time=math.nan),dict(velocity=math.nan),
                      dict(feedback_receive_time=2.),dict(feedback_receive_time=.9)]:
            d=J4Damping()
            d.feedback(feedback(1.,0.))
            d.correction(1.002,.3)
            d.feedback(feedback(1.01,10.))
            self.assertAlmostEqual(d.correction(1.012,.3),-.0008)
            d.feedback(feedback(1.02,10.,**patch))
            self.assertEqual(d.correction(1.022,.3),0.)
            self.assertFalse(d.valid)
        for q in (.3,1.55,-1.55):
            d.feedback(feedback(2.,1.))
            d.correction(2.003,.3)
            d.feedback(feedback(2.01,10.))
            self.assertEqual(d.correction(2.013,q,starting=q==.3),0.)
            self.assertFalse(d.valid)

    def test_mapper_changes_j4_only_and_retains_original_rate_limit_and_raw(self):
        m=mapper()
        m.j4_damper=J4Damping()
        m.j4_trace=Mock()
        m.config.soft_start_duration=1.2
        m.config.max_velocity[3]=.03
        target=[.2]*6
        m.map_leader_to_follower.return_value=target
        previous=target
        active=0
        for i in range(230):
            t=1.+i*.01
            v=.6*math.sin(2*math.pi*5.6*t)
            m.j4_damper.feedback(feedback(t,v))
            out=tick(m,t+.003)
            self.assertEqual(out[:3]+out[4:],target[:3]+target[4:])
            self.assertEqual(m.publish_action.call_args_list[-2].args[1],[.2]*6)
            self.assertLessEqual(abs(out[3]-previous[3]),.000300001)
            self.assertLessEqual(abs(out[3]-.2),.002001)
            if i<120:self.assertEqual(out,target)
            elif out!=target:active+=1
            previous=out
        self.assertGreater(active,50)
        m.on_enable(SimpleNamespace(data=False))
        self.assertEqual(tick(m,4.),target)
        self.assertIsNone(m.j4_damper.sample)
        self.assertEqual(m.j4_damper.offset,0.)

    def test_motor_loops_do_not_inject_a_software_correction(self):
        with tempfile.TemporaryDirectory() as folder:
            l=SimpleNamespace(namespace='/leader',model=load_model('teaching_right'))
            f=SimpleNamespace(namespace='/follower',model=load_model('motion_right'),
                              j4_trial=True,j4_loops=False)
            _,base=write_mapper_config(folder,l,f)
            f.j4_loops=True
            path,config=write_mapper_config(folder,l,f)
            self.assertEqual(config,base)
            self.assertNotIn('j4_damping',config)
            self.assertIsNone(load_config(str(path)).j4_damping)
            with self.assertRaisesRegex(ValueError,'不能叠加'):
                write_mapper_config(folder,l,f,j4_damping=True)

    def test_only_opted_in_right_trial_can_request_damping(self):
        c=TeachingCoordinator()
        with self.assertRaises(ValueError):c.start(j4_damping=True)
        with self.assertRaises(ValueError):c.start([('teaching_left','motion_left')],
                                                   j4_damping=True,j4_position_trial=True)
        with tempfile.TemporaryDirectory() as folder:
            l=SimpleNamespace(namespace='/leader',model=load_model('teaching_right'))
            f=SimpleNamespace(namespace='/follower',model=load_model('motion_right'),j4_trial=False)
            path,_=write_mapper_config(folder,l,f)
            self.assertIsNone(load_config(str(path)).j4_damping)
            with self.assertRaises(ValueError):write_mapper_config(folder,l,f,j4_damping=True)
            f.j4_trial=True
            path,_=write_mapper_config(folder,l,f,j4_damping=True)
            cfg=load_config(str(path))
            self.assertEqual(cfg.j4_damping['profile'],PROFILE)
            cfg.j4_damping['profile']['gain_s']=.9
            with self.assertRaises(ValueError):validate_config(cfg)
            f.model=load_model('motion_left')
            with self.assertRaises(ValueError):write_mapper_config(folder,l,f,j4_damping=True)


if __name__=='__main__':
    unittest.main()
