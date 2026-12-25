"""Small, bounded J4 velocity feedback for the right POS_VEL teaching trial.

The input is already in calibrated joint coordinates. All times here are on
the same Linux host monotonic clock as the driver's feedback_receive_time.
"""
import math


PROFILE = dict(center_hz=5.6, bandwidth_hz=3., gain_s=.0030, deadband_rad_s=.04,
               max_offset_rad=.002, max_rate_rad_s=.08, max_age_s=.016)
TRACE_FIELDS = ('time_s', 'feedback_s', 'valid', 'velocity_rad_s', 'band_rad_s',
                'offset_rad', 'base_rad', 'safe_rad')


class J4Damping:
    def __init__(self):
        self.sample = None
        self.reset()

    def reset(self):
        self.last_stamp = self.last_tick = None
        self.x = self.y = self.prev_v = self.offset = 0.
        self.valid = False

    def feedback(self, msg):
        """Reject invalid rows instead of falling back to a positional index."""
        self.sample = None
        if len(msg.joint_names) != len(msg.interface_values) or msg.joint_names.count('joint4') != 1:
            self.reset()
            return
        fields = msg.interface_values[msg.joint_names.index('joint4')]
        row = dict(zip(fields.interface_names, fields.values))
        stamp = row.get('feedback_receive_time', math.nan)
        speed = row.get('velocity', math.nan)
        if (len(row) != len(fields.interface_names) or len(row) != len(fields.values) or
                row.get('sent_mode') != 2 or row.get('enabled') != 1 or
                row.get('motor_error') != 1 or row.get('fault') != 0 or
                row.get('has_feedback') != 1 or row.get('position_valid') != 1 or
                not 0 <= row.get('position_age', -1) < PROFILE['max_age_s'] or
                not math.isfinite(stamp) or stamp <= 0 or not abs(speed) <= 30.):
            self.reset()
            return
        self.sample = stamp, speed

    def correction(self, now, target, starting=False):
        if (starting or not self.sample or not math.isfinite(now) or
                not 0 <= now-self.sample[0] < PROFILE['max_age_s'] or
                not abs(target) <= 1.55-PROFILE['max_offset_rad']):
            self.reset()
            return 0.
        stamp, v = self.sample
        if (self.last_stamp is None or not .002 <= stamp-self.last_stamp <= .023 or
                not .002 <= now-self.last_tick <= .023):
            # Initialize at the steady state for this speed. No impulse on
            # activation, repeated samples, a clock jump or a feedback gap.
            self.reset()
            self.last_stamp, self.last_tick, self.prev_v = stamp, now, v
            self.y = PROFILE['bandwidth_hz']/PROFILE['center_hz']*v
            return 0.

        # Trapezoidal discretization of B*s/(s*s+B*s+w*w) with actual sample
        # intervals. Unity gain at 5.6 Hz and zero DC gain for constant motion.
        dt = stamp-self.last_stamp
        a = math.pi*PROFILE['center_hz']*dt
        b = math.pi*PROFILE['bandwidth_hz']*dt
        x = ((1-b-a*a)*self.x - 2*a*self.y + b*(v+self.prev_v))/(1+b+a*a)
        self.y += a*(self.x+x)
        self.x, self.prev_v = x, v
        step = PROFILE['max_rate_rad_s']*min(.010, now-self.last_tick)
        self.last_stamp, self.last_tick = stamp, now
        self.valid = True

        # Oppose measured motion only. A filter tail cannot push a stopped
        # joint, and the offset is never accumulated into the next target.
        magnitude = max(0., min(abs(x), abs(v))-PROFILE['deadband_rad_s'])
        desired = -math.copysign(min(PROFILE['max_offset_rad'], PROFILE['gain_s']*magnitude), v)
        if v*x <= 0. or magnitude == 0. or self.offset*v > 0.:
            self.offset = 0.
        else:
            self.offset += max(-step, min(step, desired-self.offset))
        return self.offset

    def trace(self, now, base, safe):
        stamp, v = self.sample or (0., 0.)
        return [now, stamp, float(self.valid), v, self.x, self.offset, base, safe]
