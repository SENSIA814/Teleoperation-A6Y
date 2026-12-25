"""Summarize the host's teaching control loop from an offline step_arms.csv."""
from array import array
import csv
from operator import itemgetter

import numpy as np


def timing_summary(folder, roles, quality, out, extra_windows=()):
    """Write one timing.csv row per role and half-open window in following time.

    Observed periods include every logged snapshot. Driver counter deltas span
    the first through last snapshot and include intervening unobserved cycles.
    Driver overruns mean >1.5 nominal periods (6 ms at 250 Hz). An unchanged
    feedback counter means the host saw no new sample between two records.
    Neither missing snapshots nor unchanged counters imply CAN packet loss.
    """
    t0 = quality['following_start_monotonic']
    end = quality['following_stop_monotonic'] - t0
    windows = [('full', 0., end), *extra_windows]
    joints = range(1, 8)
    fields = ['control_time', 'control_period', 'control_cycle_count', 'control_overrun_count']
    fields += [f'{field}_j{i}' for field in ('feedback_count', 'command_count') for i in joints]
    samples = {role: array('d') for role in roles}
    with (folder / 'step_arms.csv').open(newline='') as stream:
        reader = csv.reader(stream)
        header = next(reader)
        select = itemgetter(*(header.index(k) for k in fields))
        role_col = header.index('role')
        for row in reader:
            role = row[role_col]
            if role in samples:
                samples[role].extend(map(float, select(row)))

    records = []
    for role, data in samples.items():
        values = np.frombuffer(data, dtype=np.float64).reshape(-1, len(fields))
        values[:, 0] -= t0
        if len(values) < 2 or not np.isfinite(values).all() or (
                np.any(np.diff(values[:, [0, 2]], axis=0) <= 0) or
                np.any(np.diff(values[:, 3:], axis=0) < 0)):
            raise ValueError(f'{role}: missing data, nonmonotonic time or invalid counters')
        for label, start, stop in windows:
            lo, hi = np.searchsorted(values[:, 0], [start, stop])
            block = values[lo:hi]
            if len(block) < 2:
                continue
            dt_ms = block[:, 1] * 1000.
            elapsed, _, cycles, overruns = block[-1, :4] - block[0, :4]
            p50, p95, p99 = np.percentile(dt_ms, [50, 95, 99])
            row = dict(role=role, window=label, start_s=start, end_s=stop,
                       observed_snapshots=len(block), driver_cycle_delta=int(cycles),
                       skipped_snapshots=int(cycles) + 1 - len(block),
                       mean_control_hz=cycles / elapsed, period_p50_ms=p50,
                       period_p95_ms=p95, period_p99_ms=p99, period_max_ms=dt_ms.max(),
                       observed_gt6ms_count=int(np.sum(dt_ms > 6.)),
                       observed_gt6ms_pct=100. * np.mean(dt_ms > 6.),
                       driver_overrun_delta=int(overruns), driver_overrun_pct=100. * overruns / cycles)
            for i in joints:
                fb, cmd = block[:, 3+i], block[:, 10+i]
                row[f'feedback_delta_j{i}'] = int(fb[-1] - fb[0])
                row[f'command_delta_j{i}'] = int(cmd[-1] - cmd[0])
                row[f'no_new_feedback_pct_j{i}'] = 100. * np.mean(np.diff(fb) == 0)
            records.append(row)

    if not records:
        raise ValueError('No timing data in the following interval')
    out.mkdir(parents=True, exist_ok=True)
    with (out / 'timing.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)
