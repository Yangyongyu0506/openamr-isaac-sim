#!/usr/bin/env python3
"""Measure the full lift stroke with the upper body under gravity."""
import json
from datetime import datetime, timezone
from pathlib import Path
import time
from openarm2_tinker_sdk import Openarm2

output = Path('artifacts/lift-acceptance.json')
evidence = {'passed': False, 'samples': [], 'strokes': [], 'started_utc': datetime.now(timezone.utc).isoformat()}
output.parent.mkdir(parents=True, exist_ok=True)
output.write_text(json.dumps(evidence, indent=2)+'\n')
with Openarm2() as robot:
    evidence['model_id'] = robot.model.model_id
    for target in (0.0, .350, 0.0):
        started = time.monotonic()
        assert robot.lift.move_to(target)
        arrived = False
        recent_positions = []
        while time.monotonic()-started < 120:
            snapshot = robot.state()
            state = snapshot['lift']
            evidence['samples'].append({'sim_time': snapshot['sim_time'], **state})
            recent_positions.append(state['position'])
            recent_positions = recent_positions[-15:]
            # TGS reports a nonzero instantaneous velocity at the static loaded
            # equilibrium. Settle on stable observed positions, keep raw velocity
            # for the independent speed-limit check below.
            if abs(state['position']-target) < .0015 and len(recent_positions)==15 and max(recent_positions)-min(recent_positions)<1e-5:
                arrived = True
                break
            time.sleep(.04)
        evidence['strokes'].append({'target_m': target, 'arrived': arrived,
            'actual_m': state['position'], 'wall_seconds': time.monotonic()-started})
        output.write_text(json.dumps(evidence, indent=2)+'\n')
        if not arrived:
            raise RuntimeError('Lift did not settle at target')
        robot._backend.call('capture', name='lift-high.png' if target else 'lift-low.png')
    positions = [s['position'] for s in evidence['samples']]
    velocities = [abs(s['velocity']) for s in evidence['samples']]
    efforts = [abs(s['effort']) for s in evidence['samples']]
    evidence.update(min_position_m=min(positions), max_position_m=max(positions),
        max_speed_m_s=max(velocities), max_effort_n=max(efforts),
        velocity_limit_m_s=.018, force_limit_n=800,
        settling_criterion='15 consecutive positions within 0.00001 m and target error < 0.0015 m',
        measurement_tolerance={'position_m': 1e-5, 'velocity_m_s': 1e-5, 'force_n': .1})
    evidence['passed'] = min(positions) >= -1e-5 and max(positions) <= .35001 and max(velocities) <= .01801 and max(efforts) <= 800.1
    output.write_text(json.dumps(evidence, indent=2)+'\n')
    print(json.dumps({k:v for k,v in evidence.items() if k!='samples'},indent=2))
    if not evidence['passed']:
        raise RuntimeError('Lift physical limits failed')
