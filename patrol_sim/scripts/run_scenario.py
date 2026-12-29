#!/usr/bin/env python3
"""Run one patrol without a window and compare its report with the true state of the world.

    ros2 run patrol_sim run_scenario.py hall_blocked nav2
"""
import argparse
import csv
import math
import os
import subprocess
import sys
import tempfile
from datetime import datetime, timezone
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

EXTINGUISHER = {'fire_extinguisher': (7.4, 1.7)}
CRATE = {'crate': (11.5, 5.4)}
SPILL = {'spill': (1.6, 5.6)}
PERSON = {'person': (7.0, 3.4)}

# checkpoint: (finding, objects in sight)
NORMAL = {
    1: ('door_closed', EXTINGUISHER),  # the person is behind the closed door
    2: ('door_open', {}),
    3: ('blocked', CRATE),
    4: ('clear', {}),
    5: ('door_open', {}),
    6: ('clear', SPILL),
}
TRUTH = {
    'normal': NORMAL,
    'hall_blocked': NORMAL,
    'doors_changed': NORMAL | {1: ('door_open', EXTINGUISHER | PERSON),
                               2: ('door_closed', {}),
                               3: ('not_reached', {})},
}
POSITION_TOLERANCE_M = 0.15
TEMPERATURE_TOLERANCE_C = 1.0  # what 0.15 m change next to the warm spot


def true_temperatures():
    """Temperature at every checkpoint, from the building's climate in patrol.yaml."""
    path = Path(get_package_share_directory('patrol_sim'), 'config', 'patrol.yaml')
    config = {name: node['ros__parameters'] for name, node in yaml.safe_load(path.read_text()).items()}
    places, air = config['/**'], config['simulated_board']
    return {id_: air['temperature_c'] + air['warm_rise_c'] * math.exp(
                -0.5 * (math.dist((x, y), (air['warm_x'], air['warm_y'])) / air['warm_radius_m']) ** 2)
            for id_, x, y in zip(places['checkpoint_ids'], places['x'], places['y'])}


def climate_problems(row, temperature, started):
    if not row['measured_at']:
        yield 'no temperature'
        return
    error = float(row['temperature_c']) - temperature
    if abs(error) > TEMPERATURE_TOLERANCE_C:
        yield f'temperature is {error:+.1f} C off'
    if not started <= datetime.fromisoformat(row['measured_at']) <= datetime.now(timezone.utc):
        yield f"measured at {row['measured_at']}, not during this run"


def problems(row, finding, objects):
    if row['finding'] != finding:
        yield f"found {row['finding']}, expected {finding}"
    seen = {}
    for item in row['objects'].split():
        name, place = item.split('@')
        seen[name] = tuple(float(v) for v in place.split(':'))
    if seen.keys() != objects.keys():
        yield f'saw {sorted(seen)}, expected {sorted(objects)}'
    for name in seen.keys() & objects.keys():
        error = math.dist(seen[name], objects[name])
        if error > POSITION_TOLERANCE_M:
            yield f'{name} is {error:.2f} m off'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('world', choices=TRUTH)
    parser.add_argument('navigation', choices=['direct', 'nav2'])
    parser.add_argument('--timeout', type=float, default=900, help='wall time in seconds')
    parser.add_argument('--output', type=Path, help='directory for the report and the log')
    args = parser.parse_args()

    output = args.output or Path(tempfile.mkdtemp(prefix='patrol_'))
    output.mkdir(parents=True, exist_ok=True)
    name = f'{args.world}_{args.navigation}'
    report = output / f'{name}.csv'
    report.unlink(missing_ok=True)
    started = datetime.now(timezone.utc)
    # Runs in different ROS domains can go on at the same time.
    port = 9870 + 2 * int(os.environ.get('ROS_DOMAIN_ID', 0))
    with open(output / f'{name}.log', 'w') as log:
        launch = subprocess.Popen(
            ['ros2', 'launch', 'patrol_sim', 'patrol.launch.py', f'world:={args.world}',
             f'navigation:={args.navigation}', f'report_file:={report}',
             f'sensor_port:={port}',
             'headless:=true', 'exit_when_done:=true'],
            stdout=log, stderr=subprocess.STDOUT)
        try:
            launch.wait(args.timeout)
        except subprocess.TimeoutExpired:
            print('timed out')
            launch.send_signal(2)
            launch.wait(30)

    rows = {}
    if report.exists():
        with open(report) as file:
            rows = {int(row['checkpoint_id']): row for row in csv.DictReader(file)}
    correct = 0
    temperatures = true_temperatures()
    for checkpoint, (finding, objects) in TRUTH[args.world].items():
        errors = (list(problems(rows[checkpoint], finding, objects))
                  if checkpoint in rows else ['no report'])
        if checkpoint in rows and rows[checkpoint]['finding'] != 'not_reached':
            errors += climate_problems(rows[checkpoint], temperatures[checkpoint], started)
        correct += not errors
        print(f"checkpoint {checkpoint}: {'; '.join(errors) or 'ok, ' + finding}")
    print(f'{name}: {correct} of {len(TRUTH[args.world])} correct, files in {output}')
    return correct != len(TRUTH[args.world])


if __name__ == '__main__':
    sys.exit(main())
