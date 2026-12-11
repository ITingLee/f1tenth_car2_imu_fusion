#!/usr/bin/env python3
"""Verify the preserved successful race_track; this is an integrity check, not a driving gate."""
import csv
import hashlib
import json
import math
from pathlib import Path
import sys


def main():
    root = Path(__file__).resolve().parents[1]
    manifest = json.loads((root/'docs/FINAL_BASELINE.json').read_text())
    track = root/'race_track'
    for name, expected in manifest['race_track_sha256'].items():
        file = track/name
        if not file.is_file() or hashlib.sha256(file.read_bytes()).hexdigest() != expected:
            raise ValueError(f'Baseline file is missing or changed: {file}')
    session = json.loads((track/'session.json').read_text())
    for name, expected in session['sha256'].items():
        if hashlib.sha256((track/name).read_bytes()).hexdigest() != expected:
            raise ValueError(f'Map/graph snapshot mismatch: {name}')
    with (track/'centerline_waypoints.csv').open(newline='') as stream:
        rows = [list(map(float, row)) for row in csv.reader(stream)]
    if not rows or any(len(row) != 3 or not all(map(math.isfinite, row)) for row in rows):
        raise ValueError('CSV must contain three finite numeric columns without a header')
    if rows[0] != rows[-1]:
        raise ValueError('CSV must repeat the starting row at the end')
    report = json.loads((track/'centerline_report.json').read_text())
    if len(rows)-1 != report['waypoints']:
        raise ValueError('Report/CSV waypoint counts differ')
    length = sum(math.hypot(b[0]-a[0], b[1]-a[1]) for a, b in zip(rows, rows[1:]))
    if not math.isclose(length, report['track_length_m'], abs_tol=1e-8):
        raise ValueError('Report/CSV track lengths differ')
    print('Final track integrity: PASS')
    print(f"Baseline: {manifest['tested_base_commit']}")
    print(f"Waypoints: {len(rows)-1}, length: {length:.3f} m")
    print(f"Clearance lower bound: {report['minimum_clearance_lower_bound_m']:.3f} m")
    print(f"Estimated peak steering: {report['max_estimated_steering_deg']:.2f} deg")
    print(f"Estimated steering check passed: {report['estimated_steering_check_passed']}")
    print('Integrity is verified; the steering estimate and full vehicle/tracking validation remain separate.')


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, KeyError, json.JSONDecodeError) as exc:
        print(f'Final track integrity: FAIL: {exc}', file=sys.stderr)
        sys.exit(1)
