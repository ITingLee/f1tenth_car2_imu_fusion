"""Save a stationary mapping session as both raster map and restartable pose graph."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from slam_toolbox.srv import Pause, SerializePoseGraph


def call(node, service, name, request):
    client = node.create_client(service, name)
    try:
        if not client.wait_for_service(timeout_sec=5.):
            raise RuntimeError(f'Missing {name}; run this while mapping is active')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=30.)
        if not future.done() or future.exception() is not None or future.result() is None:
            raise RuntimeError(f'Service failed or timed out: {name}; inspect SLAM before retrying')
        return future.result()
    finally:
        node.destroy_client(client)


def main(args=None):
    args = sys.argv[1:] if args is None else args
    if len(args) != 1:
        raise SystemExit('Usage: save_session ABSOLUTE_NEW_OUTPUT_DIRECTORY')
    destination = Path(args[0]).expanduser().resolve()
    destination.mkdir(parents=True, exist_ok=False)
    rclpy.init(args=[])
    node = Node('save_slam_session')
    paused_here = False
    try:
        response = call(node, Pause, '/slam_toolbox/pause_new_measurements', Pause.Request())
        if not response.status:
            # It was already paused: restore it and stop instead of guessing its state.
            call(node, Pause, '/slam_toolbox/pause_new_measurements', Pause.Request())
            raise RuntimeError('Mapping was already paused; left paused. Inspect it before saving.')
        paused_here = True
        # Allow an in-flight scan and the tested 2 s map publication cycle to finish.
        deadline = time.monotonic()+3.
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        prefix = str(destination/'track')
        req = SerializePoseGraph.Request()
        req.filename = prefix
        result = call(node, SerializePoseGraph, '/slam_toolbox/serialize_map', req)
        if result.result != 0:
            raise RuntimeError(f'SLAM serialization returned {result.result}')
        subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', prefix,
                        '--ros-args', '-p', 'map_subscribe_transient_local:=true'],
                       check=True, timeout=30.)
        names = ('track.yaml', 'track.pgm', 'track.posegraph', 'track.data')
        hashes = {}
        for name in names:
            path = destination/name
            if not path.is_file() or not path.stat().st_size:
                raise RuntimeError(f'Missing/empty saved file: {path}')
            hashes[name] = hashlib.sha256(path.read_bytes()).hexdigest()
        (destination/'session.json').write_text(json.dumps({'sha256': hashes,
            'purpose': 'same stationary snapshot; YAML/PGM for CSV, posegraph/data for SLAM localization'},
            indent=2)+'\n')
        print(f'Session saved: {destination}\nLocalization graph: {prefix}', flush=True)
    finally:
        try:
            if paused_here:
                response = call(node, Pause, '/slam_toolbox/pause_new_measurements', Pause.Request())
                if response.status:
                    raise RuntimeError('Unexpected pause state after save; check SLAM before moving')
        finally:
            node.destroy_node()
            rclpy.shutdown()
