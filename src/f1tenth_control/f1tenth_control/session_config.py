"""Build saved-posegraph localization parameters without changing mapping config."""
import math
from pathlib import Path

import yaml


def graph_prefix(filename):
    path = Path(filename).expanduser().resolve()
    if path.suffix in ('.posegraph', '.data'):
        path = path.with_suffix('')
    for suffix in ('.posegraph', '.data'):
        file = Path(str(path)+suffix)
        if not file.is_file() or file.stat().st_size == 0:
            raise ValueError(f'Missing or empty serialized SLAM file: {file}')
    return str(path)


def localization_params(reference, tested, filename, initial_pose):
    """Retain official solver settings and the tested per-car scan/TF settings."""
    if len(initial_pose) != 3 or not all(math.isfinite(float(x)) for x in initial_pose):
        raise ValueError('initial pose must be three finite values: x, y, yaw radians')
    config = yaml.safe_load(Path(reference).read_text())
    p = config['slam_toolbox']['ros__parameters']
    p.update(yaml.safe_load(Path(tested).read_text())['slam_toolbox']['ros__parameters'])
    p.update(mode='localization', map_file_name=graph_prefix(filename),
             map_start_pose=[float(x) for x in initial_pose], map_start_at_dock=False,
             use_sim_time=False, base_frame='base_link', odom_frame='odom', map_frame='map',
             minimum_time_interval=0.1, minimum_travel_distance=0.05,
             minimum_travel_heading=0.05, transform_publish_period=0.02,
             map_update_interval=1.0, enable_interactive_mode=False)
    return config
