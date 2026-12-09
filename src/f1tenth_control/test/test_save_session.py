"""Snapshot transaction tests with fake ROS services (not a ROS integration test)."""
import ast
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

SOURCE = Path(__file__).resolve().parents[1]/'f1tenth_control/save_session.py'


def environment(tmp_path, failure=None):
    tree = ast.parse(SOURCE.read_text())
    tree.body = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main']
    events = []
    directory = tmp_path/'snapshot'
    pause_type = NS(Request=lambda: NS())
    serialize_type = NS(Request=lambda: NS())
    clock = iter(range(100))

    def service(node, kind, name, req):
        events.append(name)
        if kind is pause_type:
            if failure == 'already_paused':
                return NS(status=events.count(name) != 1)
            return NS(status=events.count(name) == 1)
        if failure == 'serialize':
            return NS(result=255)
        for suffix in ('.posegraph', '.data'):
            Path(req.filename+suffix).write_bytes(b'graph data')
        return NS(result=0)

    def map_saver(cmd, **kwargs):
        if failure == 'raster':
            raise RuntimeError('map saver failed')
        prefix = cmd[cmd.index('-f')+1]
        Path(prefix+'.yaml').write_text('image: track.pgm\n')
        Path(prefix+'.pgm').write_bytes(b'P5\n1 1\n255\n\xff')

    env = dict(Path=Path, hashlib=hashlib, json=json, call=service,
               Pause=pause_type, SerializePoseGraph=serialize_type,
               Node=lambda name: NS(destroy_node=lambda: events.append('destroy')),
               rclpy=NS(init=lambda **kw: None, shutdown=lambda: events.append('shutdown'),
                        spin_once=lambda *a, **kw: None),
               time=NS(monotonic=lambda: next(clock)), subprocess=NS(run=map_saver))
    exec(compile(tree, str(SOURCE), 'exec'), env)
    return env['main'], events, directory


def test_snapshot_saves_both_graph_and_raster_and_restores_mapping(tmp_path):
    main, events, directory = environment(tmp_path)
    main([str(directory)])
    receipt = json.loads((directory/'session.json').read_text())
    assert set(receipt['sha256']) == {'track.yaml', 'track.pgm', 'track.posegraph', 'track.data'}
    for name, digest in receipt['sha256'].items():
        assert hashlib.sha256((directory/name).read_bytes()).hexdigest() == digest
    assert events.count('/slam_toolbox/pause_new_measurements') == 2
    assert events[-2:] == ['destroy', 'shutdown']


@pytest.mark.parametrize('failure', ['serialize', 'raster', 'already_paused'])
def test_failed_snapshot_restores_original_pause_state_without_success_receipt(tmp_path, failure):
    main, events, directory = environment(tmp_path, failure)
    with pytest.raises(RuntimeError):
        main([str(directory)])
    assert not (directory/'session.json').exists()
    assert events.count('/slam_toolbox/pause_new_measurements') == 2
    assert events[-2:] == ['destroy', 'shutdown']
