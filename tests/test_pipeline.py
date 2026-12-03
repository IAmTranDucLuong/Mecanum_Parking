import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import sys
from types import SimpleNamespace
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]


def load(name, relative):
    spec = importlib.util.spec_from_file_location(name, ROOT/relative)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_six_case_collection_and_encoding():
    recorder = load('recorder', 'dataset/record_cases.py')
    converter = load('converter', 'dataset/convert_cases.py')
    driver = load('driver', 'deployment/mentorpi_act_cases/robot_act.py')
    assert len(recorder.GROUPS) == 6
    assert tuple(g[0] for g in recorder.GROUPS) == converter.GROUPS
    assert all(g[0].endswith('_right') for g in recorder.GROUPS[:3])
    msg = SimpleNamespace(ranges=np.ones(400), angle_min=0., angle_increment=2*np.pi/400,
                          range_min=.1, range_max=10.)
    msg.ranges[:4] = np.nan
    obs = converter.encode_scan(msg)
    np.testing.assert_allclose(obs, driver.encode_scan(msg))
    assert obs[0] == 1 and obs[100] == 0  # invalid != close obstacle
    assert driver.bounded_action([.2,-.2,.5],.1,.3) == [.1,-.1,.3]
    with pytest.raises(ValueError):
        driver.bounded_action([np.nan,0,0],.1,.3)


def test_metrics_baselines_and_open_room():
    v = load('validator','training/validate_act.py')
    a = np.array([[.1,0,.3],[0,-.1,0],[0,0,0]])
    assert v.metrics(a,a)['moving_relative_score'] == 0
    assert v.metrics(a,np.zeros_like(a))['moving_relative_score'] == 1
    m = load('math_model','isaac_parking/parking_math.py')
    cfg = json.loads((ROOT/'isaac_parking/setup.json').read_text())
    cfg['obstacles'] = []
    assert not m.collision(np.array([5.,5.,0.]),cfg)
    ranges,_,_ = m.lidar(np.zeros(3),cfg)
    assert np.allclose(ranges,cfg['range_max'])
    cfg['use_room_boundary'] = True
    assert m.collision(np.array([5.,5.,0.]),cfg)


def test_accepted_filter_failures_and_disjoint_splits(tmp_path):
    from rosbags.rosbag2 import Writer
    from rosbags.typesys import Stores, get_typestore
    converter = load('converter_integration', 'dataset/convert_cases.py')
    store = get_typestore(Stores.ROS2_HUMBLE)
    t = store.types
    base = tmp_path/'bag_template'
    with Writer(base,version=9) as w:
        scan_c = w.add_connection('/scan_raw','sensor_msgs/msg/LaserScan',typestore=store)
        act_c = w.add_connection('/controller/cmd_vel','geometry_msgs/msg/Twist',typestore=store)
        for i in range(41):
            ns = 1787580000000000000+i*100000000
            header=t['std_msgs/msg/Header'](t['builtin_interfaces/msg/Time'](0,0),'lidar_frame')
            scan=t['sensor_msgs/msg/LaserScan'](header,0.,6.267,2*np.pi/400,0.,.1,.1,10.,np.ones(400,np.float32),np.array([],np.float32))
            v=t['geometry_msgs/msg/Vector3']
            a=t['geometry_msgs/msg/Twist'](v(-.1,.1,0.) if i<10 else v(0.,0.,0.),v(0.,0.,.3 if i<10 else 0.))
            w.write(scan_c,ns,store.serialize_cdr(scan,scan.__msgtype__))
            w.write(act_c,ns,store.serialize_cdr(a,a.__msgtype__))
    raw=tmp_path/'raw';raw.mkdir();entries=[]
    for g in converter.GROUPS:
        for i in range(8):
            name=f'{g}/episode{i}'
            shutil.copytree(base,raw/name)
            # Two missing metadata bags fail preflight, so simulate message-level
            # failure by corrupting the SQLite message payload for one case later.
            entries.append(dict(group=g,bag=name,status='accepted'))
    entries += [dict(group='narrow_right',bag='not_present',status='accepted'),
                dict(group='forward_right',bag='rejected_not_present',status='rejected')]
    (raw/'collection_manifest.json').write_text(json.dumps(dict(version=1,episodes=entries)))
    # Empty the two required streams in a selected, otherwise complete bag.
    import sqlite3
    broken=raw/converter.GROUPS[0]/'episode0'
    for db in broken.glob('*.db3'):
        with sqlite3.connect(db) as conn:conn.execute('DELETE FROM messages')
    out=tmp_path/'out'
    result=subprocess.run([sys.executable,str(ROOT/'dataset/convert_cases.py'),str(raw),str(out),'--allow-failures'],capture_output=True,text=True)
    assert result.returncode==0,result.stdout+result.stderr
    split=json.loads((out/'split.json').read_text())
    names=split['train']+split['val']+split['test']
    assert len(names)==47 and len(set(names))==47
    assert len(split['val'])==18 and len(split['test'])==18
    assert all('narrow' not in n for n in names)
    assert len(json.loads((out/'failures.json').read_text()))==1
    with np.load(out/names[0]) as d:
        assert d['observation'].shape[1]==200
        assert d['action'][0,0]<0 and d['action'][0,2]>.2
