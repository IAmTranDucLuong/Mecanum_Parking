"""Non-Isaac smoke checks; run with NumPy in any environment."""
from pathlib import Path
import json
import numpy as np
from parking_math import *

cfg=json.loads((Path(__file__).parent/'setup.json').read_text())
validate_config(cfg)
pose=np.array(cfg['start'],float)
for _ in range(50):
    pose,hit=advance(pose,[0,-.1,0],cfg)
    assert not hit
assert np.allclose(pose,[0,0,0],atol=1e-8)
assert inside_goal(pose,cfg)
pose=np.array([.195,0.,0.])
new,hit=advance(pose,[.1,0,0],cfg)
assert hit and np.allclose(new,pose)
pose=np.array([0.,.5,np.pi/2])
new,hit=advance(pose,[.1,0,0],cfg)
assert np.allclose(new[:2],[0,.51])
assert abs(np.linalg.norm(bounded_action([.1,.1,0],cfg)[:2])-.1)<1e-8
r,o,d=lidar(np.array(cfg['start']),cfg)
assert len(r)==400 and np.isfinite(r).all()
obs=encode_scan(r,cfg)
assert obs.shape==(200,) and np.isfinite(obs).all()
r=np.full(400,np.nan);r[0]=.5;r[4]=20.
obs=encode_scan(r,cfg)
assert np.isclose(obs[0],.5/3) and obs[100]==1 and obs[101]==0
assert stopped(np.array([.005,.005,0]),cfg)
assert not stopped(np.array([.1,0,0]),cfg)
print('PASS: translation, yaw frame transform, swept collision, goal, speed bound, lidar, preprocessing, stop threshold')
