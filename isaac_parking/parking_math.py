"""Pure NumPy math: body-frame velocities, footprint collision, planar lidar.
No ROS, Isaac or motor control. Configuration is illustrative until measured.
"""
import math
import numpy as np


def rectangle(rect):
    x0, x1, y0, y1 = rect
    return np.array([[x0,y0],[x1,y0],[x1,y1],[x0,y1]], dtype=float)


def footprint(pose, length, width):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    rotation = np.array([[c,-s],[s,c]])
    return rectangle([-length/2,length/2,-width/2,width/2]) @ rotation.T + pose[:2]


def overlaps(a, b):
    for poly in (a,b):
        for edge in np.roll(poly,-1,axis=0)-poly:
            axis = np.array([-edge[1],edge[0]])
            pa,pb = a@axis,b@axis
            if pa.max() < pb.min() or pb.max() < pa.min():
                return False
    return True


def bounded_action(action, cfg):
    a = np.asarray(action,dtype=float)
    if a.shape != (3,) or not np.isfinite(a).all():
        raise ValueError('Action must contain 3 finite values')
    a = a.copy()
    speed = np.linalg.norm(a[:2])
    if speed > cfg['max_linear_speed']:
        a[:2] *= cfg['max_linear_speed']/speed
    a[2] = np.clip(a[2],-cfg['max_angular_speed'],cfg['max_angular_speed'])
    return a


def collision(pose, cfg):
    f = footprint(pose,cfg['body_length'],cfg['body_width'])
    if any(overlaps(f,rectangle(b)) for b in cfg['obstacles']):
        return True
    if not cfg.get('use_room_boundary', True):
        return False
    x0,x1,y0,y1 = cfg['room']
    return bool(np.any(f[:,0] < x0) or np.any(f[:,0] > x1)
                or np.any(f[:,1] < y0) or np.any(f[:,1] > y1))


def advance(pose, action, cfg):
    """Substep sweep; invalid proposal freezes at original pose and ends trial."""
    q = np.asarray(pose,dtype=float).copy()
    a = bounded_action(action,cfg)
    n = max(1,int(np.ceil(np.linalg.norm(a[:2])*cfg['dt']/0.002)),
            int(np.ceil(abs(a[2])*cfg['dt']/0.01)))
    for _ in range(n):
        c,s = math.cos(q[2]), math.sin(q[2])
        q += cfg['dt']/n * np.array([c*a[0]-s*a[1],s*a[0]+c*a[1],a[2]])
        if collision(q,cfg):
            return np.asarray(pose,dtype=float).copy(), True
    q[2] = (q[2]+math.pi)%(2*math.pi)-math.pi
    return q, False


def inside_goal(pose,cfg):
    f = footprint(pose,cfg['body_length'],cfg['body_width'])
    x0,x1,y0,y1 = cfg['goal']
    yaw_error = (pose[2]-cfg['goal_yaw']+math.pi)%(2*math.pi)-math.pi
    return bool(np.all((f[:,0]>=x0)&(f[:,0]<=x1)&(f[:,1]>=y0)&(f[:,1]<=y1))
                and abs(yaw_error)<=math.radians(cfg['goal_yaw_tolerance_deg']))


def stopped(action,cfg):
    return bool(np.linalg.norm(action[:2])<=cfg['stop_linear_threshold']
                and abs(action[2])<=cfg['stop_angular_threshold'])


def lidar(pose,cfg):
    """Analytic ray intersections with SAME rectangles rendered in Isaac.
    No moving people, robot self-occlusion, RTX optics, motion distortion or delay.
    """
    x,y,yaw = pose
    ox,oy,oyaw = cfg['lidar_offset']
    c,s = math.cos(yaw),math.sin(yaw)
    origin = np.array([x+c*ox-s*oy,y+s*ox+c*oy])
    ang = cfg['scan_angle_min']+np.arange(cfg['scan_beams'])*cfg['scan_angle_increment']
    world_ang = ang+yaw+oyaw
    directions = np.c_[np.cos(world_ang),np.sin(world_ang)]
    ranges = np.full(len(ang),cfg['range_max'],dtype=float)
    for rect in cfg['obstacles']+([cfg['room']] if cfg.get('use_room_boundary', True) else []):
        points = rectangle(rect)
        for a,b in zip(points,np.roll(points,-1,axis=0)):
            v = b-a
            den = directions[:,0]*v[1]-directions[:,1]*v[0]
            ok = np.abs(den)>1e-10
            w = a-origin
            t = np.full(len(ang),np.inf)
            u = np.full(len(ang),np.inf)
            t[ok] = (w[0]*v[1]-w[1]*v[0])/den[ok]
            u[ok] = (w[0]*directions[ok,1]-w[1]*directions[ok,0])/den[ok]
            valid = ok & (t>=0) & (u>=0) & (u<=1)
            ranges = np.minimum(ranges,np.where(valid,t,np.inf))
    ranges[ranges<cfg['range_min']] = np.nan
    return ranges, origin, directions


def encode_scan(ranges,cfg):
    """Match bag_to_npz: min-per-angle-bin + clip + valid mask."""
    r = np.asarray(ranges,dtype=float)
    angles = (cfg['scan_angle_min']+np.arange(len(r))*cfg['scan_angle_increment'])%(2*np.pi)
    n,clip = cfg['bins'],cfg['clip_m']
    idx = np.minimum((angles/(2*np.pi)*n).astype(int),n-1)
    good = np.isfinite(r)&(r>=cfg['range_min'])&(r<=cfg['range_max'])
    values = np.full(n,clip,dtype=float)
    mask = np.zeros(n)
    np.minimum.at(values,idx[good],np.clip(r[good],0,clip))
    mask[idx[good]]=1
    return np.r_[values/clip,mask].astype(np.float32)


def validate_config(cfg):
    if cfg['dt']<=0 or cfg['clip_m']<=0 or cfg['range_min']>=cfg['range_max']:
        raise ValueError('Invalid timing or lidar range')
    if cfg['bins']!=100:
        raise ValueError('This checkpoint expects 100 bins plus 100 validity flags')
    if collision(np.array(cfg['start']),cfg):
        raise ValueError('Start footprint collides: edit setup.json')
