"""ACT inference in a separate venv process; ROS stays on system Python.
Only --drive permits motor commands. No Isaac, network or additional packages.
"""
import argparse
import contextlib
import csv
import json
import math
import os
from pathlib import Path
import queue
import signal
import subprocess
import sys
import threading
import time

ROOT = Path('/home/ubuntu/mentorpi_parking_project')
MODEL = ROOT / 'models/act_018000'


def encode_scan(msg):
    values, mask = [3.0] * 100, [0.0] * 100
    for i, r in enumerate(msg.ranges):
        if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
            angle = (msg.angle_min + i * msg.angle_increment) % (2 * math.pi)
            b = min(int(angle / (2 * math.pi) * 100), 99)
            values[b] = min(values[b], r, 3.0)
            mask[b] = 1.0
    return [v / 3.0 for v in values] + mask


def bounded_action(raw, max_linear, max_angular):
    if len(raw) != 3 or not all(math.isfinite(x) for x in raw):
        raise ValueError('Invalid action')
    return [max(-max_linear, min(max_linear, raw[0])),
            max(-max_linear, min(max_linear, raw[1])),
            max(-max_angular, min(max_angular, raw[2]))]


def worker():
    # Keep stdout exclusively for JSON IPC, including during model loading.
    output = sys.stdout
    with contextlib.redirect_stdout(sys.stderr):
        import numpy as np
        import torch
        import lerobot.policies.act.modeling_act as module
        # Same two device fixes used for the LiDAR-only training setup.
        # Apply in memory; do not modify the installed library.
        p = Path(module.__file__)
        source = p.read_text().replace('batch[OBS_STATE].device',
                                       'next(self.parameters()).device')
        if source != p.read_text():
            exec(compile(source, str(p), 'exec'), module.__dict__)
        ACTPolicy = module.ACTPolicy
        from lerobot.policies.factory import make_pre_post_processors
        torch.set_num_threads(2)
        policy = ACTPolicy.from_pretrained(str(MODEL))
        policy.to('cpu').eval()
        policy.config.device = 'cpu'
        policy.config.n_action_steps = 1
        features = policy.config.input_features
        if set(features) != {'observation.environment_state'} or tuple(
                features['observation.environment_state'].shape) != (200,):
            raise RuntimeError('Expected LiDAR-only 200-D policy')
        pre, post = make_pre_post_processors(
            policy.config, pretrained_path=str(MODEL),
            preprocessor_overrides={'device_processor': {'device': 'cpu'},
                                    'normalizer_processor': {'device': 'cpu'}},
            postprocessor_overrides={'unnormalizer_processor': {'device': 'cpu'}})

        def predict(obs):
            with torch.inference_mode():
                batch = pre({'observation.environment_state':
                             torch.tensor(obs, dtype=torch.float32)})
                result = post(policy.select_action(batch))
            a = result.detach().cpu().numpy().reshape(-1)
            if a.shape != (3,) or not np.isfinite(a).all():
                raise ValueError('Invalid ACT action')
            return a.tolist()

        predict([1.0] * 200)
        policy.reset()
    print(json.dumps({'ready': True}), file=output, flush=True)
    for line in sys.stdin:
        request = json.loads(line)
        start = time.monotonic()
        with contextlib.redirect_stdout(sys.stderr):
            action = predict(request['observation'])
        print(json.dumps({'id': request['id'], 'action': action,
                          'inference_ms': (time.monotonic()-start)*1000}),
              file=output, flush=True)


def ros_main(drive, max_linear, max_angular, duration):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import LaserScan
    import fcntl
    lock = open('/tmp/mentorpi_act_robot.lock', 'w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit('Another ACT robot process is already running.')
    from rclpy.signals import SignalHandlerOptions
    # Keep Ctrl+C as KeyboardInterrupt so the finally block can publish zeros
    # before the ROS context shuts down.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('mentorpi_act_driver')
    child = None
    pub = None
    log = None
    events = queue.Queue()
    topic = '/controller/cmd_vel'
    state = {'scan': None, 'scan_at': 0., 'action': None,
             'action_at': 0., 'pending': None, 'sent_at': 0.,
             'seq': 0, 'active': False, 'fault': None,
             'last_print': 0., 'started': time.monotonic()}

    def other_publishers():
        return sorted(set(info.node_name for info in
            node.get_publishers_info_by_topic(topic)
            if info.node_name != node.get_name()))

    def stop(reason):
        if state['fault'] is None:
            state['fault'] = reason
            print('STOP:', reason, flush=True)
        if pub is not None:
            pub.publish(Twist())

    def scan_cb(msg):
        obs = encode_scan(msg)
        if sum(obs[100:]) < 80:
            stop('Too many invalid LiDAR bins')
            return
        state['scan'] = obs
        state['scan_at'] = time.monotonic()

    def read_results():
        try:
            for line in child.stdout:
                events.put(json.loads(line))
        except Exception as e:
            events.put({'error': str(e)})
        finally:
            events.put({'error': 'Inference process exited'})

    try:
        node.create_subscription(LaserScan, '/scan_raw', scan_cb,
                                 qos_profile_sensor_data)
        # Discover command sources before publishing anything.
        until = time.monotonic() + 2.
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.1)
        others = other_publishers()
        if drive and others:
            raise RuntimeError('Other cmd_vel publishers still running: ' +
                               ', '.join(others) + '. Stop their launch/node first.')
        env = os.environ.copy()
        env.pop('PYTHONPATH', None)
        env.pop('PYTHONHOME', None)
        env['HF_HUB_OFFLINE'] = '1'
        child = subprocess.Popen(
            [str(ROOT / '.venv-act/bin/python'), str(Path(__file__).resolve()), '--worker', '--model', str(MODEL)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
            bufsize=1, env=env, start_new_session=True)
        threading.Thread(target=read_results, daemon=True).start()
        print('Loading ACT on CPU: '+str(MODEL), flush=True)
        ready_until = time.monotonic() + 180.
        while True:
            rclpy.spin_once(node, timeout_sec=.05)
            try:
                result = events.get_nowait()
            except queue.Empty:
                if time.monotonic() > ready_until:
                    raise RuntimeError('ACT loading timeout')
                continue
            if result.get('ready'):
                break
            raise RuntimeError(str(result))
        if state['fault']:
            raise RuntimeError(state['fault'])
        if time.monotonic()-state['scan_at'] > .25:
            raise RuntimeError('No fresh /scan_raw')
        if drive:
            if other_publishers():
                raise RuntimeError('Other command publishers appeared')
            pub = node.create_publisher(Twist, topic, 10)
        else:
            print('Preview only: no motor publisher created.', flush=True)
        folder = ROOT / 'outputs/real_eval'
        folder.mkdir(parents=True, exist_ok=True)
        log = (folder / (time.strftime('%Y%m%d_%H%M%S') + '.csv')).open('w', newline='')
        writer = csv.writer(log)
        writer.writerow(['elapsed_s','scan_receipt_age_s','inference_ms',
                         'raw_vx','raw_vy','raw_wz','vx','vy','wz'])
        state['started'] = time.monotonic()
        print('RUNNING. Ctrl+C = STOP. Max %.0f seconds. Limits: %.2f m/s per axis, %.2f rad/s.' % (duration, max_linear, max_angular), flush=True)

        def tick():
            now = time.monotonic()
            if state['fault']:
                return
            if now-state['started'] > duration:
                stop('Trial duration ended'); return
            if now-state['scan_at'] > .25:
                stop('LiDAR receipt timeout'); return
            if child.poll() is not None:
                stop('ACT process stopped'); return
            if drive and other_publishers():
                stop('Another cmd_vel publisher appeared'); return
            while not events.empty():
                result = events.get_nowait()
                if 'error' in result:
                    stop(result['error']); return
                if result.get('id') != state['pending']:
                    stop('Unexpected ACT response'); return
                elapsed = now-state['sent_at']
                if elapsed > .25:
                    stop('ACT response older than 250 ms'); return
                raw = result['action']
                if len(raw) != 3 or not all(math.isfinite(x) for x in raw):
                    stop('Invalid ACT output'); return
                # Conservative per-axis limits; rotation is supported by the new dataset.
                a = bounded_action(raw, max_linear, max_angular)
                # Request age is checked above and while pending. Command hold
                # lifetime starts when a fresh response is accepted, rather than
                # spending that budget during CPU inference as well.
                state.update(action=a, action_at=now, pending=None)
                writer.writerow([now-state['started'], now-state['scan_at'],
                                 result['inference_ms'], *raw, *a])
                log.flush()
                if now-state['last_print'] > 1.:
                    print('vx=%+.3f vy=%+.3f wz=%+.3f | ACT %.0f ms' %
                          (a[0], a[1], a[2], result['inference_ms']), flush=True)
                    state['last_print'] = now
            if state['pending'] is not None and now-state['sent_at'] > .25:
                stop('ACT inference exceeded 250 ms'); return
            if state['action'] is not None and now-state['action_at'] > .25:
                stop('Action expired'); return
            if pub is not None:
                msg = Twist()
                if state['action'] is not None:
                    msg.linear.x, msg.linear.y, msg.angular.z = state['action']
                pub.publish(msg)
            if state['pending'] is None and now-state['sent_at'] >= .1:
                state['seq'] += 1
                state['pending'] = state['seq']
                state['sent_at'] = now
                child.stdin.write(json.dumps({'id':state['seq'],
                                   'observation':state['scan']})+'\n')
                child.stdin.flush()

        node.create_timer(.05, tick)
        while rclpy.ok() and not state['fault']:
            rclpy.spin_once(node, timeout_sec=.05)
    except KeyboardInterrupt:
        print('Ctrl+C: STOP', flush=True)
    except Exception as e:
        print('STOP:', e, flush=True)
    finally:
        if pub is not None and rclpy.ok():
            for _ in range(5):
                pub.publish(Twist())
                time.sleep(.03)
        if child is not None and child.poll() is None:
            os.killpg(child.pid, signal.SIGTERM)
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
        if log:
            print('Log:', log.name, flush=True)
            log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--worker', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--drive', action='store_true')
    parser.add_argument('--model', type=Path, default=MODEL)
    parser.add_argument('--max-linear', type=float, default=0.10)
    parser.add_argument('--max-angular', type=float, default=0.30)
    parser.add_argument('--duration', type=float, default=15.0)
    args = parser.parse_args()
    if not 0 < args.max_linear <= 0.10 or not 0 <= args.max_angular <= 0.30:
        parser.error('Allowed limits: linear (0,0.10] m/s, angular [0,0.30] rad/s')
    if not 0 < args.duration <= 45:
        parser.error('Trial duration must be in (0,45] seconds')
    MODEL = args.model.resolve()
    if not (MODEL/'model.safetensors').is_file():
        parser.error('Missing model.safetensors in '+str(MODEL))
    worker() if args.worker else ros_main(args.drive, args.max_linear, args.max_angular, args.duration)
