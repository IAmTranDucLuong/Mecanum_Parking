"""ROS bag recorder adapted from the original dataset/record_enter.py.
Enter starts/stops. Six selectable parking cases, 20 accepted episodes each.
Automatic order: three RIGHT cases, pause for setup, then three LEFT cases.
Standard library only. Does not publish any robot or motor commands.
"""
import argparse
import datetime
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

GROUPS = (('forward_right', 'FORWARD - RIGHT BAY', 'Bay on the right at the start: drive forward to align, park in the bay, then stop.'), ('reverse_right', 'REVERSE - RIGHT BAY', 'Bay on the right: start slightly past the alignment point, reverse to align, park, then stop.'), ('lateral_right', 'LATERAL - RIGHT BAY', 'Start nearly aligned with the right bay: move sideways into it, correct the position, then stop.'), ('forward_left', 'FORWARD - LEFT BAY', 'Bay on the left at the start: drive forward to align, park in the bay, then stop.'), ('reverse_left', 'REVERSE - LEFT BAY', 'Bay on the left: start slightly past the alignment point, reverse to align, park, then stop.'), ('lateral_left', 'LATERAL - LEFT BAY', 'Start nearly aligned with the left bay: move sideways into it, correct the position, then stop.'))
TOPICS = ['/scan_raw', '/ascamera/camera_publisher/rgb0/image',
          '/controller/cmd_vel', '/joy', '/tf', '/tf_static']


def ask(prompt):
    return input(prompt).strip().lower()


class Collection:
    def __init__(self, root):
        self.root = root.resolve()
        self.root.mkdir(parents=True, exist_ok=True)
        self.path = self.root / 'collection_manifest.json'
        if self.path.exists():
            self.data = json.loads(self.path.read_text(encoding='utf-8'))
            if self.data.get('version') != 1:
                raise RuntimeError('Unsupported manifest version; refusing to overwrite it.')
        else:
            self.data = {'version': 1, 'episodes': []}

    def save(self):
        temp = self.path.with_suffix('.json.tmp')
        temp.write_text(json.dumps(self.data, indent=2, ensure_ascii=False),
                        encoding='utf-8')
        temp.replace(self.path)

    def complete(self, entry):
        return (self.root / entry['bag'] / 'metadata.yaml').is_file()

    def count(self, group):
        return sum(e['group'] == group and e['status'] == 'accepted'
                   and self.complete(e) for e in self.data['episodes'])

    def summary(self, target):
        print('\n===== ACCEPTED EPISODES =====', flush=True)
        for key, label, _ in GROUPS:
            print('%s: %d / %d' % (label, self.count(key), target), flush=True)
        print('Output directory:', self.root, flush=True)

    def review(self, entry):
        print('\nClosed bag:', self.root / entry['bag'], flush=True)
        print('Keep this episode only if it matches the selected case, parking succeeded without contact, and the joystick was released with the robot stopped for 3-4 seconds.', flush=True)
        while True:
            answer = ask('ENTER: KEEP | r + ENTER: REJECT and retry | q: quit > ')
            if answer == 'q':
                return False
            if answer in ('', 'r'):
                entry['status'] = 'accepted' if answer == '' else 'rejected'
                self.save()
                print('ACCEPTED.' if answer == '' else
                      'REJECTED: files are retained, but this episode does not count toward the target.',
                      flush=True)
                return True

    def recover(self):
        for entry in self.data['episodes']:
            if entry['status'] not in ('recording', 'unreviewed'):
                continue
            if not self.complete(entry):
                entry['status'] = 'failed'
                self.save()
                print('Skipping an earlier bag without metadata:', entry['bag'], flush=True)
                continue
            entry['status'] = 'unreviewed'
            self.save()
            print('A bag from the previous session needs review:', flush=True)
            if not self.review(entry):
                return False
        return True


def close_recorder(proc):
    if proc.poll() is not None:
        return False
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout=30)
        return True
    except subprocess.TimeoutExpired:
        print('Rosbag did not close within 30 seconds. Terminating it; this episode will NOT be counted.', flush=True)
        os.killpg(proc.pid, signal.SIGTERM)
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()
        return False


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output', default='/home/ubuntu/luong_ws/data/raw_parking6')
    ap.add_argument('--per-group', type=int, default=20)
    selection = ap.add_mutually_exclusive_group()
    selection.add_argument('--group', choices=[g[0] for g in GROUPS],
                    help='Record one case directly, without the menu.')
    selection.add_argument('--side', choices=['right', 'left'],
                           help='Record the three cases on one side, without the menu.')
    ap.add_argument('--list', action='store_true', help='List the cases without requiring ROS.')
    ap.add_argument('--layout-id', default='parking_layout_01',
                    help='Parking layout ID; change it when obstacle dimensions or positions change.')
    ap.add_argument('--require-mount', type=Path, help='Refuse recording unless this path is a filesystem mount point.')
    args = ap.parse_args()
    if args.list:
        for i, (key, label, _) in enumerate(GROUPS, 1):
            print('%d. %s [%s]: %d episodes' % (i, label, key, args.per_group))
        print('Total:', len(GROUPS)*args.per_group, 'episodes')
        print('Automatic order: RIGHT first -> pause to change the layout -> LEFT next.')
        return
    if args.per_group < 1:
        ap.error('--per-group must be >= 1')
    if not shutil.which('ros2'):
        raise SystemExit('ros2 was not found. Enter the Docker container and source ROS first.')
    if args.require_mount and not args.require_mount.resolve().is_mount():
        ap.error('Required data disk is not mounted: '+str(args.require_mount))
    # Prevent concurrent recorder instances writing the same session manifest.
    import fcntl
    collection = Collection(Path(args.output))
    with (collection.root / '.recorder.lock').open('w') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('Another recorder is already using this output directory.')
        print('THIS RECORDER DOES NOT CONTROL THE ROBOT. Stop ACT first; use only joystick control.',
              flush=True)
        print('Each episode must be a COMPLETE PARKING ATTEMPT. Reset the robot between recordings.',
              flush=True)
        print('Left/right refers to the bay side relative to the robot at the START of the episode.', flush=True)
        print('Layout ID:', args.layout_id, flush=True)
        collection.summary(args.per_group)
        if not collection.recover():
            return
        try:
            selected = args.group
            layout_note = ''
            selected_side = args.side
            if not selected and not selected_side:
                print('\n===== SELECT A CASE =====', flush=True)
                for i, (key, label, _) in enumerate(GROUPS, 1):
                    print('%d. %s (%d/%d)' % (i, label, collection.count(key),
                                              args.per_group), flush=True)
                while True:
                    choice = ask('Select 1-6 | a: RIGHT then LEFT | p: RIGHT only | t: LEFT only | q: quit > ')
                    if choice == 'q':
                        return
                    if choice == 'a':
                        break
                    if choice in ('p', 't'):
                        selected_side = 'right' if choice == 'p' else 'left'
                        break
                    if choice.isdigit() and 1 <= int(choice) <= len(GROUPS):
                        selected = GROUPS[int(choice)-1][0]
                        break
            layout_note = input('Notes on bay dimensions and the starting pose (ENTER to skip): ').strip()
            previous_side = None
            for key, label, hint in GROUPS:
                if selected and selected != key:
                    continue
                side = 'left' if key.endswith('_left') else 'right'
                if selected_side and side != selected_side:
                    continue
                if collection.count(key) >= args.per_group:
                    continue
                if previous_side is not None and side != previous_side:
                    print('\n===== CHANGE TO THE LEFT-SIDE LAYOUT =====', flush=True)
                    print('The right-side cases are complete. Move the bay to the LEFT and restore the normal bay dimensions before the FORWARD case.', flush=True)
                    if ask('ENTER when the new layout is ready | q: continue another time > ') == 'q':
                        return
                    layout_note = input('Notes on the LEFT-side layout (ENTER to skip): ').strip()
                previous_side = side
                while collection.count(key) < args.per_group:
                    number = collection.count(key) + 1
                    print('\n===== %s: EPISODE %d / %d =====' %
                          (label, number, args.per_group), flush=True)
                    print(hint, flush=True)
                    choice = ask('Position the robot: ENTER to start | q: quit > ')
                    if choice == 'q':
                        return
                    if args.require_mount and not args.require_mount.resolve().is_mount():
                        raise RuntimeError('Data disk is no longer mounted.')
                    if shutil.disk_usage(collection.root).free < 512*1024*1024:
                        raise RuntimeError('Less than 512 MiB free; close and back up the collection.')
                    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
                    relative = str(Path(key) / ('parking_' + key + '_' + stamp))
                    destination = collection.root / relative
                    destination.parent.mkdir(parents=True, exist_ok=True)
                    entry = {'group': key, 'bag': relative, 'status': 'recording',
                             'topics': TOPICS, 'started_at': stamp,
                             'layout_id': args.layout_id,
                             'layout_note': layout_note,
                             'bay_side_at_start': 'left' if key.endswith('_left') else 'right',
                             'task': 'complete_parking',
                             'requires_rotation': False}
                    collection.data['episodes'].append(entry)
                    collection.save()
                    proc = None
                    interrupted = False
                    closed = False
                    try:
                        proc = subprocess.Popen(
                            ['ros2', 'bag', 'record', '-o', str(destination), *TOPICS],
                            stdin=subprocess.DEVNULL, start_new_session=True)
                        # Small startup pause; user must still wait for rosbag's
                        # "Recording..." message before beginning the demonstration.
                        time.sleep(1)
                        if proc.poll() is not None:
                            raise RuntimeError('Rosbag exited unexpectedly; inspect the error above.')
                        print('Wait for rosbag to report Recording before moving the robot.', flush=True)
                        ask('Finish parking, release the joystick for 3-4 seconds, then ENTER to CLOSE THE BAG > ')
                    except (KeyboardInterrupt, EOFError):
                        interrupted = True
                    except Exception as exc:
                        print('Recording error:', exc, flush=True)
                    finally:
                        if proc is not None:
                            closed = close_recorder(proc)
                        entry['status'] = ('unreviewed' if closed and
                                           collection.complete(entry) else 'failed')
                        collection.save()
                    if interrupted:
                        print('\nBag closure requested. The episode will not be accepted automatically.', flush=True)
                        return
                    if entry['status'] == 'failed':
                        print('BAG SAVE NOT CONFIRMED. Stopping so you can inspect the error.', flush=True)
                        return
                    if not collection.review(entry):
                        return
                    collection.summary(args.per_group)
            print('\nALL SELECTED CASES ARE COMPLETE.', flush=True)
        except (KeyboardInterrupt, EOFError):
            print('\nExited.', flush=True)
        finally:
            collection.summary(args.per_group)


if __name__ == '__main__':
    main()
