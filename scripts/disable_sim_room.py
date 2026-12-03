"""Disable room walls in the existing MentorPi Isaac parking simulator.
Run from the project root. Backups are created before editing.
Parking obstacles, robot asset, policy and room-sized floor are preserved.
"""
from datetime import datetime
import json
from pathlib import Path


def prepare(root):
    math_path = root/'parking_math.py'
    run_path = root/'run_in_isaac.py'
    cfg_path = root/'setup.json'
    math = math_path.read_text(encoding='utf-8-sig')
    run = run_path.read_text(encoding='utf-8-sig')
    cfg = json.loads(cfg_path.read_text(encoding='utf-8-sig'))
    if "cfg.get('use_room_boundary', True)" not in math:
        target = "    x0,x1,y0,y1 = cfg['room']"
        if math.count(target) != 1:
            raise RuntimeError('Unexpected collision function. No files changed; send parking_math.py.')
        math = math.replace(target, "    if not cfg.get('use_room_boundary', True):\n        return False\n"+target, 1)
        target = "for rect in cfg['obstacles']+[cfg['room']]:"
        if math.count(target) != 1:
            raise RuntimeError('Unexpected LiDAR loop. No files changed; send parking_math.py.')
        math = math.replace(target, "for rect in cfg['obstacles']+([cfg['room']] if cfg.get('use_room_boundary', True) else []):", 1)
    if "cfg.get('use_room_boundary', True)" not in run:
        start = run.find('    # Room walls also appear in analytic lidar; use the same coordinates.')
        end = run.find("    a,z,c,d=cfg['goal']", start)
        if start < 0 or end < 0 or '/World/Room/Wall_' not in run[start:end]:
            raise RuntimeError('Unexpected room rendering code. No files changed; send run_in_isaac.py.')
        block = run[start:end]
        run = run[:start]+"    if cfg.get('use_room_boundary', True):\n"+''.join('    '+line if line.strip() else line for line in block.splitlines(keepends=True))+run[end:]
    # Script Editor keeps imported modules cached; refresh math on each new test.
    if 'importlib.reload(parking_math)' not in run:
        target = 'from parking_math import ('
        if run.count(target) != 1:
            raise RuntimeError('Unexpected math import. No files changed; send run_in_isaac.py.')
        run = run.replace(target, 'import importlib\nimport parking_math\nimportlib.reload(parking_math)\n'+target, 1)
    cfg['use_room_boundary'] = False
    compile(math, str(math_path), 'exec')
    compile(run, str(run_path), 'exec')
    return {math_path: math, run_path: run, cfg_path: json.dumps(cfg, indent=2)+'\n'}


def main():
    root = Path('isaac_parking')
    replacements = prepare(root)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    for path in replacements:
        backup = path.with_name(path.name+'.backup_'+stamp)
        backup.write_bytes(path.read_bytes())
    for path, contents in replacements.items():
        path.write_text(contents, encoding='utf-8')
    print('DONE: use_room_boundary=false')
    print('Room wall visuals, LiDAR intersections and boundary collision checks are disabled.')
    print('Parking boxes and the rear parking wall remain active.')
    print('Floor dimensions still use room bounds for display only.')
    print('Stop the old Isaac test, then run run_in_isaac.py again in Script Editor.')
    print('ACT server and checkpoint do not need to restart.')


if __name__ == '__main__':
    main()
