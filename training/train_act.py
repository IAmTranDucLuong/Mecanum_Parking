"""LeRobot ACT CLI with the LiDAR-only device compatibility fix used in this project."""
from pathlib import Path


def main():
    import lerobot.policies.act.modeling_act as module
    path = Path(module.__file__)
    source = path.read_text(encoding='utf-8')
    # LeRobot 0.4.3 can access an absent robot joint state just to obtain a device.
    # LiDAR is provided as observation.environment_state, not observation.state.
    if 'batch[OBS_STATE].device' in source:
        patched = source.replace('batch[OBS_STATE].device', 'next(self.parameters()).device')
        exec(compile(patched, str(path), 'exec'), module.__dict__)
    from lerobot.scripts.lerobot_train import main as train
    train()


if __name__ == '__main__':
    main()
