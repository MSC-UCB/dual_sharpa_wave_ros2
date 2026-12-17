"""Local experiment directories. Keep run artifacts outside the installation."""
from datetime import datetime
import json
import os
from pathlib import Path
import subprocess


def run_dir(label):
    root = os.getenv('SHARPA_RUN_DIR')
    if not root:
        here = Path.cwd()
        candidates = [here, here / 'src/dual_sharpa_wave_ros2', *here.parents]
        repo = next((p for p in candidates if (p / 'src/dual_sharpa_wave/joints.py').is_file()), None)
        if repo is None:
            raise RuntimeError('Run from the Sharpa repository or workspace, or set SHARPA_RUN_DIR')
        root = repo / 'run'
    path = Path(root).expanduser() / (datetime.now().strftime('%Y%m%d_%H%M%S_%f_') + label)
    path.mkdir(parents=True)
    return path


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')


def revision(path):
    try:
        return subprocess.check_output(['git', '-C', str(path), 'rev-parse', 'HEAD'],
                                       text=True, stderr=subprocess.DEVNULL).strip()
    except (OSError, subprocess.CalledProcessError):
        return None
