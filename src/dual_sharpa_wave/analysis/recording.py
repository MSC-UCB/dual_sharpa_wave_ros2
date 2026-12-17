"""Local experiment directories. Keep run artifacts outside the installation."""

import json
import os
import subprocess
import time
from collections import deque
from datetime import datetime
from pathlib import Path


def run_dir(label):
    root = os.getenv('SHARPA_RUN_DIR')
    if not root:
        here = Path.cwd()
        candidates = [
            here,
            here / 'src/dual_sharpa_wave_ros2',
            *here.parents,
            *Path(__file__).resolve().parents,
            *(p / 'src/dual_sharpa_wave_ros2' for p in Path(__file__).parents),
        ]
        repo = next((p for p in candidates if (p / 'src/dual_sharpa_wave/joints.py').is_file()), None)
        if repo is None:
            raise RuntimeError('Run from the Sharpa repository or workspace, or set SHARPA_RUN_DIR')
        root = repo / 'runs'
    path = Path(root).expanduser() / (datetime.now().strftime('%Y%m%d_%H%M%S_%f_') + label)
    path.mkdir(parents=True)
    return path


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')


def revision(path):
    try:
        return subprocess.check_output(
            ['git', '-C', str(path), 'rev-parse', 'HEAD'], text=True, stderr=subprocess.DEVNULL
        ).strip()
    except (OSError, subprocess.CalledProcessError):
        return None


class Recording:
    """Subscribe to driver events in the sending process, persist before plotting."""

    def __init__(self, node, label, options, axes):
        from std_msgs.msg import String

        self.node = node
        self.path = run_dir(label)
        print(f'Recording {self.path}', flush=True)
        self.meta = dict(
            commit=revision(self.path),
            options=vars(options),
            sides=node.sides,
            axes=list(axes),
            tolerance=options.tolerance,
            completed=False,
        )
        write_json(self.path / 'run.json', self.meta)
        self.stream = (self.path / 'events.jsonl').open('w')
        self.started = False
        self.events = []
        self.pending = {s: deque() for s in node.sides}
        self.feedback_at = {}
        self.acks = {}
        self.latest = {}
        self.subs = []
        self.error = None
        for side in node.sides:
            for topic, kind in [('command_event', 'write'), ('joint_sample', 'feedback')]:
                self.subs.append(
                    node.create_subscription(
                        String,
                        f'/sharpa/{side}_hand/{topic}',
                        lambda m, s=side, k=kind: self.receive(s, k, json.loads(m.data)),
                        100,
                    )
                )

    def ready(self):
        return all(s.get_publisher_count() == 1 for s in self.subs)

    def start(self):
        self.meta['drivers'] = self.node.status.copy()
        write_json(self.path / 'run.json', self.meta)
        self.baseline = self.node.positions.copy()
        self.feedback_at = dict.fromkeys(self.node.sides, time.monotonic_ns())
        self.started = True

    def require_progress(self):
        now = time.monotonic_ns()
        if self.error:
            raise RuntimeError(self.error)
        for side, pending in self.pending.items():
            if pending and now - pending[0]['received_ns'] > 200_000_000:
                raise TimeoutError(f'{side}: missing write acknowledgement')
            if now - self.feedback_at[side] > 200_000_000:
                raise TimeoutError(f'{side}: missing recorded feedback')

    def receive(self, side, kind, data):
        if not self.started:
            return
        row = dict(side=side, kind=kind, received_ns=time.monotonic_ns(), **data)
        if kind == 'target':
            self.pending[side].append(row)
        elif kind == 'feedback':
            from .motion_check import DRIFT_RAD

            self.feedback_at[side] = row['received_ns']
            self.latest[side] = row['stamp_ns']
            if any(
                abs(a - b) > DRIFT_RAD
                for i, (a, b) in enumerate(zip(row['position'], self.baseline[side]))
                if i not in self.meta['axes']
            ):
                self.error = f'{side}: other joint drift'
        elif kind == 'write':
            pending = self.pending[side]
            if row.get('error'):
                self.error = f'{side}: {row["error"]}'
            elif not pending or pending.popleft()['stamp_ns'] != row['stamp_ns']:
                self.error = f'{side}: missing or out-of-order write acknowledgement'
            self.acks[side] = row['stamp_ns']
        self.events.append(row)
        self.stream.write(json.dumps(row) + '\n')

    def finish(self, completed, reason):
        from .motion_check import evaluate

        self.stream.close()
        self.meta.update(completed=completed, reason=reason)
        write_json(self.path / 'run.json', self.meta)
        summary = evaluate(
            self.events,
            self.node.sides,
            self.meta['axes'],
            self.meta['tolerance'],
            completed,
            rate=self.meta['options'].get('rate'),
        )
        summary['reason'] = reason
        write_json(self.path / 'summary.json', summary)
        if summary['issues']:
            print('Motion check failed', summary['issues'])
        return summary
