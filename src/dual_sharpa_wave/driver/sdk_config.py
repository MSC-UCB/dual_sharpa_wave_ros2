"""Sharpa SDK build detection and explicit per-connection tactile settings."""

import json
from pathlib import Path

from .backend import BackendError


def sdk_metadata(sdk):
    if not getattr(sdk, '__file__', None):
        return {}
    root = Path(sdk.__file__).resolve().parents[2]
    version = root / 'VERSION'
    if not version.is_file():
        return {}
    fields = dict(line.split('=', 1) for line in version.read_text().splitlines() if '=' in line)
    maps = Path('/proc/self/maps')
    if maps.is_file():
        for line in maps.read_text().splitlines():
            if line.endswith('/libsharpa-wave-sdk.so'):
                library = Path(line.split(maxsplit=5)[-1])
                if library.resolve() != (root / 'lib' / library.name).resolve():
                    raise BackendError(f'Mixed Sharpa SDKs: Python from {root}, loaded {library}')
    return dict(sdk_build=fields.get('BUILD_ID'), infer_engine=fields.get('INFER_ENGINE'),
                sdk_root=str(root))


def connect_options(sdk, device, tactile_enabled, cuda_profile):
    if not tactile_enabled:
        return dict(skip_tactile=True)
    if device.get('infer_engine') != 'cuda':
        if cuda_profile:
            raise BackendError('tactile_cuda_180 requires Sharpa Wave CUDA SDK 5.2.0')
        return dict(skip_tactile=False)
    if not hasattr(sdk, 'SharpaWaveConfig'):
        raise BackendError('CUDA SDK lacks per-connection SharpaWaveConfig')
    # CUDA defaults can leave the board streaming at 180 Hz even on reconnect.
    path = cuda_profile or Path(device['sdk_root']) / 'config' / 'tactile.json'
    profile = json.loads(path.read_text())
    fps = 180 if cuda_profile else 30
    for side in ('left', 'right'):
        cfg = profile[side]
        if (cfg['update_firmware'] is not False or cfg['infer_from_device'] is not (fps == 30)
                or cfg['fps'] != fps):
            raise BackendError(f'Invalid CUDA tactile profile for {side}')
    config = sdk.SharpaWaveConfig()
    config.tactile_config_file = str(path)
    return dict(config=config)


def verify_tactile(hand, side, fps):
    from dual_sharpa_wave.tactile.cache import channels
    fingers = json.loads(hand.tactile_summary())['fingers']
    expected = channels(side)
    if (sorted(f['channel'] for f in fingers) != list(expected)
            or any(f['fps'] != fps or f['require_infer'] is not (fps == 30) for f in fingers)):
        raise BackendError(f'Device did not confirm tactile profile at {fps} Hz on all fingers')
    return dict(tactile_fps=fps, infer_from_device=fps == 30)
