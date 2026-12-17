"""Canonical URDF order, checked against SDK 5.0.10.6 sample indices 0..21.

Model revision: 0d19cac602f46456b819e4b6a2c09a74982c9a3e, with_flange variants.
SDK calls thumb joint 4 DIP; the official URDF names the same joint thumb_IP.
"""

import math
import xml.etree.ElementTree as ET
from collections.abc import Sequence
from numbers import Real
from pathlib import Path


JOINT_SUFFIXES = (
    'thumb_CMC_FE', 'thumb_CMC_AA', 'thumb_MCP_FE', 'thumb_MCP_AA', 'thumb_IP',
    'index_MCP_FE', 'index_MCP_AA', 'index_PIP', 'index_DIP',
    'middle_MCP_FE', 'middle_MCP_AA', 'middle_PIP', 'middle_DIP',
    'ring_MCP_FE', 'ring_MCP_AA', 'ring_PIP', 'ring_DIP',
    'pinky_CMC', 'pinky_MCP_FE', 'pinky_MCP_AA', 'pinky_PIP', 'pinky_DIP',
)
JOINT_COUNT = len(JOINT_SUFFIXES)
# sdk[i] maps to canonical[SDK_TO_URDF_INDEX[i]]. Both checked models use identity.
SDK_TO_URDF_INDEX = tuple(range(JOINT_COUNT))
URDF_TO_SDK_INDEX = tuple(SDK_TO_URDF_INDEX.index(i) for i in range(JOINT_COUNT))


def joint_names(side: str) -> tuple[str, ...]:
    if side not in ('left', 'right'):
        raise ValueError("side must be 'left' or 'right'")
    return tuple(f'{side}_{suffix}' for suffix in JOINT_SUFFIXES)


# Absolute radians: tolerate representation/degree-conversion noise at a limit.
JOINT_LIMIT_TOLERANCE_RAD = 1e-7


def validate_positions(positions: Sequence[float]) -> list[float]:
    if len(positions) != JOINT_COUNT:
        raise ValueError(f'position must contain exactly {JOINT_COUNT} values')
    if any(isinstance(q, bool) or not isinstance(q, Real) for q in positions):
        raise ValueError('position values must be real numbers')
    result = [float(q) for q in positions]
    if not all(math.isfinite(q) for q in result):
        raise ValueError('position values must be finite (no NaN or infinity)')
    return result


def bounded_joint_positions(positions, limits, names) -> list[float]:
    """Reject real overruns; snap only numerical boundary noise to exact limits."""
    result = validate_positions(positions)
    if len(limits) != JOINT_COUNT or len(names) != JOINT_COUNT:
        raise ValueError('limits and names must contain exactly 22 values')
    for index, (name, value, (lo, hi)) in enumerate(zip(names, result, limits)):
        if value < lo - JOINT_LIMIT_TOLERANCE_RAD or value > hi + JOINT_LIMIT_TOLERANCE_RAD:
            raise ValueError(f'{name}: {value} rad outside [{lo}, {hi}]')
        result[index] = min(hi, max(lo, value))
    return result


def canonical_positions(
    names: Sequence[str], positions: Sequence[float], canonical: Sequence[str],
) -> list[float]:
    values = validate_positions(positions)
    if len(names) == 0:
        return values
    if len(names) != JOINT_COUNT or len(set(names)) != JOINT_COUNT:
        raise ValueError('name must contain 22 distinct canonical joint names')
    if set(names) != set(canonical):
        raise ValueError('name contains unknown or missing canonical joints')
    by_name = dict(zip(names, values))
    return [by_name[name] for name in canonical]


SIDES = ('left', 'right')


def positive(value, name, *, allow_zero=False):
    if not math.isfinite(value) or value < 0 or (value == 0 and not allow_zero):
        raise ValueError(f'{name} must be finite and {"nonnegative" if allow_zero else "positive"}')
    return value


def load_limits(share: Path, *, velocities=False):
    limits = {}
    for side in SIDES:
        root = ET.parse(share / 'urdf' / f'{side}_sharpa_wave_with_flange.urdf').getroot()
        joints = {j.get('name'): j for j in root.findall('joint')}
        bounds = []
        for name in joint_names(side):
            limit = joints[name].find('limit')
            lo, hi = float(limit.get('lower')), float(limit.get('upper'))
            if not math.isfinite(lo) or not math.isfinite(hi) or lo >= hi:
                raise ValueError(f'invalid model limits: {name}')
            bounds.append(positive(float(limit.get('velocity')), name) if velocities else (lo, hi))
        limits[side] = tuple(bounds)
    return limits


def bounded_positions(side, positions, limits):
    return bounded_joint_positions(positions, limits[side], joint_names(side))


def selected_sides(sides):
    sides = tuple(sides)
    if not sides or len(set(sides)) != len(sides) or any(s not in SIDES for s in sides):
        raise ValueError('sides must contain left and/or right, without duplicates')
    return sides
