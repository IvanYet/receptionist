"""Dependency-free contract and guards for the Wei Heng receptionist arm.

No motor control belongs here; physical path approval is a separate process.
"""
import hashlib
import json
import math
from pathlib import Path

JOINT_NAMES = ('base_joint', 'joint_1', 'joint_2', 'joint_3', 'joint_4')
FIRMWARE_LIMITS = ((0.02, 2.65), (-1.60, 0.30), (-1.23, 1.60), (-1.54, 1.26), (-1.55, 3.14))


def parse_j(raw):
    fields = raw.strip().split()
    if len(fields) != 8 or fields[0] != 'J':
        return None
    try:
        state = int(fields[1])
        q = [float(value) for value in fields[2:]]
    except ValueError:
        return None
    if state not in (0, 1, 2, 3) or not all(math.isfinite(v) for v in q):
        return None
    return state, q


def load_plan(path):
    plan = json.loads(Path(path).read_text(encoding='utf-8'))
    if plan.get('schema') != 1:
        raise ValueError('Unsupported pointing plan schema')
    steps = []
    for group in ('home_to_ready', 'ready_to_point'):
        part = plan.get(group)
        if not isinstance(part, list) or not part:
            raise ValueError(f'{group} must be a nonempty list')
        for idx, step in enumerate(part):
            if not isinstance(step, dict) or set(step) != {'joint', 'radians'}:
                raise ValueError(f'{group}[{idx}] needs joint/radians')
            i = step['joint']
            q = step['radians']
            if type(i) is not int or not 0 <= i < 5 or type(q) not in (float, int) or not math.isfinite(q):
                raise ValueError(f'Bad joint/angle at {group}[{idx}]')
            lo, hi = FIRMWARE_LIMITS[i]
            if not lo <= q <= hi:
                raise ValueError(f'Joint limit violation {group}[{idx}]: A{i}={q}')
            steps.append((i, float(q)))
    if len(steps) > 20:
        raise ValueError('Unreasonably long sequence')
    expected_ready = [1.06, -0.35, 0.90, -1.50, -0.20]
    reached = {}
    for step in plan['home_to_ready']:
        reached[step['joint']] = step['radians']
    if any(i not in reached or abs(reached[i] - q) > 1e-5 for i, q in enumerate(expected_ready)):
        raise ValueError('This handover only supports verified C21N READY baseline; edit with a new review if changed')
    return plan, steps


def load_retract(plan):
    """Optional 'point_to_home' steps: back from the pointing pose to the home pose."""
    part = plan.get('point_to_home', [])
    if not isinstance(part, list):
        raise ValueError('point_to_home must be a list')
    steps = []
    for idx, step in enumerate(part):
        if not isinstance(step, dict) or set(step) != {'joint', 'radians'}:
            raise ValueError(f'point_to_home[{idx}] needs joint/radians')
        i, q = step['joint'], step['radians']
        if type(i) is not int or not 0 <= i < 5 or type(q) not in (float, int) or not math.isfinite(q):
            raise ValueError(f'Bad joint/angle at point_to_home[{idx}]')
        lo, hi = FIRMWARE_LIMITS[i]
        if not lo <= q <= hi:
            raise ValueError(f'Joint limit violation point_to_home[{idx}]: A{i}={q}')
        steps.append((i, float(q)))
    if len(steps) > 20:
        raise ValueError('Unreasonably long retract sequence')
    return steps


def plan_fingerprint(plan):
    # Include the entire plan: waypoint order/limits and human notes are bound to approval.
    payload = json.dumps(plan, sort_keys=True, separators=(',', ':'), ensure_ascii=True).encode()
    return hashlib.sha256(payload).hexdigest()


def check_approval(path, plan):
    receipt = json.loads(Path(path).read_text(encoding='utf-8'))
    if receipt.get('plan_sha256') != plan_fingerprint(plan):
        raise ValueError('Motion plan has changed since physical approval')
    for flag in ('approved', 'physical_clearance_verified', 'e_stop_tested',
                 'homing_clearance_verified', 'empty_gripper_verified'):
        if receipt.get(flag) is not True:
            raise ValueError('Live motion blocked: approval flag ' + flag + ' is not true')
    if not str(receipt.get('reviewer', '')).strip() or not str(receipt.get('hardware_version', '')).strip():
        raise ValueError('Live approval must record reviewer and exact hardware version')
    return receipt


def within_joint_limits(q, margin=0.03):
    return len(q) >= 5 and all(lo - margin <= value <= hi + margin
                                for value, (lo, hi) in zip(q[:5], FIRMWARE_LIMITS))


def step_done(q, step, tolerance=0.015):
    i, target = step
    return abs(q[i] - target) <= tolerance
