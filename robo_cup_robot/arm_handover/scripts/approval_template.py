#!/usr/bin/env python3
"""Prepare an UNAPPROVED receipt to be completed after physical commissioning.

Never changes firmware or commands motors.
"""
import json
import sys
from pathlib import Path
root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / 'ros2_ws/src/receptionist_arm'))
from receptionist_arm.logic import load_plan, plan_fingerprint
plan, _ = load_plan(root / 'ros2_ws/src/receptionist_arm/config/pointing_plan.json')
out = root / 'config_local' / 'hardware_approval.json'
out.parent.mkdir(exist_ok=True)
if out.exists():
    raise SystemExit(f'Refusing to overwrite existing {out}')
receipt = {
    'plan_sha256': plan_fingerprint(plan),
    'approved': False,
    'physical_clearance_verified': False,
    'e_stop_tested': False,
    'homing_clearance_verified': False,
    'empty_gripper_verified': False,
    'reviewer': '',
    'hardware_version': '',
    'evidence_notes': 'Record actual clearance and supervised joint-by-joint trial results here'
}
out.write_text(json.dumps(receipt, indent=2) + '\n', encoding='utf-8')
print('Wrote UNAPPROVED receipt:', out)
print('SHA256:', receipt['plan_sha256'])
print('DO NOT approve until physical sweep, limits, homing and E-stop are tested.')
