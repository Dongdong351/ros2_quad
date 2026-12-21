#!/usr/bin/env python3
"""Write reference_s92d.json for the quad_policy tests from the s92d policy package.

Run by hand when the package changes:
  ~/.venvs/quad_policy/bin/python make_reference.py models/s92d_65206

The observation and action rules follow the package README ("유지할 계약") and
real_controller_config.json. The trace inputs are synthetic (seeded) and open loop:
they exercise the rules, they are not a walking simulation.
"""
import argparse
import json
import re
from collections import deque
from pathlib import Path

import numpy as np
import onnxruntime

STEPS = 40
SEED = 17


def read(package, name):
    return json.loads((package / name).read_text())


def joint_limits(policy_contract, names):
    """Lower/upper per joint from the regex map in policy_contract.json."""
    lower, upper = [], []
    for name in names:
        hits = [v for k, v in policy_contract['joint_position_clip'].items() if re.fullmatch(k, name)]
        assert len(hits) == 1, name
        lower.append(hits[0][0])
        upper.append(hits[0][1])
    return lower, upper


def check_contract(config, policy_contract):
    """The two package files describe the same contract; stop if they disagree."""
    names = config['joint_names']
    assert names == policy_contract['joint_names']
    assert config['observation']['scales'] == policy_contract['observation_scales']
    assert config['observation']['terms'] == policy_contract['observation_terms']
    assert config['command_deadzone'] == policy_contract['command_deadzone']
    assert config['action_scale'] == policy_contract['action_scale']
    assert config['action_clip_abs'] == policy_contract['action_clip']
    assert config['default_joint_pos_rad'] == [policy_contract['default_joint_pos'][n] for n in names]
    assert (config['joint_lower_rad'], config['joint_upper_rad']) == joint_limits(policy_contract, names)
    obs = config['observation']
    assert obs['history_frames'] * sum(obs['frame_term_sizes']) == policy_contract['input_dim'] == 450
    assert abs(1.0 / config['policy_hz'] - policy_contract['control_dt']) < 1e-12


class Rules:
    """Observation history and action conversion, written from the README."""

    def __init__(self, config):
        obs = config['observation']
        self.history = obs['history_frames']
        self.sizes = obs['frame_term_sizes']
        self.scales = np.array(obs['scales'])
        self.clip = obs['raw_clip_abs_before_scaling']
        self.deadzone = config['command_deadzone']['threshold_m_s']
        self.default = np.array(config['default_joint_pos_rad'])
        self.lower = np.array(config['joint_lower_rad'])
        self.upper = np.array(config['joint_upper_rad'])
        self.action_scale = config['action_scale']
        self.action_clip = config['action_clip_abs']
        self.terms = None

    def command(self, raw):
        vx, vy, wz = raw
        # README: sqrt(vx^2 + vy^2) <= 0.15 -> XY zero, yaw kept (inclusive, l2).
        if np.sqrt(vx * vx + vy * vy) <= self.deadzone:
            vx = vy = 0.0
        return np.array([vx, vy, wz])

    def observe(self, angular_velocity, projected_gravity, raw_command, q, dq, last_action):
        raw_terms = [np.asarray(angular_velocity), np.asarray(projected_gravity), self.command(raw_command),
                     np.asarray(q) - self.default, np.asarray(dq), np.asarray(last_action)]
        frame = [np.clip(t, -self.clip, self.clip) * s for t, s in zip(raw_terms, self.scales)]
        assert [len(t) for t in frame] == self.sizes
        if self.terms is None:   # first frame after a reset fills the whole history
            self.terms = [deque([t] * self.history, maxlen=self.history) for t in frame]
        else:
            for buffer, t in zip(self.terms, frame):
                buffer.append(t)
        # term-major; inside a term oldest -> newest
        return np.concatenate([np.concatenate(list(buffer)) for buffer in self.terms]).astype(np.float32)

    def act(self, raw_action):
        action = np.clip(raw_action, -self.action_clip, self.action_clip)
        q_target = np.clip(self.default + self.action_scale * action, self.lower, self.upper)
        return action, q_target


def quaternion_wxyz(roll, pitch, yaw):
    cr, sr = np.cos(roll / 2), np.sin(roll / 2)
    cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


def projected_gravity(q_wxyz):
    """World [0, 0, -1] expressed in the body frame: R(q)^T g."""
    w, x, y, z = q_wxyz
    rotation = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                         [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                         [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    return rotation.T @ np.array([0.0, 0.0, -1.0])


# Raw commands (vx, vy, wz) before the dead zone, five policy steps each.
COMMANDS = [
    (0.0, 0.0, 0.0),        # standing
    (0.10, 0.05, 0.0),      # inside the dead zone
    (0.30, 0.0, 0.0),       # forward
    (0.0, 0.0, 0.40),       # yaw only
    (0.08, -0.10, 0.25),    # XY inside the dead zone, yaw kept
    (0.20, -0.15, -0.30),   # outside, all axes
    (-0.25, 0.10, 0.0),     # backward and left
    (0.10, 0.11, -0.50),    # |xy| = 0.1487, just inside
]


def make_trace(rules, policy, kp, kd):
    rng = np.random.default_rng(SEED)
    trace, last_action, q_target = [], np.zeros(12), rules.default.copy()
    for step in range(STEPS):
        t = step * 0.02
        roll, pitch, yaw = 0.06 * np.sin(2.1 * t), 0.04 * np.sin(1.3 * t + 0.5), 0.3 * t
        orientation = quaternion_wxyz(roll, pitch, yaw)
        gravity = projected_gravity(orientation)
        angular_velocity = 0.4 * np.sin(3.0 * t + np.arange(3)) + rng.normal(0.0, 0.15, 3)
        command = np.array(COMMANDS[step // 5])
        q = np.clip(q_target + rng.normal(0.0, 0.04, 12), rules.lower, rules.upper)
        dq = rng.normal(0.0, 1.5, 12)
        # Use the inputs as they are stored (9 digits): the last action feeds back, so a trace computed from
        # unrounded inputs drifts by 1e-4 within 40 steps when it is replayed from the file.
        angular_velocity, gravity, q, dq = (np.array(rounded(v)) for v in (angular_velocity, gravity, q, dq))

        observation = rules.observe(angular_velocity, gravity, command, q, dq, last_action)
        raw_action = policy(observation[None])[0].astype(np.float64)
        action, q_target = rules.act(raw_action)
        trace.append({
            'angular_velocity': angular_velocity, 'orientation_wxyz': orientation,
            'projected_gravity': gravity, 'velocity_command': command, 'q': q, 'dq': dq,
            'observation': observation, 'raw_action': raw_action, 'action': action,
            'q_target': q_target, 'kp': kp, 'kd': kd})
        last_action = action
    return trace


def rounded(values):
    return [float(f'{v:.9g}') for v in np.asarray(values, dtype=np.float64)]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('package', type=Path, help='s92d policy package directory (models/s92d_65206)')
    parser.add_argument('--out', type=Path, default=Path(__file__).resolve().parent / 'reference_s92d.json')
    args = parser.parse_args()

    config = read(args.package, 'real_controller_config.json')
    policy_contract = read(args.package, 'policy_contract.json')
    inference = read(args.package, 'inference_reference.json')
    check_contract(config, policy_contract)

    options = onnxruntime.SessionOptions()
    options.intra_op_num_threads = 1
    session = onnxruntime.InferenceSession(str(args.package / 'policy.onnx'), options,
                                           providers=['CPUExecutionProvider'])
    input_name, output_name = session.get_inputs()[0].name, session.get_outputs()[0].name

    def policy(observations):
        return session.run([output_name], {input_name: np.asarray(observations, dtype=np.float32)})[0]

    actions = policy(inference['observations'])
    np.testing.assert_allclose(actions, inference['actions'], rtol=0, atol=1e-5)
    print(f'package inference: max |action - expected| = {np.max(np.abs(actions - inference["actions"])):.3g}')

    trace = make_trace(Rules(config), policy, config['kp_nm_per_rad'], config['kd_nm_s_per_rad'])
    for step in trace:
        for key, value in step.items():
            step[key] = rounded(value)

    reference = {
        'source': f'{args.package.name}; written by make_reference.py (seed {SEED})',
        # policy_file and policy_format describe policy.pt, which models/ does not ship; config['onnx'] stays.
        'contract': {'real_controller_config': {k: v for k, v in config.items()
                                                if k not in ('policy_file', 'policy_format')},
                     'policy_contract': policy_contract},
        'inference': {'observations': inference['observations'], 'actions': inference['actions']},
        'trace': trace,
    }
    args.out.write_text(json.dumps(reference, ensure_ascii=False) + '\n')
    deadzoned = sum(np.hypot(s['velocity_command'][0], s['velocity_command'][1]) <= 0.15 for s in trace)
    print(f'{args.out}: {len(trace)} steps, {deadzoned} with |xy| <= dead zone')


if __name__ == '__main__':
    main()
