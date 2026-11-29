"""Bit-exact model of the whole chip (asti_gait_chip): ZMP gait scheduler -> neural IK accelerator.

The model works at packet level: one trajectory packet per sample, one joint packet per trajectory
packet. Software actions (APB writes, step pushes) are events applied right after packet n, which is
exactly how the testbench drives the RTL.

    python chip_model.py                 # runs the normal scenario, prints a summary

IK accelerator, per packet (all integer):
    mid    = (lf + rf) >>> 1
    pelvis = mid + P0 + (((com - mid - C0) * INV_GAIN) >>> 12)        INV_GAIN in Q2.12
    d_L    = lf - pelvis - NOM_L,   d_R = rf - pelvis - NOM_R, then d_R.y negated (mirror)
    x8     = sat_s8(d >>> 2)                                          LSB 2^-10 m
    q_raw  = MLP(x8)  for each leg; right leg: negate q0, q1, q4
    q      = clamp(q_raw, JLIM_MIN[j], JLIM_MAX[j]); then |q - q_prev| <= DQ_MAX (not on the first
             packet of a run, k == 0 with step_start)
"""
import argparse
import json
import numpy as np
from zmp_scheduler import (ZgsModel, default_params, q, f, user_bits, PARAMS, RUN, DRAIN,
                           STATE_NAMES)
from train_nn_ik import nn_forward_int, MIRROR_Q, OUT_FRAC

# ---------------------------------------------------------------- register map (byte addresses)
Z_CTRL, Z_STATUS, Z_FLAGS, Z_IRQ_EN, Z_DIV, Z_STEP_PUSH = 0x000, 0x004, 0x008, 0x00C, 0x010, 0x014
Z_SAMPLE_COUNT, Z_STEP_COUNT, Z_OVERRUN_COUNT = 0x018, 0x01C, 0x020
Z_PARAM = {name: 0x040 + 4 * i for i, name in enumerate(PARAMS)}
CTRL_START, CTRL_STOP, CTRL_ABORT, CTRL_COMMIT = 1, 2, 4, 8

I_CTRL, I_STATUS, I_FLAGS, I_IRQ_EN, I_DEADLINE = 0x100, 0x104, 0x108, 0x10C, 0x110
I_MEM_ADDR, I_MEM_DATA, I_PKT_COUNT, I_STALE_COUNT, I_MAX_CYCLES = 0x114, 0x118, 0x11C, 0x120, 0x124
GEOM = ['P0_X', 'P0_Y', 'P0_Z', 'C0_X', 'C0_Y', 'C0_Z', 'INV_X', 'INV_Y', 'INV_Z',
        'NOML_X', 'NOML_Y', 'NOML_Z', 'NOMR_X', 'NOMR_Y', 'NOMR_Z']
I_GEOM = {name: 0x140 + 4 * i for i, name in enumerate(GEOM)}
I_JLIM = [0x180 + 4 * j for j in range(12)]
I_DQ_MAX = 0x1B0
PORT_PUSH = 0xFFF          # pseudo-address: a push on the direct footstep-planner port

# IK sticky flags
IF_DEADLINE, IF_LIMIT, IF_RATE, IF_STALE, IF_MEM_ERR = 0, 1, 2, 3, 4

# network memory map behind MEM_ADDR / MEM_DATA
W_BASE, B_BASE, S_BASE, MEM_WORDS = 0, 1312, 1382, 1452

SIGNED_PARAMS = {'ZMP_XC'}


def load_layers(path):
    w = np.load(path)
    n = len([k for k in w.files if k.startswith('W')])
    return [{'W': w[f'W{i}'], 'b': w[f'b{i}'], 'shift': w[f's{i}']} for i in range(1, n + 1)]


def default_ik(p, params):
    nom_l = [q(v) for v in p['foot_tip_rel_pelvis']['left']]
    nom_r = [q(v) for v in p['foot_tip_rel_pelvis']['right']]
    p0 = [-(nom_l[i] + nom_r[i]) // 2 for i in range(3)]
    c0 = [0, 0, params['ZC']]
    inv = [q(1 / g) for g in p['com_per_pelvis_shift_xyz']]
    geom = dict(zip(GEOM, p0 + c0 + inv + nom_l + nom_r))
    return {'geom': geom, 'jlim': [(-32768, 32767)] * 12, 'dq_max': 32767}


class IkModel:
    def __init__(self, ik, layers):
        self.g = ik['geom']
        self.jlim = ik['jlim']
        self.dq_max = ik['dq_max']
        self.layers = layers
        self.prev = [0] * 12
        self.prev_valid = False
        self.flags = 0
        self.packets = 0

    def process(self, pkt):
        g = self.g
        com, lf, rf = pkt['com'], pkt['lf'], pkt['rf']
        ax = 'XYZ'
        mid = [(lf[i] + rf[i]) >> 1 for i in range(3)]
        pel = [mid[i] + g[f'P0_{ax[i]}'] + (((com[i] - mid[i] - g[f'C0_{ax[i]}']) * g[f'INV_{ax[i]}']) >> 12)
               for i in range(3)]
        d_l = [lf[i] - pel[i] - g[f'NOML_{ax[i]}'] for i in range(3)]
        d_r = [rf[i] - pel[i] - g[f'NOMR_{ax[i]}'] for i in range(3)]
        d_r[1] = -d_r[1]
        x8 = np.clip(np.array([d_l, d_r], dtype=np.int64) >> 2, -128, 127)
        qa = nn_forward_int(self.layers, x8)
        raw = [int(v) for v in qa[0]] + [int(v) for v in qa[1] * MIRROR_Q]
        if pkt['k'] == 0 and pkt['step_start']:
            self.prev_valid = False
        out = []
        for j, v in enumerate(raw):
            lo, hi = self.jlim[j]
            c = min(max(v, lo), hi)
            if c != v:
                self.flags |= 1 << IF_LIMIT
            if self.prev_valid:
                d = c - self.prev[j]
                if d > self.dq_max:
                    c = self.prev[j] + self.dq_max
                    self.flags |= 1 << IF_RATE
                elif d < -self.dq_max:
                    c = self.prev[j] - self.dq_max
                    self.flags |= 1 << IF_RATE
            out.append(c)
        self.prev = out
        self.prev_valid = True
        self.packets += 1
        return {'pelvis': pel, 'x8': x8.tolist(), 'q_raw': raw, 'q': out}


def to_signed16(v):
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def apply_write(zgs, addr, data):
    """The software writes the scenarios use, applied to the model."""
    if addr == Z_CTRL:
        if data & CTRL_COMMIT:
            zgs.commit()
        if data & CTRL_STOP:
            zgs.stop()
        if data & CTRL_ABORT:
            zgs.abort()
    elif addr in (Z_STEP_PUSH, PORT_PUSH):
        zgs.push(to_signed16(data))
    elif addr in Z_PARAM.values():
        name = PARAMS[(addr - 0x040) // 4]
        zgs.write_param(name, to_signed16(data) if name in SIGNED_PARAMS else data & 0xFFFF)
    else:
        raise ValueError(f'event write to {addr:#x} not modelled')


def run_scenario(sc, layers, max_samples=20000):
    """sc: params, ik, steps (pushed before start), events {packet count n: [(addr, data), ...]}."""
    zgs = ZgsModel(sc['params'])
    ik = IkModel(sc['ik'], layers)
    for length in sc['steps']:
        zgs.push(length)
    zgs.start()
    recs = []
    while zgs.state in (RUN, DRAIN) and len(recs) < max_samples:
        pkt = zgs.sample()
        out = ik.process(pkt)
        recs.append({**pkt, **out})
        for addr, data in sc['events'].get(len(recs), []):
            apply_write(zgs, addr, data)
    return zgs, ik, recs


def step_plan(n_steps, step_len):
    """Q3.12 step lengths: start in place, half step, full steps, half step, stop."""
    L = q(step_len)
    return [0, L // 2] + [L] * (n_steps - 4) + [L // 2, 0]


def normal_scenario(p, n_steps=12, step_len=0.05):
    params = default_params(p)
    return {'params': params, 'ik': default_ik(p, params), 'steps': step_plan(n_steps, step_len),
            'events': {}}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--params', default='asti_params.json')
    ap.add_argument('--weights', default='nn_ik_weights.npz')
    ap.add_argument('--steps', type=int, default=12)
    ap.add_argument('--step-len', type=float, default=0.05)
    args = ap.parse_args()
    with open(args.params) as fh:
        p = json.load(fh)
    sc = normal_scenario(p, args.steps, args.step_len)
    zgs, ik, recs = run_scenario(sc, load_layers(args.weights))
    x8 = np.array([r['x8'] for r in recs]).ravel()
    ql = np.array([r['q'][:6] for r in recs]) / 2 ** OUT_FRAC
    print(f'{len(recs)} samples, {zgs.step_count} steps, final state {STATE_NAMES[zgs.state]}, '
          f'scheduler flags {zgs.flags:#04x}, IK flags {ik.flags:#04x}')
    print(f'walked {f(recs[-1]["x_k"] + recs[-1]["com"][0]):.3f} m; network input range {x8.min()}..{x8.max()}')
    print('left-leg joint range (deg):', np.degrees(ql.min(0)).round(1), np.degrees(ql.max(0)).round(1))


if __name__ == '__main__':
    main()
