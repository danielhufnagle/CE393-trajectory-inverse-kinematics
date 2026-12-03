"""Play the hgc_top joint packets (the RTL's output in test I-03) into the simulated Asti, and
compare with the golden chip model's walk played the same way.

    python sim_hgc.py                     # HGC walk, then the reference walk
    python sim_hgc.py --only hgc          # just the HGC walk
    python sim_hgc.py --load-model        # first run in an empty scene: load Asti
    python sim_hgc.py --hgc-dir DIR       # another hgc_top run (joints.txt + traj.txt)

Both runs drive only joint targets (no IK in the simulator), 5 ms per packet, like the chip. Each
run settles for 1 s in the nominal stance, plays every packet, then holds the last pose for 1 s.

Inputs for the HGC run, from src/tb/hgc/single/:
    joints.txt   expected joint packets of I-03 (bit-exact with the RTL)
    traj.txt     the ZGS -> IK trajectory packets of the same run (flags give stance and DS)

Reported per run: whether Asti fell, forward travel of the feet, pelvis tilt, and where the measured
centre of pressure (ZMP) was: inside the stance foot during single support, and inside the box
around both feet at all times.
"""
import argparse
import json
import math
import os
import numpy as np
from asti_sim import Asti
from chip_model import normal_scenario, run_scenario, load_layers
from train_nn_ik import OUT_FRAC

HERE = os.path.dirname(os.path.abspath(__file__))
HGC = os.path.normpath(os.path.join(HERE, '..', 'tb', 'hgc', 'single'))
DT = 0.005


def s16(v):
    return ((v & 0xFFFF) ^ 0x8000) - 0x8000


def unpack_q(word):
    return [s16(word >> (16 * j)) / 2 ** OUT_FRAC for j in range(12)]


def hgc_walk(d=HGC):
    """Joint angles (rad) and per-packet stance / single-support flags of the HGC run."""
    q = [unpack_q(int(l, 16)) for l in open(os.path.join(d, 'joints.txt')) if l.strip()]
    stance, single = [], []
    for l in open(os.path.join(d, 'traj.txt')):
        data, user = (int(v, 16) for v in l.split())
        stance.append((user >> 16) & 1)                       # 0: left foot on the ground
        lift = max(s16(data >> (16 * 5)), s16(data >> (16 * 8)))  # swing foot z (left / right)
        single.append(int(not (user >> 18) & 1 and lift > 0))  # not in double support, foot lifted
    assert len(q) == len(stance), 'joints.txt and traj.txt differ in length'
    return q, stance, single


def reference_walk(p, steps, step_len):
    sc = normal_scenario(p, steps, step_len)
    _, _, out = run_scenario(sc, load_layers(os.path.join(HERE, 'nn_ik_weights.npz')))
    q = [[v / 2 ** OUT_FRAC for v in o['q']] for o in out]
    return q, [o['stance'] for o in out], [o['single'] for o in out]


def z_axis(pose):
    """World direction of the pose's local z axis (pose = x y z qx qy qz qw)."""
    x, y, z, w = pose[3:7]
    return np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])


def play(asti, name, q, stance, single, p):
    asti.start(dt=DT)
    rows, fell = [], None
    try:
        st = None
        for _ in range(200):                                    # settle 1 s
            st = asti.step()
        g0 = [(st['lFoot'][i] + st['rFoot'][i]) / 2 for i in range(3)]
        z0, up0 = st['basePose'][2], z_axis(st['basePose'])

        def walk(v):                                            # world -> walking frame
            return [-(v[1] - g0[1]), v[0] - g0[0], v[2] - g0[2]]

        seq = [(qq, s, ss) for qq, s, ss in zip(q, stance, single)] + [(q[-1], None, 0)] * 200
        for t, (qq, s, ss) in enumerate(seq):
            st = asti.step(q_left=qq[:6], q_right=qq[6:])
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(up0, z_axis(st['basePose'])))))))
            cop = walk(st['cop'])[:2] if st['cop'] else [math.nan, math.nan]
            rows.append([t * DT, *cop, *walk(st['lFoot'])[:2], *walk(st['rFoot'])[:2],
                         -1 if s is None else s, ss, tilt])
            if st['basePose'][2] < 0.6 * z0:
                fell = t * DT
                break
    finally:
        asti.stop()

    L = np.array(rows)
    cx = p['foot_center_rel_tip_left'][0]
    hl, hw = p['foot_length_x'] / 2, p['foot_width_y'] / 2
    walking = L[:, 7] >= 0
    sup = walking & (L[:, 8] == 1) & ~np.isnan(L[:, 1])
    sx = np.where(L[:, 7] == 0, L[:, 3], L[:, 5]) + cx
    sy = np.where(L[:, 7] == 0, L[:, 4], L[:, 6])
    in_stance = (np.abs(L[:, 1] - sx) <= hl) & (np.abs(L[:, 2] - sy) <= hw)
    fx = np.stack([L[:, 3], L[:, 5]]) + cx
    fy = np.stack([L[:, 4], L[:, 6]])
    have = ~np.isnan(L[:, 1])
    in_box = ((L[:, 1] >= fx.min(0) - hl) & (L[:, 1] <= fx.max(0) + hl) &
              (L[:, 2] >= fy.min(0) - hw) & (L[:, 2] <= fy.max(0) + hw))
    travel = (L[-1, 3] + L[-1, 5]) / 2
    res = {'name': name, 'packets': len(q), 'fell': fell, 'seconds': L[-1, 0],
           'travel_m': travel, 'max_tilt_deg': float(L[:, 9].max()),
           'zmp_in_stance_pct': 100 * float(in_stance[sup].mean()) if sup.any() else math.nan,
           'zmp_in_box_pct': 100 * float(in_box[have].mean()) if have.any() else math.nan}
    np.savez(os.path.join(HERE, f'sim_{name}_log.npz'), log=L, columns=np.array(
        ['t', 'zmp_x', 'zmp_y', 'lf_x', 'lf_y', 'rf_x', 'rf_y', 'stance', 'single', 'tilt_deg']))
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--only', choices=['hgc', 'reference'])
    ap.add_argument('--hgc-dir', default=HGC, help='folder with joints.txt and traj.txt from an hgc_top run')
    ap.add_argument('--ref-steps', type=int, default=12)
    ap.add_argument('--step-len', type=float, default=0.05, help='reference step length (m); HGC uses 0.05')
    ap.add_argument('--port', type=int, default=23000)
    ap.add_argument('--load-model', action='store_true')
    args = ap.parse_args()

    with open(os.path.join(HERE, 'asti_params.json')) as fh:
        p = json.load(fh)
    runs = []
    if args.only != 'reference':
        runs.append(('hgc',) + hgc_walk(args.hgc_dir))
    if args.only != 'hgc':
        runs.append(('reference',) + reference_walk(p, args.ref_steps, args.step_len))

    asti = Asti(port=args.port, load_model=args.load_model)
    results = [play(asti, name, q, s, ss, p) for name, q, s, ss in runs]

    print(f'{"run":10s} {"packets":>7s} {"result":>14s} {"travel":>8s} {"max tilt":>9s} '
          f'{"ZMP in stance foot":>19s} {"ZMP in foot box":>16s}')
    for r in results:
        res = 'stood' if r['fell'] is None else f'fell at {r["fell"]:.2f}s'
        print(f'{r["name"]:10s} {r["packets"]:7d} {res:>14s} {r["travel_m"]:7.3f}m {r["max_tilt_deg"]:8.1f}° '
              f'{r["zmp_in_stance_pct"]:18.0f}% {r["zmp_in_box_pct"]:15.0f}%')
    print('logs: ' + ', '.join(f'sim_{r["name"]}_log.npz' for r in results))


if __name__ == '__main__':
    main()
