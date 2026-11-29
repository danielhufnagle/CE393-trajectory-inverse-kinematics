"""Generate a neural-IK training set for Asti from CoppeliaSim's ideal IK (simIK).

Like the paper (Sec. IV-C), labels come from an ideal IK model; inputs are the
CoM position relative to the stance foot, outputs are that leg's joint angles.

    python gen_ik_dataset.py --n 20000 --port 23000 --out asti_ik.npz

Columns (robot frame: X forward, Y left, Z up, metres / radians):
    com_rel_foot[3]   whole-body CoM minus foot position   <- NN input (paper's x, y, z)
    pelvis_rel_foot[3] pelvis origin minus foot position    <- alternative input
    com_rel_pelvis[3]
    q[6]              hipYaw, hipRoll, hipPitch, knee, ankleRoll, anklePitch  <- NN output
    side              0 = left leg, 1 = right leg
"""
import argparse
import numpy as np
from asti_sim import Asti, JOINT_NAMES


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--n', type=int, default=20000, help='samples per leg')
    ap.add_argument('--port', type=int, default=23000)
    ap.add_argument('--load-model', action='store_true', help='load Asti.ttm into the open scene first')
    ap.add_argument('--out', default='asti_ik.npz')
    # Foot offset box around the nominal stance (X fwd, Y left, Z up), metres
    ap.add_argument('--lo', type=float, nargs=3, default=[-0.12, -0.06, -0.02])
    ap.add_argument('--hi', type=float, nargs=3, default=[0.12, 0.06, 0.10])
    args = ap.parse_args()

    asti = Asti(port=args.port, load_model=args.load_model)
    rows = []
    for side_i, side in enumerate(['left', 'right']):
        # mirror the lateral range for the right leg
        lo, hi = list(args.lo), list(args.hi)
        if side == 'right':
            lo[1], hi[1] = -args.hi[1], -args.lo[1]
        chunk, done = 1000, 0
        while done < args.n:
            k = min(chunk, args.n - done)
            d = asti.sample_dataset(side, k, lo, hi, seed=1 + side_i * 100000 + done)
            foot, com, q = np.array(d['foot']), np.array(d['com']), np.array(d['q'])
            rows.append(np.hstack([com - foot, -foot, com, q, np.full((len(q), 1), side_i)]))
            done += k
            print(f'{side}: {done}/{args.n} (IK failures so far in chunk: {d["fails"]})')

    data = np.vstack(rows)
    cols = (['comf_x', 'comf_y', 'comf_z', 'pelf_x', 'pelf_y', 'pelf_z', 'comp_x', 'comp_y', 'comp_z']
            + JOINT_NAMES + ['side'])
    np.savez(args.out, data=data, columns=np.array(cols), info=np.array(repr(asti.info)))
    np.savetxt(args.out.replace('.npz', '.csv'), data, delimiter=',', header=','.join(cols), comments='')
    print(f'wrote {len(data)} rows to {args.out} (+ .csv)')
    print('input range  (com_rel_foot):', data[:, 0:3].min(0).round(3), data[:, 0:3].max(0).round(3))
    print('output range (q):           ', data[:, 9:15].min(0).round(3), data[:, 9:15].max(0).round(3))


if __name__ == '__main__':
    main()
