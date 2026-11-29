"""Sinusoidal ZMP-style gait for Asti (the paper's sine CoM trajectory, Sec. IV-A), streamed
step by step into CoppeliaSim. Logs CoM, measured ZMP (contact CoP) and joint angles.

    python gait_demo.py --mode sway            # weight shift only
    python gait_demo.py --mode step            # stepping in place
    python gait_demo.py --mode walk --stride 0.08

Swap the ideal IK for your neural IK by computing q_left/q_right yourself and calling
asti.step(q_left=..., q_right=...).
"""
import argparse
import math
import numpy as np
from asti_sim import Asti


def gait(t, T, sway, lift, stride, ramp):
    """Foot offsets (robot frame, relative to nominal stance under the pelvis) at time t.
    phase phi: right foot swings for sin(phi) > 0, left foot for sin(phi) < 0."""
    a = min(1.0, t / ramp) if ramp > 0 else 1.0       # fade in
    phi = math.pi * t / T
    s = math.sin(phi)
    y = -a * sway * s                                  # pelvis sways toward stance foot
    def foot(sign):                                    # sign=+1 right swing on s>0
        u = sign * s
        z = a * lift * max(0.0, (u - 0.35) / 0.65)     # lift only around mid-swing
        x = -sign * a * stride / 4 * math.cos(phi)     # swing forward, stance slides back
        return [x, y, z]
    return foot(-1), foot(+1)                          # left, right


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=['sway', 'step', 'walk'], default='sway')
    ap.add_argument('--port', type=int, default=23000)
    ap.add_argument('--load-model', action='store_true')
    ap.add_argument('--T', type=float, default=0.5, help='single step duration (s)')
    ap.add_argument('--sway', type=float, default=0.03, help='lateral CoM amplitude (m)')
    ap.add_argument('--lift', type=float, default=0.04)
    ap.add_argument('--stride', type=float, default=0.08)
    ap.add_argument('--duration', type=float, default=10.0)
    ap.add_argument('--dt', type=float, default=0.005)
    ap.add_argument('--log', default='asti_gait_log.npz')
    args = ap.parse_args()
    lift = 0.0 if args.mode == 'sway' else args.lift
    stride = args.stride if args.mode == 'walk' else 0.0

    asti = Asti(port=args.port, load_model=args.load_model)
    asti.start(dt=args.dt)
    log = []
    try:
        st = asti.step()
        p0 = st['basePose'][:3]
        t, settle = 0.0, 1.0
        while t < args.duration + settle:
            tg = max(0.0, t - settle)
            dl, dr = gait(tg, args.T, args.sway, lift, stride, ramp=2 * args.T)
            st = asti.step(d_left=dl, d_right=dr)
            t = st['t']
            cop = st['cop'] or [math.nan] * 3
            log.append([t, *st['com'], *cop, *st['basePose'], *st['q']['left'], *st['q']['right']])
            if st['basePose'][2] < 0.5 * p0[2]:
                print(f'fell at t={t:.2f}s')
                break
    finally:
        asti.stop()

    L = np.array(log)
    np.savez(args.log, log=L, columns=np.array(
        ['t', 'com_x', 'com_y', 'com_z', 'zmp_x', 'zmp_y', 'zmp_z', 'base_x', 'base_y', 'base_z',
         'base_qx', 'base_qy', 'base_qz', 'base_qw'] + [f'L{i}' for i in range(6)] + [f'R{i}' for i in range(6)]))
    end = L[-1]
    print(f'simulated {end[0]:.2f}s, base height {p0[2]:.3f} -> {end[9]:.3f} m, '
          f'moved {math.dist(p0[:2], end[7:9]):.3f} m in the ground plane')
    print(f'CoM range x [{L[:,1].min():.3f},{L[:,1].max():.3f}] y [{L[:,2].min():.3f},{L[:,2].max():.3f}]; '
          f'ZMP range x [{np.nanmin(L[:,4]):.3f},{np.nanmax(L[:,4]):.3f}] y [{np.nanmin(L[:,5]):.3f},{np.nanmax(L[:,5]):.3f}]')
    print('log saved to', args.log)


if __name__ == '__main__':
    main()
