"""Play the bit-exact chip model (chip_model.py, the same model the RTL is checked against) into the
simulated Asti, and compare the measured ZMP (contact centre of pressure) with the chip's predicted ZMP.

    python sim_scheduler.py --ik chip      # joint angles from the chip's 8-bit network
    python sim_scheduler.py --ik ideal     # same offsets, solved by CoppeliaSim's exact IK instead

With --ik chip it also reports how far the network's angles are from the exact IK on the same input.
"""
import argparse
import json
import math
import numpy as np
from asti_sim import Asti
from chip_model import normal_scenario, run_scenario, load_layers
from zmp_scheduler import f
from train_nn_ik import OUT_FRAC


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--params', default='asti_params.json')
    ap.add_argument('--weights', default='nn_ik_weights.npz')
    ap.add_argument('--steps', type=int, default=16)
    ap.add_argument('--step-len', type=float, default=0.05)
    ap.add_argument('--ik', choices=['chip', 'ideal'], default='chip')
    ap.add_argument('--port', type=int, default=23000)
    ap.add_argument('--load-model', action='store_true')
    ap.add_argument('--level', type=float, default=0.0, help='experimental sole-levelling stabilizer gain (0 = off)')
    ap.add_argument('--log', default='asti_scheduler_log.npz')
    args = ap.parse_args()

    with open(args.params) as fh:
        p = json.load(fh)
    dt = 0.005
    sc = normal_scenario(p, args.steps, args.step_len)
    _, _, out = run_scenario(sc, load_layers(args.weights))
    g = sc['ik']['geom']
    nom = {'l': [g['NOML_X'], g['NOML_Y'], g['NOML_Z']], 'r': [g['NOMR_X'], g['NOMR_Y'], g['NOMR_Z']]}

    asti = Asti(port=args.port, load_model=args.load_model)
    asti.start(dt=dt)
    log, q_err = [], []
    try:
        st = None
        for _ in range(200):                          # 1 s to settle in the nominal stance
            st = asti.step()
        g0 = [(st['lFoot'][i] + st['rFoot'][i]) / 2 for i in range(3)]

        def to_walk(v):                               # world -> walking frame (X fwd, Y left)
            return [-(v[1] - g0[1]), v[0] - g0[0], v[2] - g0[2]]

        z_base0 = st['basePose'][2]
        for t, o in enumerate(out):
            com = [f(o['x_k'] + o['com'][0]), f(o['com'][1])]
            d_l = [f(o['lf'][i] - o['pelvis'][i] - nom['l'][i]) for i in range(3)]
            d_r = [f(o['rf'][i] - o['pelvis'][i] - nom['r'][i]) for i in range(3)]
            if args.ik == 'chip':
                ql = [v / 2 ** OUT_FRAC for v in o['q'][:6]]
                qr = [v / 2 ** OUT_FRAC for v in o['q'][6:]]
                ideal = asti.solve_legs(d_l, d_r)
                if ideal['left'] and ideal['right']:
                    q_err.append(np.subtract(ql + qr, ideal['left'] + ideal['right']))
                st = asti.step(q_left=ql, q_right=qr)
            else:
                st = asti.step(d_left=d_l, d_right=d_r, level=args.level)
            cop = to_walk(st['cop']) if st['cop'] else [math.nan] * 3
            log.append([t * dt, *com, *to_walk(st['com'])[:2], f(o['zmp'][0]), f(o['zmp'][1]), *cop[:2],
                        o['stance'], *to_walk(st['lFoot'])[:2], *to_walk(st['rFoot'])[:2], o['single']])
            if st['basePose'][2] < 0.6 * z_base0:
                print(f'fell at t={t*dt:.2f}s')
                break
    finally:
        asti.stop()

    if q_err:
        e = np.degrees(np.array(q_err))
        print(f'chip network vs exact IK on the same inputs: RMS {np.sqrt(np.mean(e**2)):.2f} deg, '
              f'max {np.abs(e).max():.2f} deg')

    Lg = np.array(log)
    cols = ['t', 'com_cmd_x', 'com_cmd_y', 'com_meas_x', 'com_meas_y', 'zmp_pred_x', 'zmp_pred_y',
            'zmp_meas_x', 'zmp_meas_y', 'stance', 'lf_x', 'lf_y', 'rf_x', 'rf_y', 'single']
    np.savez(args.log, log=Lg, columns=np.array(cols))

    # how well does the real robot follow the plan?
    ok = (Lg[:, 14] == 1) & ~np.isnan(Lg[:, 7])
    stance_x = np.where(Lg[:, 9] == 0, Lg[:, 10], Lg[:, 12]) + p['foot_center_rel_tip_left'][0]
    stance_y = np.where(Lg[:, 9] == 0, Lg[:, 11], Lg[:, 13])
    inside = ((np.abs(Lg[:, 7] - stance_x) <= p['foot_length_x'] / 2) &
              (np.abs(Lg[:, 8] - stance_y) <= p['foot_width_y'] / 2))
    rms = lambda a: float(np.sqrt(np.nanmean(a ** 2)))
    print(f'simulated {Lg[-1,0]:.1f}s, CoM moved {Lg[-1,3]:.3f} m forward (planned {Lg[-1,1]:.3f} m)')
    print(f'CoM tracking RMS error: x {rms(Lg[:,3]-Lg[:,1])*1000:.1f} mm, y {rms(Lg[:,4]-Lg[:,2])*1000:.1f} mm')
    print(f'lateral ZMP, measured vs predicted (single support): RMS diff '
          f'{rms(Lg[ok,8]-Lg[ok,6])*1000:.1f} mm, correlation {np.corrcoef(Lg[ok,8], Lg[ok,6])[0,1]:.2f}')
    print(f'measured ZMP inside the stance foot during single support: {inside[ok].mean()*100:.0f}% of ticks')
    print('log saved to', args.log)


if __name__ == '__main__':
    main()
