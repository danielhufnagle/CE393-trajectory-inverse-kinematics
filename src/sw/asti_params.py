"""Measure the numbers a ZMP gait scheduler needs from the Asti model in CoppeliaSim.

    python asti_params.py            # writes asti_params.json

All lengths in metres, robot frame (X forward, Y left, Z up).
"""
import argparse
import json
import math
from asti_sim import Asti, base_to_robot, robot_to_base

G = 9.81


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=23000)
    ap.add_argument('--load-model', action='store_true')
    ap.add_argument('--out', default='asti_params.json')
    args = ap.parse_args()

    asti = Asti(port=args.port, load_model=args.load_model)
    sim = asti.sim
    base = asti.base

    # Leg geometry: joint origins along the left leg, relative to the pelvis
    legs = asti.call('getLegJoints')
    pj = [base_to_robot(sim.getObjectPosition(h, base)) for h in legs['left']]
    tip_l = asti.nominal_foot('left')
    tip_r = asti.nominal_foot('right')
    thigh = math.dist(pj[2], pj[3])            # hip pitch -> knee
    shank = math.dist(pj[3], pj[5])            # knee -> ankle pitch
    ankle_h = math.dist(pj[5], tip_l)          # ankle -> sole reference (foot tip dummy)

    # Foot sole size from the respondable foot shape's bounding box
    foot = legs['leftFoot']
    size, _ = sim.getShapeBB(foot)
    dims = sorted(size, reverse=True)
    foot_len, foot_wid = dims[0], dims[1]
    foot_center = base_to_robot(sim.getObjectPosition(foot, base))

    # How far the whole-body CoM moves when the pelvis moves (feet fixed). The legs stay
    # behind, so this gain is < 1; the scheduler plans the CoM, the driver divides by it.
    def com_shift(shift):
        d = [-s for s in shift]  # feet move opposite to the pelvis
        c = asti.call('comForFootOffsets', robot_to_base(d), robot_to_base(d))
        return base_to_robot(c)
    c0 = com_shift([0, 0, 0])
    eps = 0.02
    # com_shift is relative to the moved pelvis, so add the pelvis motion itself back in
    com_gain = [1 + (com_shift([eps if i == k else 0 for i in range(3)])[k] - c0[k]) / eps for k in range(3)]

    # Let the robot settle on the ground, then measure CoM height and contact centre
    asti.start()
    for _ in range(400):                       # 2 s at 5 ms
        st = asti.step()
    asti.stop()
    base_pose = st['basePose']
    com_w = st['com']
    ground_z = (st['lFoot'][2] + st['rFoot'][2]) / 2
    z_c = com_w[2] - ground_z
    com_rel_pelvis = asti.call('centerOfMass', base)

    p = {
        'mass_kg': asti.info['totalMass'],
        'com_height_zc': z_c,
        'omega0_rad_s': math.sqrt(G / z_c),
        'com_rel_pelvis': base_to_robot(com_rel_pelvis),
        'pelvis_height': base_pose[2] - ground_z,
        'com_per_pelvis_shift_xyz': com_gain,
        'foot_spacing_y': tip_l[1] - tip_r[1],
        'foot_tip_rel_pelvis': {'left': tip_l, 'right': tip_r},
        'foot_length_x': foot_len,
        'foot_width_y': foot_wid,
        'foot_center_rel_tip_left': [a - b for a, b in zip(foot_center, tip_l)],
        'thigh_length': thigh,
        'shank_length': shank,
        'ankle_height': ankle_h,
        'hip_joint_rel_pelvis_left': pj[2],
        'nominal_q': asti.info['nominal']['left'],
        'joint_max_torque_Nm': [sim.getJointTargetForce(h) for h in legs['left']],
    }
    with open(args.out, 'w') as f:
        json.dump(p, f, indent=2)
    for k, v in p.items():
        print(f'{k:28s} {v}')


if __name__ == '__main__':
    main()
