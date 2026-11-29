"""Make CoppeliaSim's Asti humanoid externally controllable over the ZMQ Remote API.

Asti (models/robots/mobile/Asti.ttm) ships with a child script that replays a recorded
foot trajectory through simIK. This module removes that script, injects asti_helper.lua
(IK, CoM, ZMP, logging helpers) and runs the simulation in stepping mode so that your own
gait scheduler / neural IK decides every joint target.

    pip install coppeliasim-zmqremoteapi-client numpy
"""
import os
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ASTI_MODEL = '/Applications/coppeliaSim.app/Contents/Resources/models/robots/mobile/Asti.ttm'
HELPER = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'asti_helper.lua')
JOINT_NAMES = ['hipYaw', 'hipRoll', 'hipPitch', 'knee', 'ankleRoll', 'anklePitch']

# The Asti base frame is upside down: x = left, y = forward, z = down (the robot faces world -y).
# Everything public here uses a "robot frame" attached to the pelvis: X forward, Y left, Z up.
def base_to_robot(v):
    return [v[1], v[0], -v[2]]


def robot_to_base(v):
    return [v[1], v[0], -v[2]]


class Asti:
    def __init__(self, port=23000, load_model=False, model_path=ASTI_MODEL):
        self.client = RemoteAPIClient(port=port)
        self.sim = self.client.require('sim')
        sim = self.sim
        if sim.getSimulationState() != sim.simulation_stopped:
            sim.stopSimulation()
            while sim.getSimulationState() != sim.simulation_stopped:
                pass
        if load_model:
            sim.loadModel(model_path)
        self.base = sim.getObject('/Asti')

        # Remove the built-in walking script (only in the open scene; save it if you want to keep that)
        old = sim.getScript(sim.scripttype_simulation, self.base)
        if old != -1:
            sim.removeObjects([old])
        for h in sim.getObjectsInTree(self.base, sim.sceneobject_script, 1):
            if sim.getObjectAlias(h) == 'asti_controller':
                sim.removeObjects([h])

        with open(HELPER) as f:
            code = f.read()
        self.script = sim.createScript(sim.scripttype_customization, code)
        sim.setObjectAlias(self.script, 'asti_controller')
        sim.setObjectParent(self.script, self.base, False)
        sim.initScript(self.script)
        self.info = self.call('getInfo')

    def call(self, func, *args):
        return self.sim.callScriptFunction(func, self.script, *args)

    # --- kinematic (simulation stopped) ---
    def nominal_foot(self, side):
        """Nominal foot position relative to the pelvis, robot frame."""
        return base_to_robot(self.info['nominalFoot'][side][:3])

    def solve_legs(self, d_left, d_right):
        """Ideal IK: foot offsets [X,Y,Z] (m) from the nominal stance, relative to the pelvis,
        robot frame. Feet stay flat. Returns {'left': q[6] or False, 'right': ...}."""
        return self.call('solveLegsOffsets', robot_to_base(d_left), robot_to_base(d_right))

    def sample_dataset(self, side, n, lo, hi, seed=1):
        """Sample n foot offsets uniformly in box [lo, hi] (robot frame, relative to nominal stance),
        solve ideal IK, and return robot-frame foot positions, joint angles and whole-body CoM
        (all relative to the pelvis)."""
        lo_b, hi_b = robot_to_base(lo), robot_to_base(hi)
        lo_b, hi_b = [min(a, b) for a, b in zip(lo_b, hi_b)], [max(a, b) for a, b in zip(lo_b, hi_b)]
        d = self.call('sampleDataset', side, n, lo_b, hi_b, seed)
        return {'foot': [base_to_robot(v) for v in d['foot']], 'q': d['q'],
                'com': [base_to_robot(v) for v in d['com']], 'fails': d['fails']}

    # --- dynamic simulation, one step at a time ---
    def start(self, dt=0.005, engine=None):
        """The scene default is a 50 ms step, too coarse for balancing; 5 ms works.
        engine: e.g. sim.physics_mujoco, sim.physics_bullet, sim.physics_ode (None = keep scene's)."""
        sim = self.sim
        sim.setFloatParam(sim.floatparam_simulation_time_step, dt)
        if engine is not None:
            sim.setInt32Param(sim.intparam_dynamic_engine, engine)
        sim.setStepping(True)
        sim.startSimulation()
        # hold the nominal (bent-knee) stance until the controller sends something else
        self.call('setLegTargets', self.info['nominal']['left'], self.info['nominal']['right'])

    def step(self, q_left=None, q_right=None, d_left=None, d_right=None, level=0.0):
        """Command the legs either with joint targets q_* (rad, order = JOINT_NAMES; e.g. your
        neural IK output) or with foot offsets d_* (robot frame, solved by the ideal IK), advance
        one physics step and return the state: time, joint angles, world CoM, measured ZMP/CoP
        (world, False when airborne), base & foot poses.
        level (0..1): with d_*, tilt the feet against the measured body tilt to keep soles flat."""
        if q_left is not None:
            self.call('setLegTargets', list(q_left), list(q_right))
        elif d_left is not None and level:
            self.call('setFootOffsetsLevel', robot_to_base(d_left), robot_to_base(d_right), level)
        elif d_left is not None:
            self.call('setFootOffsets', robot_to_base(d_left), robot_to_base(d_right))
        self.sim.step()
        return self.call('stepData')

    def stop(self):
        sim = self.sim
        sim.stopSimulation()
        while sim.getSimulationState() != sim.simulation_stopped:
            pass
        sim.setStepping(False)
