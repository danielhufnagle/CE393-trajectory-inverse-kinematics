"""Bit-exact golden model of the ZMP gait scheduler (zgs_top, rev B).

The RTL in rtl/zgs_*.v must produce exactly the packets this model produces, in the same order.
Everything here is integer arithmetic on the values the hardware registers hold.

Gait, per step k (stance foot: left on even k, right on odd k; s = +1 left, -1 right):
  u      phase through the step, 16-bit accumulator, ROM index = top 8 bits
  sigma  swing phase, runs only inside the single-support window [DS_TICKS, N_TICKS - DS_TICKS)
  com_x  = x_k + L_k * ease(u)                 ease(u) = (1 - cos pi u) / 2
  com_y  = s * A_k * sin(u)                    A_k = A * ramp_k, ramp 0 -> 1 at start, 1 -> 0 in DRAIN
  com_z  = ZC
  swing  = start + (target - start) * ease(sigma), lift H_k * sin(sigma), H_k = H * ramp_k
  target = x_k + L_k + L_k+1 / 2               (stance foot sits mid-way along the CoM's travel)
  zmp_y  = com_y + K * com_y                   cart-table ZMP, K = (pi/T)^2 z_c / g
  zmp_x  = com_x - (K * L_k / 2) * cos(pi u)

Shared multiplier schedule (17 x 17 signed):
  per sample  M1 L_k*ease(u)  M2 A_k*sin(u)  M3 dx*ease(sigma)  M4 H*sin(sigma)  M5 K*com_y  M6 KL_k*cos
  per step    P1 A*ramp_k -> A_k   P2 K*L_k -> KL_k (= K*L_k/2)   P3 H*ramp_k -> H_k

The sway and the foot lift ramp together, so a zero-sway step (start or end of a walk) keeps both feet
on the ground. The ZMP monitor checks the stance foot only while the swing foot is lifted (H_k > 0).

Packet x coordinates are relative to x_k (the CoM x at the start of the current step), so the walk is
not limited by the 16-bit Q3.12 range. The IK only uses differences, so this changes none of its outputs.
"""
import math

G = 9.81

FRAC = 12            # positions: signed Q3.12 metres (LSB = 0.244 mm), 16 bits
ROM_BITS = 8         # 256-entry ROMs
ROM_FRAC = 12        # ROM values: unsigned Q0.12 (1.0 saturates to 4095)
PHASE_BITS = 16
PHASE_MASK = (1 << PHASE_BITS) - 1
RAMP_ONE = 1 << 12   # ramp is unsigned Q1.12, 0 ... 4096
FIFO_DEPTH = 16

IDLE, RUN, DRAIN, FAULT = 0, 1, 2, 3
STATE_NAMES = ['IDLE', 'RUN', 'DRAIN', 'FAULT']

# sticky flag bits (FLAGS register and the irq mask use the same positions)
F_UNDERRUN, F_OVERFLOW, F_ZMP_WARN, F_ZMP_FAULT, F_OVERRUN, F_RUN_DONE = 0, 1, 2, 3, 4, 5

# banked parameters in register order (offset = 0x40 + 4 * index)
PARAMS = ['N_TICKS', 'PHASE_INC', 'SWING_INC', 'DS_TICKS', 'SWAY_A', 'LIFT_H', 'ZC', 'HALF_W',
          'RAMP_INC', 'K_ZMP', 'ZMP_XC', 'ZMP_WARN_X', 'ZMP_WARN_Y', 'ZMP_FAULT_X', 'ZMP_FAULT_Y',
          'FAULT_EN']


def q(x, frac=FRAC):
    """float -> fixed point, round to nearest"""
    return int(round(x * (1 << frac)))


def f(v, frac=FRAC):
    return v / (1 << frac)


def sat16(v):
    return max(-32768, min(32767, v))


def make_roms():
    n = 1 << ROM_BITS
    top = (1 << ROM_FRAC) - 1
    sin_rom = [min(top, q(math.sin(math.pi * i / n), ROM_FRAC)) for i in range(n)]
    ease_rom = [min(top, q((1 - math.cos(math.pi * i / n)) / 2, ROM_FRAC)) for i in range(n)]
    return sin_rom, ease_rom


SIN_ROM, EASE_ROM = make_roms()


def mul(a, b, shift=12):
    """the shared 17 x 17 signed multiplier followed by an arithmetic right shift (floor)"""
    assert -(1 << 16) <= a < (1 << 16) and -(1 << 16) <= b < (1 << 16), f'operand out of 17 bits: {a}, {b}'
    return (a * b) >> shift


def default_params(p, T=0.5, dt=0.005, sway=None, lift=0.04, double_support=0.15, ramp_steps=3,
                   warn_margin=0.0, fault_margin=0.02):
    """Register values for Asti from the measured parameters (asti_params.json)."""
    n = round(T / dt)
    ds = round(double_support * n)
    w = math.pi / T
    k_zmp = w * w * p['com_height_zc'] / G
    if sway is None:                         # put the ZMP on the foot centre at mid-step
        sway = (p['foot_spacing_y'] / 2) / (1 + k_zmp)
    half_len, half_wid = p['foot_length_x'] / 2, p['foot_width_y'] / 2
    return {
        'N_TICKS': n,
        'PHASE_INC': round((1 << PHASE_BITS) / n),
        'SWING_INC': round((1 << PHASE_BITS) / (n - 2 * ds)),
        'DS_TICKS': ds,
        'SWAY_A': q(sway),
        'LIFT_H': q(lift),
        'ZC': q(p['com_height_zc']),
        'HALF_W': q(p['foot_spacing_y'] / 2),
        'RAMP_INC': round(RAMP_ONE / ramp_steps),
        'K_ZMP': q(k_zmp),
        'ZMP_XC': q(p['foot_center_rel_tip_left'][0]),
        'ZMP_WARN_X': q(half_len + warn_margin), 'ZMP_WARN_Y': q(half_wid + warn_margin),
        'ZMP_FAULT_X': q(half_len + fault_margin), 'ZMP_FAULT_Y': q(half_wid + fault_margin),
        'FAULT_EN': 1,
    }


class ZgsModel:
    """Packet-level model of zgs_top. Call push/commit/start/stop/abort like software would over
    APB, and sample() once per sample period while state is RUN or DRAIN."""

    def __init__(self, params):
        self.shadow = dict(params)
        self.active = dict(params)
        self.commit_pending = False
        self.fifo = []
        self.state = IDLE
        self.flags = 0
        self.sample_count = 0
        self.step_count = 0
        self._clear_run()

    def _clear_run(self):
        self.k = 0
        self.t = 0
        self.phase = 0
        self.sphase = 0
        self.x_k = 0
        self.foot_l = 0
        self.foot_r = 0
        self.cur = 0
        self.nxt = 0
        self.ramp = 0
        self.amp = 0
        self.kl = 0
        self.hk = 0

    # ---- software commands ----
    def write_param(self, name, value):
        self.shadow[name] = value

    def push(self, length):
        if len(self.fifo) >= FIFO_DEPTH:
            self.flags |= 1 << F_OVERFLOW
        else:
            self.fifo.append(length)

    def commit(self):
        if self.state == IDLE:
            self.active = dict(self.shadow)
        else:
            self.commit_pending = True

    def start(self):
        if self.state != IDLE:
            return
        self._clear_run()
        self.state = RUN
        self.cur = self._pop()
        self.nxt = self._pop()
        self._step_setup()

    def stop(self):
        if self.state == RUN:
            self.state = DRAIN

    def abort(self):
        self.state = IDLE
        self.fifo.clear()

    # ---- engine ----
    def _pop(self):
        if self.state == DRAIN:
            return 0
        if not self.fifo:
            self.flags |= 1 << F_UNDERRUN
            self.state = DRAIN
            return 0
        return self.fifo.pop(0)

    def _step_setup(self):
        a = self.active
        if self.state == DRAIN:
            self.ramp = max(self.ramp - a['RAMP_INC'], 0)
        else:
            self.ramp = min(self.ramp + a['RAMP_INC'], RAMP_ONE)
        self.amp = mul(a['SWAY_A'], self.ramp, 12)        # P1
        self.kl = mul(a['K_ZMP'], self.cur, 13)            # P2: K * L_k / 2
        self.hk = mul(a['LIFT_H'], self.ramp, 12)          # P3

    def sample(self):
        """One sample. Returns the packet plus model-only extras (absolute x, ZMP)."""
        assert self.state in (RUN, DRAIN)
        a = self.active
        n, ds = a['N_TICKS'], a['DS_TICKS']
        iu, isg = self.phase >> 8, self.sphase >> 8
        left = (self.k & 1) == 0
        s = 1 if left else -1

        com_x = self.x_k + mul(self.cur, EASE_ROM[iu])                     # M1
        m2 = mul(self.amp, SIN_ROM[iu])                                    # M2
        com_y = m2 if left else -m2
        stance_x = self.foot_l if left else self.foot_r
        start_x = self.foot_r if left else self.foot_l
        target_x = self.x_k + self.cur + (self.nxt >> 1)
        in_swing = ds <= self.t < n - ds
        m3 = mul(target_x - start_x, EASE_ROM[isg])                        # M3
        m4 = mul(self.hk, SIN_ROM[isg])                                    # M4
        if in_swing:
            sw_x, sw_z = start_x + m3, m4
        elif self.t >= n - ds:
            sw_x, sw_z = target_x, 0
        else:
            sw_x, sw_z = start_x, 0
        zmp_y = com_y + mul(a['K_ZMP'], com_y)                             # M5
        cosq = RAMP_ONE - 2 * EASE_ROM[iu]                                 # cos(pi u), Q0.12
        zmp_x = com_x - mul(self.kl, cosq)                                 # M6

        warn = fault = False
        if in_swing and self.hk > 0:
            dx = abs(zmp_x - (stance_x + a['ZMP_XC']))
            dy = abs(zmp_y - s * a['HALF_W'])
            warn = dx > a['ZMP_WARN_X'] or dy > a['ZMP_WARN_Y']
            fault = dx > a['ZMP_FAULT_X'] or dy > a['ZMP_FAULT_Y']

        boundary = self.t + 1 == n
        terminate = boundary and self.state == DRAIN and self.ramp == 0 and self.nxt == 0
        lf_x = stance_x if left else sw_x
        rf_x = sw_x if left else stance_x
        lf_z = 0 if left else sw_z
        rf_z = sw_z if left else 0
        pkt = {
            'com': (sat16(com_x - self.x_k), sat16(com_y), a['ZC']),
            'lf': (sat16(lf_x - self.x_k), a['HALF_W'], sat16(lf_z)),
            'rf': (sat16(rf_x - self.x_k), -a['HALF_W'], sat16(rf_z)),
            'k': self.k & 0xFFFF,
            'stance': 0 if left else 1,
            'step_start': int(self.t == 0),
            'run_end': int(terminate),
            'drain': int(self.state == DRAIN),
            'zmp_warn': int(warn),
            # model-only (not in the packet): absolute positions and the predicted ZMP
            'x_k': self.x_k, 'zmp': (zmp_x, zmp_y), 'single': int(in_swing and self.hk > 0),
        }

        if warn:
            self.flags |= 1 << F_ZMP_WARN
        if fault:
            self.flags |= 1 << F_ZMP_FAULT
        self.sample_count += 1
        # ---- state update ----
        self.t += 1
        self.phase = (self.phase + a['PHASE_INC']) & PHASE_MASK
        if in_swing:
            self.sphase = min(self.sphase + a['SWING_INC'], PHASE_MASK)
        if boundary:
            if left:
                self.foot_r = target_x
            else:
                self.foot_l = target_x
            self.x_k += self.cur
            self.k += 1
            self.t = 0
            self.phase = 0
            self.sphase = 0
            self.step_count += 1
            if terminate:
                self.state = IDLE
                self.flags |= 1 << F_RUN_DONE
            else:
                self.cur = self.nxt
                self.nxt = self._pop()
                if self.commit_pending:
                    self.active = dict(self.shadow)
                    self.commit_pending = False
                self._step_setup()
        if fault and a['FAULT_EN'] and self.state != IDLE:
            self.state = FAULT
        return pkt


def user_bits(pkt):
    """traj_user[23:0]"""
    return (pkt['k'] | pkt['stance'] << 16 | pkt['step_start'] << 17 | pkt['run_end'] << 18
            | pkt['drain'] << 19 | pkt['zmp_warn'] << 20)
