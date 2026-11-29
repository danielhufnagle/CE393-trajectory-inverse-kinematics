"""Train the neural IK for Asti, quantize it to 8 bits and retrain the output layer (paper Sec. IV-C).

    python train_nn_ik.py                      # reads asti_ik.npz, writes nn_ik_weights.npz + .hex files

Network (one leg; the right leg reuses it mirrored):
    input  d = foot position relative to the pelvis minus the nominal stance offset (X fwd, Y left, Z up)
    3 -> H -> H -> 6, ReLU, outputs hipYaw, hipRoll, hipPitch, knee, ankleRoll, anklePitch (rad)

Fixed point (what the chip computes, see nn_forward_int):
    x8   = sat_s8(d_Q3.12 >> 2)                        int8, LSB 2^-10 m (~1 mm), range +-0.125 m
    h1   = sat_u8(relu(W1 x8 + b1) >> s1)               int8 weights, int32 accumulators, uint8 activations,
                                                        s1 = one shift amount per neuron
    h2   = sat_u8(relu(W2 h1 + b2) >> s2)
    q    = sat_s16((W3 h2 + b3) >> s3)                   int16, LSB 2^-10 rad (Q5.10)
"""
import argparse
import json
import numpy as np

IN_FRAC = 10      # x8 LSB = 2^-10 m
OUT_FRAC = 10     # joint angle LSB = 2^-10 rad
U_SCALE = 8.0     # float net input u = d * 8 (about +-1)
JOINTS = ['hipYaw', 'hipRoll', 'hipPitch', 'knee', 'ankleRoll', 'anklePitch']
MIRROR_Q = np.array([-1, -1, 1, 1, -1, 1])   # right leg = left leg with Y and these joints mirrored
MIRROR_D = np.array([1, -1, 1])


def load(path, params):
    d = np.load(path)
    X = d['data']
    nom = {0: np.array(params['foot_tip_rel_pelvis']['left']),
           1: np.array(params['foot_tip_rel_pelvis']['right'])}
    out = {}
    for side in (0, 1):
        R = X[X[:, -1] == side]
        off = -R[:, 3:6] - nom[side]          # pelf = pelvis - foot  ->  foot - pelvis - nominal
        q = R[:, 9:15]
        if side == 1:                         # express the right leg as a mirrored left leg
            off, q = off * MIRROR_D, q * MIRROR_Q
        out[side] = (off, q)
    return out


# ---------------- float network ----------------
def init(sizes, rng):
    return [(rng.normal(0, np.sqrt(2 / a), (b, a)), np.zeros(b)) for a, b in zip(sizes[:-1], sizes[1:])]


def forward(net, u):
    acts = [u]
    for i, (W, b) in enumerate(net):
        z = acts[-1] @ W.T + b
        acts.append(np.maximum(z, 0) if i < len(net) - 1 else z)
    return acts


def train(net, U, Q, epochs, lr=2e-3, batch=256, seed=0):
    rng = np.random.default_rng(seed)
    m = [(np.zeros_like(W), np.zeros_like(b)) for W, b in net]
    v = [(np.zeros_like(W), np.zeros_like(b)) for W, b in net]
    t = 0
    for ep in range(epochs):
        a = lr * 0.5 * (1 + np.cos(np.pi * ep / epochs))     # cosine decay
        perm = rng.permutation(len(U))
        for s in range(0, len(U), batch):
            idx = perm[s:s + batch]
            acts = forward(net, U[idx])
            g = 2 * (acts[-1] - Q[idx]) / len(idx)
            t += 1
            for i in reversed(range(len(net))):
                W, b = net[i]
                gW, gb = g.T @ acts[i], g.sum(0)
                if i > 0:
                    g = (g @ W) * (acts[i] > 0)
                for P, G, k in ((W, gW, 0), (b, gb, 1)):
                    m[i][k][...] = 0.9 * m[i][k] + 0.1 * G
                    v[i][k][...] = 0.999 * v[i][k] + 0.001 * G * G
                    P -= a * (m[i][k] / (1 - 0.9 ** t)) / (np.sqrt(v[i][k] / (1 - 0.999 ** t)) + 1e-8)
        if ep % max(1, epochs // 10) == 0 or ep == epochs - 1:
            print(f'  epoch {ep:4d}  train RMS {np.degrees(rms(forward(net, U)[-1] - Q)):.3f} deg')
    return net


def rms(e):
    return float(np.sqrt(np.mean(e ** 2)))


# ---------------- quantization ----------------
def pow2_exp(maxabs, limit):
    """largest e with maxabs * 2^e <= limit"""
    return int(np.floor(np.log2(limit / maxabs)))


def quantize(net, U_train):
    """Power-of-two scales, one per neuron (row), so every rescale in hardware is a plain shift
    whose amount is a small per-neuron constant."""
    acts = forward(net, U_train)
    # scale of each activation in integer units: input x8 = d * 2^IN_FRAC = u * 2^IN_FRAC / U_SCALE
    a_scale = [2.0 ** IN_FRAC / U_SCALE]
    for i in (1, 2):
        a_scale.append(2.0 ** pow2_exp(np.percentile(acts[i], 99.9), 255))
    layers, scale_in = [], a_scale[0]
    for i, (W, b) in enumerate(net):
        e = np.array([pow2_exp(r, 127) for r in np.abs(W).max(1)])
        Wq = np.clip(np.round(W * 2.0 ** e[:, None]), -127, 127).astype(np.int64)
        acc_scale = 2.0 ** e * scale_in                       # accumulator units per float unit
        bq = np.round(b * acc_scale).astype(np.int64)
        out_scale = a_scale[i + 1] if i < len(net) - 1 else 2.0 ** OUT_FRAC
        shift = np.round(np.log2(acc_scale / out_scale)).astype(np.int64)
        assert (shift >= 0).all(), 'accumulator scale must be >= output scale'
        layers.append({'W': Wq, 'b': bq, 'shift': shift})
        scale_in = out_scale
    return layers


def nn_forward_int(layers, x8):
    """Bit-exact integer inference. x8: int array (..., 3). Returns int16 joint angles (Q5.10)."""
    h = np.asarray(x8, dtype=np.int64)
    for i, L in enumerate(layers):
        acc = h @ L['W'].T + L['b']
        if i < len(layers) - 1:
            h = np.clip(np.maximum(acc, 0) >> L['shift'], 0, 255)
        else:
            h = np.clip(acc >> L['shift'], -32768, 32767)
    return h


def hidden_int(layers, x8):
    h = np.asarray(x8, dtype=np.int64)
    for L in layers[:-1]:
        h = np.clip(np.maximum(h @ L['W'].T + L['b'], 0) >> L['shift'], 0, 255)
    return h


def retrain_output(layers, x8, Q):
    """Paper's second round: keep the quantized hidden layers, refit only the output layer
    on the actual integer hidden activations (least squares), then re-quantize it."""
    H = hidden_int(layers, x8).astype(float)
    A = np.hstack([H, np.ones((len(H), 1))])
    sol, *_ = np.linalg.lstsq(A, Q, rcond=None)
    W, b = sol[:-1].T, sol[-1]
    e = np.array([pow2_exp(r, 127) for r in np.abs(W).max(1)])
    # hidden activations are already integers, so acc = (W*2^e) h is in units of 2^-e rad;
    # shifting right by e - OUT_FRAC gives Q5.10
    if (e < OUT_FRAC).any():
        raise ValueError('output weights too large for 8-bit at this output precision')
    Wq = np.clip(np.round(W * 2.0 ** e[:, None]), -127, 127).astype(np.int64)
    bq = np.round(b * 2.0 ** e).astype(np.int64)
    return list(layers[:-1]) + [{'W': Wq, 'b': bq, 'shift': e - OUT_FRAC}]


def d_to_x8(d):
    """float metres -> what the chip feeds the network: Q3.12, >>2, saturate to int8"""
    q12 = np.round(np.asarray(d) * 4096).astype(np.int64)
    return np.clip(q12 >> 2, -128, 127)


def report(name, pred, Q):
    e = np.degrees(pred - Q)
    per = np.sqrt(np.mean(e ** 2, 0))
    print(f'{name:34s} RMS {np.sqrt(np.mean(e**2)):.3f} deg | max {np.abs(e).max():.2f} deg | per joint '
          + ' '.join(f'{v:.2f}' for v in per))


def write_hex(layers, prefix):
    files = []
    for i, L in enumerate(layers, 1):
        for name, arr, bits in (('w', L['W'].ravel(), 8), ('b', L['b'], 32), ('s', L['shift'], 8)):
            path = f'{prefix}_l{i}_{name}.hex'
            mask = (1 << bits) - 1
            with open(path, 'w') as fh:
                fh.write('\n'.join(f'{int(v) & mask:0{bits // 4}x}' for v in arr) + '\n')
            files.append(path)
    return files


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', default='asti_ik.npz')
    ap.add_argument('--params', default='asti_params.json')
    ap.add_argument('--hidden', type=int, default=32)
    ap.add_argument('--epochs', type=int, default=300)
    ap.add_argument('--out', default='nn_ik_weights.npz')
    ap.add_argument('--hex', default='nn_ik', help='prefix for $readmemh weight files')
    args = ap.parse_args()

    with open(args.params) as fh:
        params = json.load(fh)
    data = load(args.data, params)
    D, Q = data[0]
    rng = np.random.default_rng(0)
    perm = rng.permutation(len(D))
    n_test = len(D) // 10
    te, tr = perm[:n_test], perm[n_test:]

    print(f'training 3-{args.hidden}-{args.hidden}-6 on {len(tr)} left-leg samples')
    net = train(init([3, args.hidden, args.hidden, 6], rng), D[tr] * U_SCALE, Q[tr], args.epochs)

    layers = quantize(net, D[tr] * U_SCALE)
    layers_rt = retrain_output(layers, d_to_x8(D[tr]), Q[tr])
    Dr, Qr = data[1]
    print('\nheld-out error vs. ideal IK:')
    report('float network (left, test)', forward(net, D[te] * U_SCALE)[-1], Q[te])
    report('8-bit, before retrain (left, test)', nn_forward_int(layers, d_to_x8(D[te])) / 2 ** OUT_FRAC, Q[te])
    report('8-bit, output retrained (left, test)', nn_forward_int(layers_rt, d_to_x8(D[te])) / 2 ** OUT_FRAC, Q[te])
    report('8-bit, retrained (RIGHT leg, mirrored)', nn_forward_int(layers_rt, d_to_x8(Dr)) / 2 ** OUT_FRAC, Qr)

    np.savez(args.out, **{f'W{i}': L['W'] for i, L in enumerate(layers_rt, 1)},
             **{f'b{i}': L['b'] for i, L in enumerate(layers_rt, 1)},
             **{f's{i}': L['shift'] for i, L in enumerate(layers_rt, 1)}, joints=np.array(JOINTS),
             mirror_q=MIRROR_Q, in_frac=IN_FRAC, out_frac=OUT_FRAC)
    files = write_hex(layers_rt, args.hex)
    n_w = sum(L['W'].size for L in layers_rt)
    print(f'\nper-neuron shifts: ' + ' | '.join(str(L['shift'].tolist()) for L in layers_rt))
    print(f'{n_w} int8 weights, '
          f'{sum(L["b"].size for L in layers_rt)} int32 biases')
    print('saved', args.out, 'and', len(files), 'hex files with prefix', args.hex)


if __name__ == '__main__':
    main()
