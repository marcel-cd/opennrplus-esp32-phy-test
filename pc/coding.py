# SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com>
# SPDX-License-Identifier: Apache-2.0
"""Channel coding of TS 103 636-3 clause 6: CRC, scrambling, turbo code, rate matching.
Bits are numpy arrays of 0/1, first transmitted first. LLR > 0 means bit 0."""
import functools
import re

import numpy as np

CRC16 = (16, 0x1021)      # D16 + D12 + D5 + 1
CRC24A = (24, 0x864CFB)   # 6.1.2
PERM = np.array([0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30,
                 1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31])
# 6.1.4.2.3: K up to 2048 (the largest code block, 6.1.3): "K f1 f2" ...
QPP_TEXT = """40 3 10 48 7 12 56 19 42 64 7 16 72 7 18 80 11 20 88 5 22 96 11 24 104 7 26 112 41 84
120 103 90 128 15 32 136 9 34 144 17 108 152 9 38 160 21 120 168 101 84 176 21 44 184 57 46 192 23 48
200 13 50 208 27 52 216 11 36 224 27 56 232 85 58 240 29 60 248 33 62 256 15 32 264 17 198 272 33 68
280 103 210 288 19 36 296 19 74 304 37 76 312 19 78 320 21 120 328 21 82 336 115 84 344 193 86 352 21 44
360 133 90 368 81 46 376 45 94 384 23 48 392 243 98 400 151 40 408 155 102 416 25 52 424 51 106 432 47 72
440 91 110 448 29 168 456 29 114 464 247 58 472 29 118 480 89 180 488 91 122 496 157 62 504 55 84 512 31 64
528 17 66 544 35 68 560 227 420 576 65 96 592 19 74 608 37 76 624 41 234 640 39 80 656 185 82 672 43 252
688 21 86 704 155 44 720 79 120 736 139 92 752 23 94 768 217 48 784 25 98 800 17 80 816 127 102 832 25 52
848 239 106 864 17 48 880 137 110 896 215 112 912 29 114 928 15 58 944 147 118 960 29 60 976 59 122 992 65 124
1008 55 84 1024 31 64 1056 17 66 1088 171 204 1120 67 140 1152 35 72 1184 19 74 1216 39 76 1248 19 78
1280 199 240 1312 21 82 1344 211 252 1376 21 86 1408 43 88 1440 149 60 1472 45 92 1504 49 846 1536 71 48
1568 13 28 1600 17 80 1632 25 102 1664 183 104 1696 55 954 1728 127 96 1760 27 110 1792 29 112 1824 29 114
1856 57 116 1888 45 354 1920 31 120 1952 59 610 1984 185 124 2016 113 420 2048 31 64"""
_q = [int(v) for v in re.findall(r"\d+", QPP_TEXT)]
QPP = {_q[i]: (_q[i + 1], _q[i + 2]) for i in range(0, len(_q), 3)}


def crc(bits, kind):
    n, poly = kind
    reg = 0
    for b in bits:
        top = (reg >> (n - 1)) & 1
        reg = (reg << 1) & ((1 << n) - 1)
        if top ^ int(b):
            reg ^= poly
    return np.array([(reg >> (n - 1 - i)) & 1 for i in range(n)])


def gold(c_init, n):
    """6.2: length 31 Gold sequence, Nc = 1600."""
    total = n + 1600 + 31
    x1, x2 = np.zeros(total, int), np.zeros(total, int)
    x1[0] = 1
    x2[:31] = [(c_init >> i) & 1 for i in range(31)]
    for i in range(total - 31):
        x1[i + 31] = x1[i + 3] ^ x1[i]
        x2[i + 31] = x2[i + 3] ^ x2[i + 2] ^ x2[i + 1] ^ x2[i]
    return x1[1600:1600 + n] ^ x2[1600:1600 + n]


@functools.lru_cache(None)
def interleaver(k):
    f1, f2 = QPP[k]
    i = np.arange(k, dtype=np.int64)
    return (f1 * i + f2 * i * i) % k


def _step(s, fb):
    """One shift of the register s = (d1, d2, d3); fb is the bit entering it."""
    d1, d2, d3 = s >> 2 & 1, s >> 1 & 1, s & 1
    return (fb << 2) | (d1 << 1) | d2, fb ^ d1 ^ d3      # g1 = 1 + D + D3


# NEXT[state][bit], PAR[state][bit]; feedback g0 = 1 + D2 + D3
NEXT, PAR = np.zeros((8, 2), int), np.zeros((8, 2), int)
for _s in range(8):
    for _b in range(2):
        NEXT[_s, _b], PAR[_s, _b] = _step(_s, _b ^ (_s >> 1 & 1) ^ (_s & 1))


def _rsc(bits):
    s, par = 0, []
    for b in bits:
        par.append(PAR[s, b])
        s = NEXT[s, b]
    tx, tz = [], []
    for _ in range(3):
        b = (s >> 1 & 1) ^ (s & 1)
        tx.append(b)
        tz.append(PAR[s, b])
        s = NEXT[s, b]
    assert s == 0
    return np.array(par), tx, tz


def turbo_encode(c):
    """6.1.4.2: three streams of K + 4 bits."""
    z, x, zt = _rsc(c)
    z2, x2, zt2 = _rsc(c[interleaver(len(c))])
    return np.array([np.r_[c, x[0], zt[1], x2[0], zt2[1]],
                     np.r_[z, zt[0], x[2], zt2[0], x2[2]],
                     np.r_[z2, x[1], zt[2], x2[1], zt2[2]]])


@functools.lru_cache(None)
def rate_map(k, e, rv=0):
    """6.1.5: for each of the e sent bits its place in the 3 x (K + 4) streams (redundancy version rv)."""
    d = k + 4
    r = -(-d // 32)
    kp, nd = 32 * r, 32 * r - d
    j = np.arange(kp)
    p01 = PERM[j // r] + 32 * (j % r) - nd
    p2 = (PERM[j // r] + 32 * (j % r) + 1) % kp - nd
    w = np.empty(3 * kp, int)
    w[:kp] = np.where(p01 >= 0, p01, -1)
    w[kp::2] = np.where(p01 >= 0, p01 + d, -1)
    w[kp + 1::2] = np.where(p2 >= 0, p2 + 2 * d, -1)
    order = np.roll(w, -(24 * rv + 2) * r)
    order = order[order >= 0]
    return np.resize(order, e)


def _bcjr(lx, lz, tail_x, tail_z):
    """Max-log MAP of one constituent code: extrinsic + input LLR of the bits."""
    n = len(lx)
    x, z = np.r_[lx, tail_x] / 2, np.r_[lz, tail_z] / 2
    sb, sp = 1 - 2 * np.arange(2), 1 - 2 * PAR
    gamma = x[:, None, None] * sb[None, None, :] + z[:, None, None] * sp[None]
    # tail bits are fixed by the state: the backward pass follows them to state 0
    beta = np.full(8, -1e9)
    beta[0] = 0
    betas = np.empty((n + 1, 8))
    for t in range(n + 2, n - 1, -1):
        s = np.arange(8)
        b = (s >> 1 & 1) ^ (s & 1)
        beta = gamma[t, s, b] + beta[NEXT[s, b]]
    betas[n] = beta
    for t in range(n - 1, -1, -1):
        beta = (gamma[t] + beta[NEXT]).max(1)
        beta -= beta.max()
        betas[t] = beta
    prev = [[(s, b) for s in range(8) for b in range(2) if NEXT[s, b] == t] for t in range(8)]
    ps, pb = np.array([[q[0] for q in p] for p in prev]), np.array([[q[1] for q in p] for p in prev])
    alpha = np.full(8, -1e9)
    alpha[0] = 0
    out = np.empty(n)
    for t in range(n):
        m = alpha[:, None] + gamma[t] + betas[t + 1][NEXT]
        out[t] = m[:, 0].max() - m[:, 1].max()
        alpha = (alpha[ps] + gamma[t][ps, pb]).max(1)
        alpha -= alpha.max()
    return out


def turbo_decode(llr, k, check, iterations=8):
    """llr: received values in sent order. check(bits) -> True ends early. Returns (bits, ok)."""
    d = k + 4
    y = np.zeros(3 * d)
    np.add.at(y, rate_map(k, len(llr)), llr)
    y = y.reshape(3, d)
    pi = interleaver(k)
    xs, z1, z2 = y[0, :k], y[1, :k], y[2, :k]
    t = y[:, k:]
    tx1, tz1 = [t[0, 0], t[2, 0], t[1, 1]], [t[1, 0], t[0, 1], t[2, 1]]
    tx2, tz2 = [t[0, 2], t[2, 2], t[1, 3]], [t[1, 2], t[0, 3], t[2, 3]]
    ext = np.zeros(k)
    bits = np.zeros(k, int)
    for _ in range(iterations):
        l1 = _bcjr(xs + ext, z1, tx1, tz1)
        e1 = 0.75 * (l1 - xs - ext)
        l2 = _bcjr((xs + e1)[pi], z2, tx2, tz2)
        ext[pi] = 0.75 * (l2 - (xs + e1)[pi])
        full = np.empty(k)
        full[pi] = l2
        bits = (full < 0).astype(int)
        if check(bits):
            return bits, True
    return bits, False
