# SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com>
# SPDX-License-Identifier: Apache-2.0
"""nr_stream on the PC: 60 ms of packets with every length and distance; each has to come out once, at its place."""
import subprocess
import sys

import numpy as np

import ctest
import packet as p
import receive as r


def run(seed, snr):
    rng = np.random.default_rng(seed)
    parts, want, at = [], [], 0
    while at < 104000:
        gap = int(rng.choice([0, 40, 300, 1500])) + int(rng.integers(0, 50))
        mcs, sub = [(1, 2), (1, 3), (2, 2), (3, 4), (0, 5), (3, 2), (1, 8)][rng.integers(7)]
        head = bytes([sub - 1, 1]) + rng.bytes(2) + bytes([0xA0 | mcs]) + rng.bytes(5)
        k, _ = p.tbs(mcs, sub)
        body = rng.bytes((k - 24) // 8)
        x = p.build(head, body, mcs, sub, ctest.NET >> 8)
        x = np.r_[x, np.zeros(360 * sub - len(x))]
        want.append((at + gap, head.hex(), body.hex()))
        parts += [np.zeros(gap), x]
        at += gap + len(x)
    q = r.from_channel(np.r_[tuple(parts + [np.zeros(4000)])], 4e6 + rng.uniform(-28e3, 28e3)) * 60
    s = 60 * np.sqrt(r.FS_IN / p.FS / 2) * 10 ** (-snr / 20)
    q = q + s * (rng.normal(size=len(q)) + 1j * rng.normal(size=len(q)))
    z = subprocess.run(["build/ctest", hex(ctest.NET), "stream"], input=ctest.as_chip(q, 4e6).tobytes(), capture_output=True)
    got = [a.split() for a in z.stdout.decode().splitlines()]
    late = [int(g[0]) - w[0] for g, w in zip(got, want)]
    good = len(got) == len(want) and all(g[3:5] == list(w[1:]) for g, w in zip(got, want))
    print(f"seed {seed} {snr} dB: {len(want)} packets, {len(got)} out, {'all right' if good else 'WRONG'}, "
          f"place {min(late)}..{max(late)}; {z.stderr.decode().strip()[-300:]}")
    return good


if __name__ == "__main__":
    sys.exit(0 if all([run(s, 20) for s in range(int(sys.argv[1]), int(sys.argv[2]))]) else 1)
