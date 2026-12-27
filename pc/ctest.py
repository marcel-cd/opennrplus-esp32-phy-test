# SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com>
# SPDX-License-Identifier: Apache-2.0
"""The C decoder against the Python one: kept captures and synthetic packets."""
import glob
import subprocess
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import packet as p
import receive as r

BIN, NET = "build/ctest", 0x00DECE01


def as_chip(q, below):
    """Samples with the channel `below` Hz under the LO, as words with it 4 MHz under."""
    y = q * np.exp(-2j * np.pi * (4e6 - below) * np.arange(len(q)) / r.FS_IN)
    f = lambda v: np.clip(np.round(v), -512, 511).astype(int) & 1023
    return (f(y.real) << 10 | f(y.imag)).astype(np.uint32)


def c_rows(words):
    out = subprocess.run([BIN, hex(NET)], input=words.tobytes(), capture_output=True, check=True).stdout.decode()
    return [q.split() for q in out.splitlines()]


def capture(path):
    d = np.load(path)
    q = r.words_to_iq(d["words"])
    q = q - np.median(q.real) - 1j * np.median(q.imag)
    rows = []
    for ch in (1657, 1665):
        below = int(d["mhz"]) * 1e6 - r.channel_hz(ch)
        x = r.to_channel(q, below)
        want = []
        for s, f, _ in p.find(x, 0.5):
            got = p.decode_pcc(x, s, f)
            if got:
                h = got[0]
                n, mcs = ((h[0] & 15) + 1) * (2 if h[0] & 16 else 1), h[4] & (7 if len(h) == 5 else 15)
                b = p.decode_pdc(x, s, f, mcs, n, h[1] if len(h) == 5 else NET >> 8)
                want.append((h.hex(), b.hex() if b else None))
        have = [(q[3], None if q[4][0] in "(-" else q[4]) for q in c_rows(as_chip(q, below)) if q[3] != "-"]
        if want or have:
            rows.append(f"{path.split('/')[-1]:14s} ch {ch} python {len(want)} C {len(have)} "
                        f"{'SAME' if want == have else 'DIFFERENT'} data {sum(b is not None for _, b in have)}")
    return rows


def synthetic_data(job):
    snr, mcs, sub, seed = job
    rng = np.random.default_rng(seed)
    head = bytes([sub - 1, 1]) + rng.bytes(2) + bytes([0xA0 | mcs]) + rng.bytes(5)
    k, _ = p.tbs(mcs, sub)
    body = rng.bytes((k - 24) // 8)
    x = np.r_[np.zeros(300), p.build(head, body, mcs, sub, NET >> 8), np.zeros(300)]
    q = r.from_channel(x, 4e6 + rng.uniform(-28e3, 28e3)) * 60
    s = 60 * np.sqrt(r.FS_IN / p.FS / 2) * 10 ** (-snr / 20)
    q = q + s * (rng.normal(size=len(q)) + 1j * rng.normal(size=len(q)))
    rows = [z for z in c_rows(as_chip(q, 4e6)) if z[3] == head.hex()]
    return bool(rows), any(z[4] == body.hex() for z in rows)


if __name__ == "__main__":
    cases = [(0, 1, 2), (2, 1, 2), (4, 1, 2), (6, 1, 2), (12, 0, 2), (12, 2, 2), (14, 3, 4), (18, 3, 4), (22, 4, 3)]
    n = 24
    with ProcessPoolExecutor(8) as ex:
        for rows in ex.map(capture, sorted(glob.glob("../captures/*.npz"))):
            for row in rows:
                print(row)
        got = np.array(list(ex.map(synthetic_data, [(*q, i) for q in cases for i in range(n)]))).reshape(-1, n, 2)
    for q, g in zip(cases, got.sum(1)):
        print(f"SNR {q[0]:2d} dB MCS{q[1]} {q[2]} subslots: headers {g[0]}/{n} data {g[1]}/{n}")
