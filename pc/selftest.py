# SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com>
# SPDX-License-Identifier: Apache-2.0
"""Synthetic packets through noise, frequency error and 16 MS/s, back through the decoder.
Shares its reading of the standard with the decoder: only a real packet proves that reading."""
import os
import re
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import packet as p
import receive as r


def trial(job):
    snr, mcs, sub, kind, seed = job
    rng = np.random.default_rng(seed)
    head = rng.bytes(5 if kind == 1 else 10)
    init = head[1] if kind == 1 else 0x123456
    k, _ = p.tbs(mcs, sub)
    body = rng.bytes((k - 24) // 8)
    x = p.build(head, body, mcs, sub, init)
    x = np.r_[np.zeros(300), x, np.zeros(300)]
    raw = r.from_channel(x, 2.072e6 + rng.uniform(-30e3, 30e3))
    noise = np.sqrt(r.FS_IN / p.FS / 2) * 10 ** (-snr / 20)
    raw = raw + noise * (rng.normal(size=len(raw)) + 1j * rng.normal(size=len(raw)))
    x = r.to_channel(raw, 2.072e6)
    for start, cfo, _ in p.find(x):
        got = p.decode_pcc(x, start, cfo)
        if got and got[0] == head:
            return True, p.decode_pdc(x, start, cfo, mcs, sub, init) == body
    return False, False


def table_check(path):
    """The block sizes against OpenNR+'s own table (made for the nRF91's PHY)."""
    if not os.path.exists(path):
        return "no table"
    text = open(path).read()
    rows = [[int(v) for v in re.findall(r"-?\d+", q)] for q in re.findall(r"COL\(n, ([-\d, \\\s]+)\)", text)]
    bad = [(m, n + 1) for m, q in enumerate(rows) for n, v in enumerate(q)
           if p.tbs(m, n + 1) and p.tbs(m, n + 1)[0] - 24 != v]
    return f"{len(rows)} MCS rows compared, {len(bad)} differ {bad[:4]}"


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 16
    print("block sizes:", table_check(sys.argv[2] if len(sys.argv) > 2 else ""))
    cases = [(s, 1, 2, 1) for s in (-2, 2, 6, 30)] + [(12, 0, 2, 2), (12, 2, 2, 2), (18, 3, 4, 2)]
    jobs = [(*q, i) for q in cases for i in range(n)]
    with ProcessPoolExecutor(8) as ex:
        res = list(ex.map(trial, jobs))
    for i, q in enumerate(cases):
        got = np.array(res[i * n:(i + 1) * n])
        print(f"SNR {q[0]:3d} dB  MCS{q[1]} {q[2]} subslots  header type {q[3]}: "
              f"PCC {got[:, 0].sum()}/{n}  PDC {got[:, 1].sum()}/{n}")
    rng, false = np.random.default_rng(1), 0
    for _ in range(20):
        x = rng.normal(size=5000) + 1j * rng.normal(size=5000)
        false += sum(p.decode_pcc(x, s, f) is not None for s, f, _ in p.find(x))
    print("noise only:", false, "false headers in 20 captures")
