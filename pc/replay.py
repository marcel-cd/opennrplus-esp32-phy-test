# SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com>
# SPDX-License-Identifier: Apache-2.0
"""Decode kept captures on every channel within the recorded 16 MHz: replay.py <file.npz>..."""
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import packet as p
import receive as r


def decode(path):
    d = np.load(path)
    q = r.words_to_iq(d["words"])
    q = q - np.median(q.real) - 1j * np.median(q.imag)
    lo, rows = int(d["mhz"]) * 1e6, []
    for ch in range(1657, 1678):
        if abs(r.channel_hz(ch) - lo) > 6.5e6:
            continue
        x = r.to_channel(q, lo - r.channel_hz(ch))
        for start, cfo, sync in p.find(x, 0.7):
            got = p.decode_pcc(x, start, cfo)
            if not got:
                continue
            h, snr = got
            n = ((h[0] & 15) + 1) * (2 if h[0] & 16 else 1)
            mcs = h[4] & (7 if len(h) == 5 else 15)
            row = f"ch {ch} {start / p.FS * 1e6:5.0f} us {cfo / 1e3:+.1f} kHz SNR {snr:4.1f} {h.hex()} MCS{mcs} {n} subslots"
            if len(h) == 5:
                body = p.decode_pdc(x, start, cfo, mcs, n, h[1])
                row += " DATA " + (body.hex() if body else "failed")
            rows.append(row)
    return path, rows


if __name__ == "__main__":
    with ProcessPoolExecutor(8) as ex:
        for path, rows in ex.map(decode, sys.argv[1:]):
            for row in rows:
                print(path.split("/")[-1], row)
