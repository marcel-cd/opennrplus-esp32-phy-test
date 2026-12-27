# SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com>
# SPDX-License-Identifier: Apache-2.0
"""The C packet builder: against Python for every MCS, length and redundancy version, and against packets
that Nordic radios sent (captures/), built again from what was read from them."""
import glob
import subprocess
import sys

import numpy as np

import ctest
import packet as p
import receive as r


def c_build(head, body, mcs, sub, rv, net=ctest.NET):
    z = subprocess.run(["build/ctest", hex(net), "build", str(mcs), str(sub), str(rv), head.hex(), body.hex()],
                       capture_output=True)
    assert not z.stderr, z.stderr.decode()[-500:]
    return np.frombuffer(z.stdout, "<i2").reshape(-1, 2) @ [1, 1j]


def error_db(got, want):
    g = np.vdot(want, got) / np.vdot(want, want)
    return 10 * np.log10(np.mean(abs(got - g * want) ** 2) / np.mean(abs(g * want) ** 2)), abs(g), np.angle(g)


def against_python():
    rng, worst, count, peak, bad = np.random.default_rng(1), -99, 0, 0, 0
    for mcs in range(5):
        for sub in range(1, 9):
            if p.tbs(mcs, sub) is None or (5 * sub - 2) * 56 < 98:
                continue
            for rv in range(4):
                for n in (5, 10):
                    size = p.tbs(mcs, sub)[0] // 8 - 3
                    head, body = rng.bytes(n), rng.bytes(size - int(rng.integers(0, 3)) * (size > 3))
                    want = p.build(head, body, mcs, sub, head[1] if n == 5 else ctest.NET >> 8, rv)
                    got = c_build(head, body, mcs, sub, rv)
                    count += 1
                    if len(got) != len(want):
                        bad += 1
                        print("length", mcs, sub, rv, n, len(got), len(want))
                        continue
                    e, g, a = error_db(got, want)
                    worst, peak = max(worst, e), max(peak, abs(got.real).max(), abs(got.imag).max())
                    if e > -40 or abs(g - 6000) > 100 or abs(a) > 0.01:
                        bad += 1
                        print("WRONG", mcs, sub, rv, n, round(e, 1), round(g), round(a, 3))
    print(f"against Python: {count} packets, {bad} wrong; largest error {worst:.1f} dB, highest peak {peak:.0f}")
    return bad == 0


def against_nordic():
    """What is left of a recorded packet after taking away the built one, through the radio path as a short
    filter: no more than the recording's noise. With one data bit changed it is much more."""
    count = bad = 0
    for f in sorted(glob.glob("../captures/*.npz")):
        d = np.load(f)
        q = r.words_to_iq(d["words"])
        q = q - np.median(q.real) - 1j * np.median(q.imag)
        xs = [r.to_channel(q, int(d["mhz"]) * 1e6 - r.channel_hz(ch)) for ch in (1657, 1665)]
        for x, at, cfo in [(x, at, cfo) for x in xs for at, cfo, _ in p.find(x)]:
            h = p.decode_pcc(x, at, cfo)
            if h is None:
                continue
            head, snr = h
            mcs, sub = head[4] & (7 if len(head) == 5 else 15), (head[0] & 15) + 1
            body = p.decode_pdc(x, at, cfo, mcs, sub, head[1] if len(head) == 5 else ctest.NET >> 8)
            if body is None:
                continue
            n = np.arange(len(c_build(head, body, mcs, sub, 0)))
            left = []
            for data in (body, bytes([body[0] ^ 1]) + body[1:]):
                y = c_build(head, data, mcs, sub, 0)
                z = x[at:at + len(y)] * np.exp(-2j * np.pi * cfo * n / p.FS)
                fs = np.arange(-1500, 1501, 10)
                df = fs[int(np.argmax([abs(np.vdot(y * np.exp(2j * np.pi * v * n / p.FS), z)) for v in fs]))]
                z = (z * np.exp(-2j * np.pi * df * n / p.FS))[8:-8]
                a = np.column_stack([np.roll(y, s) for s in range(-6, 10)])[8:-8]
                e = z - a @ np.linalg.lstsq(a, z, rcond=None)[0]
                left.append(10 * np.log10(np.mean(abs(e) ** 2) / np.mean(abs(z) ** 2)))
            ok = left[0] < 4 - snr and left[1] > left[0] + 5
            count, bad = count + 1, bad + (not ok)
            print(f"{f.split('/')[-1]:13s} type {1 if len(head) == 5 else 2} MCS{mcs} {sub} subslots, SNR {snr:.0f} dB: "
                  f"left {left[0]:.1f} dB, with one bit changed {left[1]:.1f} dB{'' if ok else '  WRONG'}")
    print(f"against Nordic radios: {count} packets, {bad} wrong")
    return count > 0 and bad == 0


if __name__ == "__main__":
    sys.exit(0 if all([against_python(), against_nordic()]) else 1)
