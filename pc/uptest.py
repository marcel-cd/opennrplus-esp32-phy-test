# SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com>
# SPDX-License-Identifier: Apache-2.0
"""The words for the radio at 40 MS/s (nr_up.c), for every MCS and length: where the packet starts in them, its
error against the 1.728 MS/s samples (also with the holes between the radio's banks, "air"), what falls beside the channel, and that both decoders read it back."""
import subprocess
import sys

import numpy as np
from scipy.signal import resample_poly

import buildtest
import ctest
import packet as p

LEAD = 204.6    # nr_up.h


def words(head, body, mcs, sub, what="up"):
    z = subprocess.run(["build/ctest", hex(ctest.NET), what, str(mcs), str(sub), "0", head.hex(), body.hex()], capture_output=True)
    assert not z.stderr, z.stderr.decode()[-500:]
    return np.frombuffer(z.stdout, "<u4")


def values(w):
    f = lambda v: ((v & 1023) ^ 512).astype(int) - 512
    return f(w) + 1j * f(w >> 10)


def symbol_error(y, x, syms, early):
    """Every symbol's 56 subcarriers in the 40 MS/s samples, against those in x; one response for the packet."""
    rows = []
    for l in range(1, syms):
        a = 112 + 72 * (l - 1) + 8 - early
        t = a / p.FS * 40e6 + LEAD
        n = np.arange(int(np.ceil(t)), int(np.ceil(t)) + 1482)
        rows.append(np.exp(-2j * np.pi * np.outer(p.K_OCC, n - t) * 27e3 / 40e6) @ y[n] / np.fft.fft(x[a:a + 64])[p.K_OCC % 64])
    h = np.array(rows)
    m = h.mean(0)
    return np.mean(abs(h - m) ** 2) / np.mean(abs(m) ** 2), np.angle(m), abs(m)


def db(v):
    return 10 * np.log10(v)


def checksum(w):
    """As the chip's `build` prints it (time_build.c), for the same packet."""
    v = 0
    for q in w.tolist():
        v = ((v ^ q) * 16777619) & 0xFFFFFFFF
    return v


def chip_packet():
    head, body = bytearray((17 * i + 1) & 255 for i in range(10)), bytes(37 * i & 255 for i in range(209))
    head[0], head[4] = 3, 3
    w = words(bytes(head), body, 3, 4)
    print(f"the packet of the chip's build command: {len(w)} words, checksum {checksum(w):08x}")


def run(what):
    rng = np.random.default_rng(2)
    bad = count = peak = 0
    most = -36 if what == "air" else -40    # 600 packets with holes: median -43, worst -37.2 dB
    worst = beside = far = -99
    f = np.fft.fftfreq(1 << 17, 1 / 40.0)
    for mcs in range(5):
        for sub in range(2, 6 if what == "air" else 9):
            if p.tbs(mcs, sub) is None:
                continue
            head, body = bytearray(rng.bytes(10)), rng.bytes(p.tbs(mcs, sub)[0] // 8 - 3)
            head[0], head[4] = sub - 1, mcs
            x = buildtest.c_build(bytes(head), body, mcs, sub, 0)
            w = words(bytes(head), body, mcs, sub, what)
            y = values(w)
            err, turn, size = symbol_error(y, x, 5 * sub - 1, 3)
            power = abs(np.fft.fft(y, 1 << 17)) ** 2
            at = lambda c: power[abs(f - c) < 0.756].sum() / power[abs(f) < 0.756].sum()
            z = resample_poly(np.r_[np.zeros(4000), y, np.zeros(4000)], 27, 625)
            found = p.find(z)
            got = p.decode_pcc(z, *found[0][:2]) if found else None
            back = p.decode_pdc(z, *found[0][:2], mcs, sub, ctest.NET >> 8) if got else None
            q = resample_poly(np.r_[np.zeros(4000), y, np.zeros(12000)], 2, 5)
            rows = [r for r in ctest.c_rows(ctest.as_chip(q, 0.0)) if r[3] != "-"]
            slope = np.abs(turn).max()
            ok = (got is not None and got[0] == bytes(head) and back == body and len(rows) == 1 and rows[0][3] == head.hex()
                  and rows[0][4] == body.hex() and db(err) < -34 and slope < 0.05 and not (w >> 20).any()
                  and db(at(1.728)) < most and db(at(-1.728)) < most)
            bad, count = bad + (not ok), count + 1
            peak = max(peak, abs(y.real).max(), abs(y.imag).max())
            worst, beside = max(worst, db(err)), max(beside, db(at(1.728)), db(at(-1.728)))
            far = max(far, *(db(at(c)) for c in (3.456, -3.456, 4, -4, 8, -8, 12, 16)))
            if not ok:
                print("WRONG", what, mcs, sub, len(w), "error", round(db(err), 1), "turn", round(slope, 3), "beside", round(db(at(1.728)), 1),
                      "python", back == body, "C", [r[:4] for r in rows])
    print(f"{what}: {count} packets at 40 MS/s, {bad} wrong; largest error {worst:.1f} dB, next channel {beside:.1f} dB, further away "
          f"{far:.1f} dB, highest peak {peak:.0f} of 511; response within {db(min(size) ** 2 / max(size) ** 2):.1f} dB")
    return bad == 0


def holes():
    """The holes are where they were planned: 14 words, inside a guard interval, before the receiver's window."""
    ok = True
    for sub in (3, 4, 5):
        head, body = bytes([sub - 1, 0x5A, 0x5A, 0x53, 1]), bytes(range(60))
        a, u = (words(head, body, 1, sub, k) for k in ("air", "up"))
        at = np.flatnonzero(a[:len(u)] != u)
        starts = [at[0], *(at[np.flatnonzero(np.diff(at) > 1000) + 1])]
        inside = [((s - LEAD) * 27 / 625 - 112) % 72 for s in starts]
        good = len(a) >= len(u) and not a[len(u):].any() and 1 <= len(starts) <= 2 and all(1 < v < 4 for v in inside) and len(at) <= 28
        ok = ok and good
        print(f"{sub} subslots: holes at words {[int(s) for s in starts]}, {np.round(inside, 1).tolist()} samples into the guard interval of 8{'' if good else '  WRONG'}")
    return ok


def main():
    chip_packet()
    return all([run("up"), run("air"), holes()])


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
