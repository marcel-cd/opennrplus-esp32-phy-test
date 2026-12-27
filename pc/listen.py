# SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com>
# SPDX-License-Identifier: Apache-2.0
"""Catch DECT NR+ packets with the board and decode them.
  listen.py <port> [channel] [packets]    from the board; keeps the samples in ../captures/
  listen.py <file.npz>                    a kept capture again"""
import os
import sys
import time

import numpy as np

import packet as p
import receive as r
from board import Board

HERE = os.path.dirname(os.path.abspath(__file__))


def report(words, lo_mhz, channel):
    below = lo_mhz * 1e6 - r.channel_hz(channel)
    raw = r.words_to_iq(words)
    peak = max(abs(raw.real).max(), abs(raw.imag).max())
    x = r.to_channel(raw - raw.mean(), below)
    good = 0
    for start, cfo, metric in p.find(x):
        got = p.decode_pcc(x, start, cfo)
        where = f"  at {start / p.FS * 1e6:6.0f} us  offset {cfo / 1e3:+6.1f} kHz  sync {metric:.2f}"
        if got is None:
            print(where, " header not decoded")
            continue
        good += 1
        head, snr = got
        subslots = (head[0] & 15) + 1
        subslots *= 2 if head[0] & 16 else 1
        mcs = head[4] & (7 if len(head) == 5 else 15)
        print(f"{where}  SNR {snr:4.1f} dB  type {1 if len(head) == 5 else 2} header {head.hex()}  "
              f"network ..{head[1]:02x} from {head[2:4].hex()} MCS{mcs} {subslots} subslots")
        if len(head) == 5:
            body = p.decode_pdc(x, start, cfo, mcs, subslots, head[1])
            print("     data:", body.hex() if body else "not decoded")
    print(f"  largest sample {peak:.0f} of 511")
    return good


def main():
    if sys.argv[1].endswith(".npz"):
        d = np.load(sys.argv[1])
        report(d["words"], int(d["mhz"]), int(d["channel"]))
        return
    channel = int(sys.argv[2]) if len(sys.argv) > 2 else 1657
    want = int(sys.argv[3]) if len(sys.argv) > 3 else 5
    os.makedirs(f"{HERE}/../captures", exist_ok=True)
    board = Board(sys.argv[1])
    lo = round(r.channel_hz(channel) / 1e6 + 2)
    print(f"channel {channel} = {r.channel_hz(channel) / 1e6:.3f} MHz, LO {lo} MHz:",
          {0: "in range"}.get(board.ask(f"tune {lo}")[2], "PLL OUT OF RANGE"))
    good, end = 0, time.time() + 55
    while good < want and time.time() < end:
        lines, got, _ = board.ask("wait 60 10", 10)
        print("\n".join(lines))
        if got:
            name = f"{HERE}/../captures/{time.strftime('%Y%m%d-%H%M%S')}-ch{channel}.npz"
            np.savez_compressed(name, words=got[0].astype(np.uint32), mhz=got[1], channel=channel)
            good += report(got[0], got[1], channel)
    print(f"{good} headers decoded")


if __name__ == "__main__":
    main()
