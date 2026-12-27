# SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com>
# SPDX-License-Identifier: Apache-2.0
"""node.py <port> <seconds> [command@second ...]: the node's log, with commands sent at their time."""
import re, sys, time, serial
s = serial.Serial(); s.port = sys.argv[1]; s.baudrate = 921600; s.timeout = 0.1
s.dtr = s.rts = False
s.open()
if "--reset" in sys.argv:
    s.rts = True; time.sleep(0.1); s.rts = False
todo = sorted((float(a.rsplit("@", 1)[1]), a.rsplit("@", 1)[0]) for a in sys.argv[3:] if "@" in a)
t0 = time.time()
while time.time() - t0 < float(sys.argv[2]):
    while todo and time.time() - t0 >= todo[0][0]:
        s.write((todo.pop(0)[1] + "\n").encode())
    line = s.readline().decode(errors="replace").rstrip()
    if line.count("\ufffd") > 3 or sum(c < " " for c in line) > 3:
        continue  # the boot loader's, at another speed
    if line:
        print(re.sub(r"[0-9a-f]{33,}", "<redacted>", line), flush=True)
