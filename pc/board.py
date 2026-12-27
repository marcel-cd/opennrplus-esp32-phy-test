# SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com>
# SPDX-License-Identifier: Apache-2.0
"""The serial line to the nrplus_rx firmware."""
import struct
import zlib

import numpy as np
import serial

BAUD = 921600


class Board:
    def __init__(self, port):
        self.s = serial.Serial(port, BAUD, timeout=3)
        for _ in range(8):      # the first line after a restart can be damaged
            self.s.timeout = 0.5
            self.s.write(b"\nhello\n")
            if b"error" in self.s.read_until(b"error -22\n"):
                return
        raise TimeoutError("no answer from the board")

    def ask(self, command, seconds=3):
        """(text lines, samples or None, result): result 0 or the firmware's negative errno."""
        self.s.reset_input_buffer()
        self.s.timeout = seconds + 5
        self.s.write((command + "\n").encode())
        lines, words = [], None
        while True:
            head = b""
            while head != b"IQ20" and not head.endswith(b"\n"):   # a text line or a record
                head += self._exact(1)
            if head == b"IQ20":
                count, mhz = struct.unpack("<II", self._exact(8))
                data = self._exact(3 * count)
                if zlib.crc32(data) != struct.unpack("<I", self._exact(4))[0]:
                    raise IOError("samples damaged on the serial line")
                b = np.frombuffer(data, np.uint8).reshape(-1, 3).astype(np.int64)
                words = (b[:, 0] | b[:, 1] << 8 | b[:, 2] << 16), mhz
                continue
            line = head.decode(errors="replace").strip()
            if line == "ok":
                return lines, words, 0
            if line.startswith("error "):
                return lines, words, int(line.split()[1])
            lines.append(line)

    def _exact(self, n):
        data = self.s.read(n)
        if len(data) != n:
            raise TimeoutError(f"the board stopped sending ({len(data)} of {n} octets)")
        return data
