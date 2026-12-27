# SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com>
# SPDX-License-Identifier: Apache-2.0
"""ask.py <port> <command>[:seconds] ...: commands to the test firmware, one after another; prints the answers."""
import sys

from board import Board

b = Board(sys.argv[1])
for a in sys.argv[2:]:
    command, _, seconds = a.partition(":")
    lines, _, ret = b.ask(command, float(seconds or 5))
    print(f"> {command}: {ret}", *lines, sep="\n  ", flush=True)
