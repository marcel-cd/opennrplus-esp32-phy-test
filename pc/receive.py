# SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com>
# SPDX-License-Identifier: Apache-2.0
"""Raw samples of the ESP32-S3 (16 MS/s, LO beside the channel) to the channel at 1.728 MS/s."""
import numpy as np
from scipy.signal import resample_poly

FS_IN = 16e6


def channel_hz(number):
    """TS 103 636-2 5.4.2, bands 1 and 2: channel 1657 = 1881.792 MHz, 0.864 MHz a step."""
    return 450.144e6 + number * 0.864e6


def to_channel(raw, below_lo_hz):
    """below_lo_hz: how far the channel lies below the LO."""
    n = np.arange(len(raw))
    return resample_poly(raw * np.exp(2j * np.pi * below_lo_hz * n / FS_IN), 27, 250)


def from_channel(x, below_lo_hz):
    y = resample_poly(x, 250, 27)
    return y * np.exp(-2j * np.pi * below_lo_hz * np.arange(len(y)) / FS_IN)


def words_to_iq(words):
    """20-bit receive words: Q in bits 9:0, I in bits 19:10, both signed."""
    w = np.asarray(words, np.int64)
    i, q = (w >> 10) & 0x3FF, w & 0x3FF
    return (np.where(i > 511, i - 1024, i) + 1j * np.where(q > 511, q - 1024, q)).astype(complex)
