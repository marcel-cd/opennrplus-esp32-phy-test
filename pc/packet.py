# SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com>
# SPDX-License-Identifier: Apache-2.0
"""A DECT NR+ packet (TS 103 636-3, mu = 1, beta = 1, one stream) at 1.728 MS/s:
build one (for the self test), find one, decode its PCC and PDC."""
import numpy as np

import coding as c

FS = 1.728e6
K_OCC = np.r_[np.arange(-28, 0), np.arange(1, 29)]
STF_K = np.r_[np.arange(-28, 0, 4), np.arange(4, 29, 4)]
STF_SEQ = np.exp(1j * np.pi / 4) * np.array([1, -1, 1, 1, -1, 1, 1, -1, 1, 1, 1, -1, -1, -1])
COVER = np.array([1, -1, 1, 1, -1, -1, -1])                      # 6.3.7
DRS = np.array([1, 1, 1, 1, -1, 1, 1, -1, -1, 1, 1, 1, 1, -1, 1, -1, 1, 1, -1, 1, -1, 1, -1, 1, 1, 1, 1, 1,
                -1, 1, -1, -1, 1, 1, -1, -1, -1, -1, 1, -1, -1, -1, -1, -1, 1, 1, 1, -1, 1, 1, -1, -1, 1,
                -1, -1, -1])                                     # 5.2.3, base sequence
PCC_INIT = 0x44454354                                            # 7.5.4
MCS = {0: (1, 1, 2), 1: (2, 1, 2), 2: (2, 3, 4), 3: (4, 1, 2), 4: (4, 3, 4)}


def stf_time():
    f = np.zeros(64, complex)
    f[STF_K % 64] = STF_SEQ
    s = np.fft.ifft(f)[:16] * 64 / np.sqrt(14)
    return np.kron(COVER, s)


def drs_index(l):
    """Indices into K_OCC of the pilots in symbol l, or None (step 5, stream 0)."""
    n, rest = divmod(l - 1, 5)
    return 4 * np.arange(14) + (n % 2) * 2 if rest == 0 else None


def data_cells(symbols):
    """(symbol, index) of all data cells in mapping order: the first 98 are the PCC (5.2.4, 5.2.5)."""
    cells = []
    for l in range(1, symbols):
        used = drs_index(l)
        cells += [(l, i) for i in range(56) if used is None or i not in used]
    return cells


def tbs(mcs, subslots):
    """5.3, one code block only: (code block size, bits per symbol) or None."""
    bps, num, den = MCS[mcs]
    n = (len(data_cells(5 * subslots - 1)) - 98) * bps * num // den
    m = 8 if n <= 512 else 16 if n <= 1024 else 32 if n <= 2048 else 64
    nm = n // m * m
    return (nm, bps) if 40 <= nm <= 2048 else None


def _modulate(b, bps):
    s = 1 - 2 * b
    if bps == 1:
        return s * (1 + 1j) / np.sqrt(2)
    s = s.reshape(-1, bps)
    if bps == 2:
        return (s[:, 0] + 1j * s[:, 1]) / np.sqrt(2)
    return (s[:, 0] * (2 - s[:, 2]) + 1j * s[:, 1] * (2 - s[:, 3])) / np.sqrt(10)


def _demodulate(x, w, bps):
    """LLRs of equalised cells x with weights w (inverse noise)."""
    if bps == 1:
        return (x.real + x.imag) * w
    if bps == 2:
        return np.column_stack([x.real * w, x.imag * w]).ravel()
    a = 2 / np.sqrt(10)
    return np.column_stack([x.real * w, x.imag * w, (a - abs(x.real)) * w, (a - abs(x.imag)) * w]).ravel()


def _attach(bits, kind):
    return np.r_[bits, c.crc(bits, kind)]


def _encode(block, e, init, rv=0):
    return c.turbo_encode(block).ravel()[c.rate_map(len(block), e, rv)] ^ c.gold(init, e)


def bits_of(data):
    return np.unpackbits(np.frombuffer(bytes(data), np.uint8)).astype(int)


def build(header, payload, mcs, subslots, pdc_init, rv=0):
    """Baseband packet, unit power."""
    symbols = 5 * subslots - 1
    k, bps = tbs(mcs, subslots)
    payload = bytes(payload).ljust((k - 24) // 8, b"\0")
    cells = data_cells(symbols)
    x = np.r_[_modulate(_encode(_attach(bits_of(header), c.CRC16), 196, PCC_INIT), 2),
              _modulate(_encode(_attach(bits_of(payload), c.CRC24A), (len(cells) - 98) * bps, pdc_init, rv), bps)]
    grid = np.zeros((symbols, 56), complex)
    for (l, i), v in zip(cells, x):
        grid[l, i] = v
    out = [stf_time()]
    for l in range(1, symbols):
        p = drs_index(l)
        if p is not None:
            grid[l, p] = drs_value(l)
        f = np.zeros(64, complex)
        f[K_OCC % 64] = grid[l]
        t = np.fft.ifft(f) * 64 / np.sqrt(56)
        out += [t[-8:], t]
    return np.concatenate(out)


def drs_value(l):
    """5.2.3: stream 0 sends y[4i] in every pilot symbol; only the subcarriers alternate."""
    return DRS[4 * np.arange(14)]


def find(x, threshold=0.5, most=8):
    """Packets in x: list of (start, cfo Hz, metric), by the STF's repetition with its cover."""
    if len(x) < 400:
        return []
    d = x[16:] * np.conj(x[:-16])
    cov = np.repeat(COVER[1:] * COVER[:-1], 16)
    p = np.convolve(d, cov[::-1], "valid")
    e = np.convolve(abs(x) ** 2, np.ones(96), "valid")
    n = min(len(p), len(e) - 16)
    m = abs(p[:n]) / np.sqrt(e[:n] * e[16:16 + n] + 1e-30)
    stf, found = stf_time(), []
    while len(found) < most and n and m.max() > threshold:
        at = int(m.argmax())
        cfo = np.angle(p[at]) / (2 * np.pi * 16) * FS
        lo, hi = max(at - 24, 0), min(at + 24, len(x) - 112)
        y = x[lo:hi + 112] * np.exp(-2j * np.pi * cfo * np.arange(hi + 112 - lo) / FS)
        fine = abs(np.convolve(y, np.conj(stf[::-1]), "valid"))
        found.append((lo + int(fine.argmax()), cfo, float(m[at])))
        m[max(at - 200, 0):at + 200] = 0
    return sorted(found)


def _spectra(x, start, cfo, symbols, early=3):
    n = np.arange(len(x) - start)
    y = x[start:] * np.exp(-2j * np.pi * cfo * n / FS)
    grid = np.zeros((symbols, 56), complex)
    for l in range(1, symbols):
        a = 112 + 72 * (l - 1) + 8 - early
        if a + 64 > len(y):
            return grid[:l]
        grid[l] = np.fft.fft(y[a:a + 64])[K_OCC % 64] * np.exp(2j * np.pi * K_OCC * early / 64)
    return grid


def _channel(grid):
    """Per symbol channel: pilots smoothed over frequency by a short delay fit, linear over time."""
    ls = [l for l in range(1, len(grid)) if drs_index(l) is not None]
    est = []
    for l in ls:
        i = drs_index(l)
        taps = np.arange(-2, 5)
        basis = np.exp(-2j * np.pi * np.outer(K_OCC, taps) / 64)
        a = basis[i]
        h = np.linalg.solve(a.conj().T @ a + 0.1 * np.eye(len(taps)), a.conj().T @ (grid[l, i] * drs_value(l)))
        est.append(basis @ h)
    est = np.array(est)
    out = np.array([[np.interp(l, ls, est[:, i].real) + 1j * np.interp(l, ls, est[:, i].imag)
                     for i in range(56)] for l in range(len(grid))])
    noise = np.mean([np.mean(abs(grid[l, drs_index(l)] - est[n][drs_index(l)] * drs_value(l)) ** 2)
                     for n, l in enumerate(ls)]) * 2
    return out, noise


def _cells(x, start, cfo, symbols):
    grid = _spectra(x, start, cfo, symbols)
    if len(grid) < 3:
        return None
    h, noise = _channel(grid)
    cells = [q for q in data_cells(symbols) if q[0] < len(grid)]
    l, i = np.array(cells).T
    g = abs(h[l, i]) ** 2 + 1e-12
    return grid[l, i] * np.conj(h[l, i]) / g, g / max(noise, 1e-9), len(grid)


def decode_pcc(x, start, cfo):
    """(header octets, SNR dB) or None: both header sizes are tried, the CRC decides (7.5.1)."""
    got = _cells(x, start, cfo, 3)
    if got is None or len(got[0]) < 98:
        return None
    sym, w, _ = got
    llr = _demodulate(sym[:98], w[:98], 2) * (1 - 2 * c.gold(PCC_INIT, 196))
    for size in (40, 80):
        for mask in (0, 0x5555, 0xAAAA):
            m = np.array([(mask >> (15 - i)) & 1 for i in range(16)])
            ok = lambda b: np.array_equal(c.crc(b[:-16], c.CRC16) ^ m, b[-16:])
            bits, good = c.turbo_decode(llr, size + 16, ok)
            if good and bits.any():
                return np.packbits(bits[:-16]).tobytes(), 10 * np.log10(np.mean(w[:98]))
    return None


def decode_pdc(x, start, cfo, mcs, subslots, init):
    """Transport block octets, or None (CRC wrong, packet cut, several code blocks)."""
    size = tbs(mcs, subslots) if mcs in MCS else None
    symbols = 5 * subslots - 1
    got = _cells(x, start, cfo, symbols) if size else None
    if got is None or got[2] < symbols:
        return None
    sym, w, _ = got
    llr = _demodulate(sym[98:], w[98:], size[1])
    llr = llr * (1 - 2 * c.gold(init, len(llr)))
    ok = lambda b: np.array_equal(c.crc(b[:-24], c.CRC24A), b[-24:])
    bits, good = c.turbo_decode(llr, size[0], ok)
    return np.packbits(bits[:-24]).tobytes() if good else None
