"""Minimal zero-dependency ISO/IEC 18004 QR Code SVG generator (Byte mode, ECC Level L, V1-V12).

Used to render Aliyun Drive (and other) login QR codes locally as inline SVG data URIs
without leaking login URLs to any third-party QR image service.
"""
from __future__ import annotations

import base64
from typing import Iterable

# GF(256) with primitive polynomial x^8 + x^4 + x^3 + x^2 + 1 (0x11D)
_GF_EXP = [0] * 512
_GF_LOG = [0] * 256
_x = 1
for _i in range(255):
    _GF_EXP[_i] = _x
    _GF_LOG[_x] = _i
    _x <<= 1
    if _x & 0x100:
        _x ^= 0x11D
for _i in range(255, 512):
    _GF_EXP[_i] = _GF_EXP[_i - 255]

# Version 1..12 ECC-L spec: (total_data_cw, ec_cw_per_block, g1_blocks, g1_data_cw, g2_blocks, g2_data_cw)
_ECC_L_SPEC: dict[int, tuple[int, int, int, int, int, int]] = {
    1: (19, 7, 1, 19, 0, 0),
    2: (34, 10, 1, 34, 0, 0),
    3: (55, 15, 1, 55, 0, 0),
    4: (80, 20, 1, 80, 0, 0),
    5: (108, 26, 1, 108, 0, 0),
    6: (136, 18, 2, 68, 0, 0),
    7: (156, 20, 2, 78, 0, 0),
    8: (194, 24, 2, 97, 0, 0),
    9: (232, 30, 2, 116, 0, 0),
    10: (274, 18, 2, 68, 2, 69),
    11: (324, 20, 4, 81, 0, 0),
    12: (370, 24, 2, 92, 2, 93),
}

_ALIGN_POS: dict[int, tuple[int, ...]] = {
    1: (),
    2: (6, 18),
    3: (6, 22),
    4: (6, 26),
    5: (6, 30),
    6: (6, 34),
    7: (6, 22, 38),
    8: (6, 24, 42),
    9: (6, 26, 46),
    10: (6, 28, 50),
    11: (6, 30, 54),
    12: (6, 32, 58),
}


def _gf_mul(a: int, b: int) -> int:
    if a == 0 or b == 0:
        return 0
    return _GF_EXP[_GF_LOG[a] + _GF_LOG[b]]


def _rs_generator_poly(degree: int) -> list[int]:
    poly = [1]
    for i in range(degree):
        root = _GF_EXP[i]
        nxt = [0] * (len(poly) + 1)
        for j, coef in enumerate(poly):
            nxt[j] ^= coef
            nxt[j + 1] ^= _gf_mul(coef, root)
        poly = nxt
    return poly


def _rs_remainder(data: list[int], ec_len: int) -> list[int]:
    gen = _rs_generator_poly(ec_len)
    rem = [0] * ec_len
    for byte in data:
        factor = byte ^ rem.pop(0)
        rem.append(0)
        if factor != 0:
            for j in range(ec_len):
                rem[j] ^= _gf_mul(gen[j + 1], factor)
    return rem


def _choose_version(byte_len: int) -> int:
    for version, (total_data, *_rest) in _ECC_L_SPEC.items():
        count_bits = 8 if version <= 9 else 16
        capacity_bytes = (total_data * 8 - 4 - count_bits) // 8
        if byte_len <= capacity_bytes:
            return version
    raise ValueError(f"QR payload too long ({byte_len} bytes; max 367 bytes)")


def _encode_data_codewords(payload: bytes, version: int) -> list[int]:
    total_data, ec_per_block, g1_blocks, g1_cw, g2_blocks, g2_cw = _ECC_L_SPEC[version]
    bits: list[int] = []

    def _append_bits(val: int, width: int) -> None:
        for shift in range(width - 1, -1, -1):
            bits.append((val >> shift) & 1)

    # Mode indicator: Byte (0100)
    _append_bits(0b0100, 4)
    count_bits = 8 if version <= 9 else 16
    _append_bits(len(payload), count_bits)
    for b in payload:
        _append_bits(b, 8)

    total_bits = total_data * 8
    # Terminator up to 4 zero bits
    _append_bits(0, min(4, total_bits - len(bits)))
    # Byte boundary padding
    while len(bits) % 8 != 0:
        bits.append(0)

    codewords = []
    for i in range(0, len(bits), 8):
        val = 0
        for bit in bits[i : i + 8]:
            val = (val << 1) | bit
        codewords.append(val)

    pad = (0xEC, 0x11)
    pad_idx = 0
    while len(codewords) < total_data:
        codewords.append(pad[pad_idx & 1])
        pad_idx += 1

    # Split into blocks and compute Reed-Solomon EC codewords
    data_blocks: list[list[int]] = []
    ec_blocks: list[list[int]] = []
    offset = 0
    for _ in range(g1_blocks):
        blk = codewords[offset : offset + g1_cw]
        offset += g1_cw
        data_blocks.append(blk)
        ec_blocks.append(_rs_remainder(blk, ec_per_block))
    for _ in range(g2_blocks):
        blk = codewords[offset : offset + g2_cw]
        offset += g2_cw
        data_blocks.append(blk)
        ec_blocks.append(_rs_remainder(blk, ec_per_block))

    # Interleave data codewords, then EC codewords
    final: list[int] = []
    max_data = max(len(b) for b in data_blocks)
    for i in range(max_data):
        for blk in data_blocks:
            if i < len(blk):
                final.append(blk[i])
    for i in range(ec_per_block):
        for blk in ec_blocks:
            final.append(blk[i])
    return final


def _format_bits_ecc_l(mask: int) -> int:
    # ECC Level L indicator = 01 (2 bits), mask = 3 bits
    data = (0b01 << 3) | (mask & 0b111)
    rem = data
    for _ in range(10):
        rem = (rem << 1) ^ ((rem >> 9) * 0x537)
    return ((data << 10) | rem) ^ 0x5412


def _version_bits(version: int) -> int:
    rem = version
    for _ in range(12):
        rem = (rem << 1) ^ ((rem >> 11) * 0x1F25)
    return (version << 12) | rem


def _mask_cond(mask: int, r: int, c: int) -> bool:
    if mask == 0:
        return (r + c) % 2 == 0
    if mask == 1:
        return r % 2 == 0
    if mask == 2:
        return c % 3 == 0
    if mask == 3:
        return (r + c) % 3 == 0
    if mask == 4:
        return ((r // 2) + (c // 3)) % 2 == 0
    if mask == 5:
        return ((r * c) % 2) + ((r * c) % 3) == 0
    if mask == 6:
        return (((r * c) % 2) + ((r * c) % 3)) % 2 == 0
    return (((r + c) % 2) + ((r * c) % 3)) % 2 == 0


def _penalty(mat: list[list[int]]) -> int:
    size = len(mat)
    score = 0

    def _run_penalty(line: Iterable[int]) -> int:
        pts = 0
        prev = -1
        run = 0
        for v in line:
            if v == prev:
                run += 1
            else:
                if run >= 5:
                    pts += 3 + (run - 5)
                prev = v
                run = 1
        if run >= 5:
            pts += 3 + (run - 5)
        return pts

    # Rule 1: consecutive modules in rows and columns
    for r in range(size):
        score += _run_penalty(mat[r])
    for c in range(size):
        score += _run_penalty(mat[r][c] for r in range(size))

    # Rule 2: 2x2 blocks
    for r in range(size - 1):
        row0 = mat[r]
        row1 = mat[r + 1]
        for c in range(size - 1):
            v = row0[c]
            if v == row0[c + 1] == row1[c] == row1[c + 1]:
                score += 3

    # Rule 3: finder-like patterns
    pat1 = [1, 0, 1, 1, 1, 0, 1, 0, 0, 0, 0]
    pat2 = [0, 0, 0, 0, 1, 0, 1, 1, 1, 0, 1]
    for r in range(size):
        row = mat[r]
        for c in range(size - 10):
            seg = row[c : c + 11]
            if seg == pat1 or seg == pat2:
                score += 40
    for c in range(size):
        col = [mat[r][c] for r in range(size)]
        for r in range(size - 10):
            seg = col[r : r + 11]
            if seg == pat1 or seg == pat2:
                score += 40

    # Rule 4: dark ratio balance
    dark = sum(sum(row) for row in mat)
    pct = (dark * 100) // (size * size)
    score += (abs(pct - 50) // 5) * 10
    return score


def build_qr_matrix(text: str) -> list[list[int]]:
    """Return a 2D QR code boolean/int matrix (1 = dark module, 0 = light module)."""
    payload = text.encode("utf-8")
    version = _choose_version(len(payload))
    size = version * 4 + 17
    codewords = _encode_data_codewords(payload, version)

    base = [[0] * size for _ in range(size)]
    is_func = [[False] * size for _ in range(size)]

    def _set_func(r: int, c: int, val: int) -> None:
        if 0 <= r < size and 0 <= c < size:
            base[r][c] = val
            is_func[r][c] = True

    def _draw_finder(r0: int, c0: int) -> None:
        for dr in range(-1, 8):
            for dc in range(-1, 8):
                r, c = r0 + dr, c0 + dc
                if not (0 <= r < size and 0 <= c < size):
                    continue
                if 0 <= dr <= 6 and 0 <= dc <= 6:
                    dist = max(abs(dr - 3), abs(dc - 3))
                    dark = 1 if dist in (0, 1, 3) else 0
                else:
                    dark = 0
                _set_func(r, c, dark)

    _draw_finder(0, 0)
    _draw_finder(0, size - 7)
    _draw_finder(size - 7, 0)

    # Timing patterns
    for i in range(size):
        if not is_func[6][i]:
            _set_func(6, i, 1 if i % 2 == 0 else 0)
        if not is_func[i][6]:
            _set_func(i, 6, 1 if i % 2 == 0 else 0)

    # Alignment patterns
    positions = _ALIGN_POS[version]
    for ar in positions:
        for ac in positions:
            if (ar == 6 and ac == 6) or (ar == 6 and ac == size - 7) or (ar == size - 7 and ac == 6):
                continue
            for dr in range(-2, 3):
                for dc in range(-2, 3):
                    dark = 1 if max(abs(dr), abs(dc)) in (0, 2) else 0
                    _set_func(ar + dr, ac + dc, dark)

    # Dark module + reserve format info areas
    _set_func(size - 8, 8, 1)
    for i in range(9):
        if not is_func[8][i]:
            _set_func(8, i, 0)
        if not is_func[i][8]:
            _set_func(i, 8, 0)
    for i in range(8):
        _set_func(8, size - 1 - i, 0)
    for i in range(7):
        _set_func(size - 1 - i, 8, 0)

    # Version info for V7+
    if version >= 7:
        vbits = _version_bits(version)
        for i in range(18):
            bit = (vbits >> i) & 1
            a = size - 11 + (i % 3)
            b = i // 3
            _set_func(a, b, bit)
            _set_func(b, a, bit)

    # Place data bits in upward/downward 2-column zig-zag
    all_bits = [(cw >> shift) & 1 for cw in codewords for shift in range(7, -1, -1)]
    bit_idx = 0
    col = size - 1
    upward = True
    while col >= 1:
        if col == 6:
            col -= 1
        rows = range(size - 1, -1, -1) if upward else range(size)
        for r in rows:
            for c in (col, col - 1):
                if not is_func[r][c]:
                    base[r][c] = all_bits[bit_idx] if bit_idx < len(all_bits) else 0
                    bit_idx += 1
        upward = not upward
        col -= 2

    def _apply_format(mat: list[list[int]], mask: int) -> None:
        fbits = _format_bits_ecc_l(mask)
        # Around top-left finder
        coords_tl = [
            (8, 0), (8, 1), (8, 2), (8, 3), (8, 4), (8, 5), (8, 7), (8, 8),
            (7, 8), (5, 8), (4, 8), (3, 8), (2, 8), (1, 8), (0, 8),
        ]
        # Split across bottom-left and top-right finders
        coords_other = [
            (size - 1, 8), (size - 2, 8), (size - 3, 8), (size - 4, 8),
            (size - 5, 8), (size - 6, 8), (size - 7, 8),
            (8, size - 8), (8, size - 7), (8, size - 6), (8, size - 5),
            (8, size - 4), (8, size - 3), (8, size - 2), (8, size - 1),
        ]
        for i in range(15):
            bit = (fbits >> (14 - i)) & 1
            r1, c1 = coords_tl[i]
            mat[r1][c1] = bit
            r2, c2 = coords_other[i]
            mat[r2][c2] = bit

    best_mat: list[list[int]] | None = None
    best_score = 10**9
    for mask in range(8):
        cand = [row[:] for row in base]
        for r in range(size):
            for c in range(size):
                if not is_func[r][c] and _mask_cond(mask, r, c):
                    cand[r][c] ^= 1
        _apply_format(cand, mask)
        sc = _penalty(cand)
        if sc < best_score:
            best_score = sc
            best_mat = cand
    assert best_mat is not None
    return best_mat


def qr_svg_data_uri(text: str, *, border: int = 4) -> str:
    """Encode text as an inline SVG data URI (`data:image/svg+xml;base64,...`)."""
    mat = build_qr_matrix(text)
    size = len(mat)
    full = size + border * 2
    rects: list[str] = []
    for r, row in enumerate(mat):
        c = 0
        while c < size:
            if row[c]:
                start = c
                while c < size and row[c]:
                    c += 1
                rects.append(f"M{start + border},{r + border}h{c - start}v1h-{c - start}z")
            else:
                c += 1
    path_d = "".join(rects)
    svg = (
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {full} {full}" '
        f'shape-rendering="crispEdges"><rect width="100%" height="100%" fill="#ffffff"/>'
        f'<path fill="#000000" d="{path_d}"/></svg>'
    )
    b64 = base64.b64encode(svg.encode("utf-8")).decode("ascii")
    return f"data:image/svg+xml;base64,{b64}"
