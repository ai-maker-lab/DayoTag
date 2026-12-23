#!/usr/bin/env python3
"""V2 status-update waveform for the GDEH0154E01 panel: parameters and reference encoder.

The firmware computes the 799-byte table for controller register 0x20 at run time
(src/micband_epd_fast_wave.h). This script is the reference: it holds the parameters,
writes them to src/micband_epd_fast_wave_params.h, builds the same table and checks it.
tests/test_epd_fast_wave.py compares both implementations byte for byte.

  python3 scripts/epd_fast_wave.py --check          # checks, then prints a summary
  python3 scripts/epd_fast_wave.py --write-header   # rewrite the parameter header
  python3 scripts/epd_fast_wave.py --dump normal    # hex dump of one table

Table format. The panel specification does not describe register 0x20. The layout used
here follows "E-paper LUT research" by Jonas Niesner, docs/format-s6.md (CC BY 4.0),
https://github.com/jonasniesner/epaper-lut-research. No table or code is taken from it.

  7 header bytes, then 9 blocks of 8 rows of 11 bytes.
  Block 0 is the shared timeline. Block 1 + k drives the pixels whose frame code is k.
  Row: repeat M, level byte A, level byte B, three times of group A, repeat of group A,
       three times of group B, repeat of group B.
  Counts are 8-bit numbers with active-low bits in a fixed scrambled order.
  Each phase has three active-low level bits. Only two of them are used here:
  the negative rail and the positive rail. No bit set means 0 V.

Design. Every parameter below is our own choice; none is taken from another table.
  * Only the two full rails and 0 V are used. The intermediate rails depend on a power
    register the status update does not write, so their charge cannot be accounted for.
  * Every track drives the same number of frames on each rail. The net charge of one
    update is zero, whatever the pixel showed before and whatever comes next.
  * A track first drives away from its target, then towards it, and ends on the target.
  * Shorter tracks are padded with 0 V in front, so all tracks end on the last frame.
  * Pixels that do not change, and the five unused codes, stay at 0 V for the whole update.
  * The six header bytes after the marker are 0. With the register table selected the
    controller is reported to take rails, VCOM and frame rate from its own registers.
    This has not been confirmed on this controller: check it first on a real panel.
Nothing here has been verified on a real panel.
"""
import argparse
import sys
from pathlib import Path

ZERO, NEG, POS = "0", "-", "+"

# (level, frames) in time order, at most three steps per track.
# "white": frame code 1, ends on the negative rail. "black": frame code 2, ends on the positive rail.
PROFILES = {
    # Shows and clears marks. 18 frames.
    "normal": {
        "white": [(POS, 8), (ZERO, 2), (NEG, 8)],
        "black": [(NEG, 8), (POS, 8)],
    },
    # Used when an update only returns marks to a white background. 28 frames.
    "white_erase": {
        "white": [(POS, 12), (ZERO, 4), (NEG, 12)],
        "black": [(NEG, 8), (POS, 8)],
    },
}

TABLE_BYTES = 799
HEADER_BYTES = 7
ROW_BYTES = 11
ROWS = 8
BLOCK_BYTES = ROW_BYTES * ROWS
BLOCKS = 9
STEPS = 3
MAX_STEP_FRAMES = 127      # the third time of a group has seven bits
MAX_TRACK_FRAMES = 120     # keeps one update well under the 2 s refresh wait

# value weight -> bit that is cleared for it
COUNT_BITS = {1: 4, 2: 7, 4: 6, 8: 1, 16: 0, 32: 3, 64: 2, 128: 5}
# phase -> (row byte, bit) of the negative-rail bit and of the positive-rail bit.
# Row bytes are counted from the repeat byte: 0 repeat, 1 levels A, 2 levels B, 3..5 times A.
NEG_BIT = {0: (1, 2), 1: (1, 1), 2: (1, 4)}
POS_BIT = {0: (1, 3), 1: (1, 6), 2: (5, 5)}
TIME_BYTE = {0: 3, 1: 4, 2: 5}
REPEAT_A_BYTE = 6
WHITE_CODE, BLACK_CODE = 1, 2


def encode_count(value):
    if not 0 <= value <= 255:
        raise ValueError(f"count {value} out of range")
    byte = 0xFF
    for weight, bit in COUNT_BITS.items():
        if value & weight:
            byte &= ~(1 << bit) & 0xFF
    return byte


def decode_count(byte, seven_bit=False):
    return sum(weight for weight, bit in COUNT_BITS.items()
               if not (byte >> bit) & 1 and not (seven_bit and bit == 5))


def track_frames(steps):
    return sum(frames for _, frames in steps)


def track_charge(steps):
    return sum(frames * {ZERO: 0, NEG: -1, POS: 1}[level] for level, frames in steps)


def validate(profile):
    for name in ("white", "black"):
        steps = profile[name]
        if not 1 <= len(steps) <= STEPS:
            raise ValueError(f"{name}: one to three steps")
        for level, frames in steps:
            if level not in (ZERO, NEG, POS) or not 0 <= frames <= MAX_STEP_FRAMES:
                raise ValueError(f"{name}: bad step {(level, frames)}")
        if track_charge(steps):
            raise ValueError(f"{name}: frames on the two rails differ")
    total = max(track_frames(profile["white"]), track_frames(profile["black"]))
    if not 1 <= total <= MAX_TRACK_FRAMES:
        raise ValueError(f"total of {total} frames out of range")
    return total


def encode_row(steps):
    row = [0xFF] * ROW_BYTES
    row[0] = encode_count(1)
    row[REPEAT_A_BYTE] = encode_count(1)
    for phase, (level, frames) in enumerate(steps):
        byte = TIME_BYTE[phase]
        # Keep bit 5 of the third time: it is a level bit, not part of the count.
        row[byte] = encode_count(frames) | (0x20 if phase == 2 else 0)
    for phase, (level, frames) in enumerate(steps):
        if level == NEG:
            byte, bit = NEG_BIT[phase]
            row[byte] &= ~(1 << bit) & 0xFF
        elif level == POS:
            byte, bit = POS_BIT[phase]
            row[byte] &= ~(1 << bit) & 0xFF
    return row


def encode_block(steps, total):
    rows = []
    pad = total - track_frames(steps)
    if pad:
        rows.append(encode_row([(ZERO, pad)]))
    if track_frames(steps):
        rows.append(encode_row(steps))
    block = [0xFF] * BLOCK_BYTES
    for index, row in enumerate(rows):
        block[index * ROW_BYTES:(index + 1) * ROW_BYTES] = row
    return block


def build(profile):
    total = validate(profile)
    table = [0xFF] + [0x00] * (HEADER_BYTES - 1)
    for block in range(BLOCKS):
        code = block - 1
        steps = (profile["white"] if code == WHITE_CODE else
                 profile["black"] if code == BLACK_CODE else [])
        table += encode_block(steps, total)
    assert len(table) == TABLE_BYTES
    return bytes(table)


def decode_block(table, block):
    """(level, frames) in time order, read back from the bytes."""
    out = []
    for index in range(ROWS):
        row = table[HEADER_BYTES + block * BLOCK_BYTES + index * ROW_BYTES:][:ROW_BYTES]
        groups = []
        for group in range(2):
            phases = []
            for phase in range(3):
                level_byte = 1 + group
                time_byte = 3 + 4 * group + phase
                neg_bit = (2, 1, 4)[phase]
                pos = (row[time_byte] >> 5) & 1 if phase == 2 else (row[level_byte] >> (3, 6)[phase]) & 1
                weak = (row[level_byte] >> (5, 0, 7)[phase]) & 1
                neg = (row[level_byte] >> neg_bit) & 1
                if not weak:
                    raise ValueError("an intermediate rail is selected")
                if not neg and not pos:
                    raise ValueError("both rails are selected")
                level = NEG if not neg else POS if not pos else ZERO
                phases.append((level, decode_count(row[time_byte], seven_bit=phase == 2)))
            groups.append((decode_count(row[6 + 4 * group]), phases))
        for _ in range(decode_count(row[0])):
            for repeat, phases in groups:
                for _ in range(repeat):
                    out += [step for step in phases if step[1]]
    merged = []
    for level, frames in out:
        if merged and merged[-1][0] == level:
            merged[-1] = (level, merged[-1][1] + frames)
        else:
            merged.append((level, frames))
    return merged


def check_bytes(table):
    """Check the bytes themselves, not the parameters they were built from."""
    if len(table) != TABLE_BYTES:
        raise ValueError("wrong length")
    if table[0] != 0xFF or any(table[1:HEADER_BYTES]):
        raise ValueError("unexpected header")
    if bytes(8) in table:
        raise ValueError("eight zero bytes in a row")
    tracks = [decode_block(table, block) for block in range(BLOCKS)]
    total = track_frames(tracks[0])
    if not 1 <= total <= MAX_TRACK_FRAMES:
        raise ValueError(f"total of {total} frames out of range")
    for block, track in enumerate(tracks):
        if track_frames(track) != total:
            raise ValueError(f"block {block} is {track_frames(track)} frames, not {total}")
        if track_charge(track):
            raise ValueError(f"block {block} is not balanced")
    for block, track in enumerate(tracks):
        code = block - 1
        if code not in (WHITE_CODE, BLACK_CODE) and track != [(ZERO, total)]:
            raise ValueError(f"block {block} must stay at 0 V")
    return total, tracks


def check(profile, table):
    """check_bytes, plus what the shipped profiles must also satisfy."""
    total, tracks = check_bytes(table)
    if total != validate(profile):
        raise ValueError("length differs from the parameters")
    if tracks[1 + WHITE_CODE][-1][0] != NEG or tracks[1 + BLACK_CODE][-1][0] != POS:
        raise ValueError("a track does not end on its target rail")
    return total, tracks


def header_text():
    level = {ZERO: "MICBAND_EPD_WAVE_ZERO", NEG: "MICBAND_EPD_WAVE_NEG", POS: "MICBAND_EPD_WAVE_POS"}

    def track(steps):
        steps = list(steps) + [(ZERO, 0)] * (STEPS - len(steps))
        return "{" + ", ".join(f"{{{level[lv]}, {frames}u}}" for lv, frames in steps) + "}"

    lines = [
        "/* Written by scripts/epd_fast_wave.py --write-header. Change the parameters there. */",
        "#ifndef MICBAND_EPD_FAST_WAVE_PARAMS_H",
        "#define MICBAND_EPD_FAST_WAVE_PARAMS_H",
        "",
    ]
    for name, profile in PROFILES.items():
        total = validate(profile)
        lines += [
            f"/* {total} frames. */",
            f"static const MicbandEpdWaveProfile k_epd_wave_{name} = {{",
            f"  /* white */ {track(profile['white'])},",
            f"  /* black */ {track(profile['black'])},",
            "};",
            "",
        ]
    lines += ["#endif /* MICBAND_EPD_FAST_WAVE_PARAMS_H */", ""]
    return "\n".join(lines)


def header_path():
    return Path(__file__).resolve().parents[1] / "src" / "micband_epd_fast_wave_params.h"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--write-header", action="store_true")
    parser.add_argument("--dump", choices=sorted(PROFILES))
    args = parser.parse_args(argv)
    if args.write_header:
        header_path().write_text(header_text(), encoding="utf-8", newline="\n")
        print(f"wrote {header_path()}")
    if args.dump:
        table = build(PROFILES[args.dump])
        for start in range(0, len(table), 16):
            print(table[start:start + 16].hex(" "))
    if args.check or not (args.write_header or args.dump):
        for name, profile in PROFILES.items():
            total, tracks = check(profile, build(profile))
            names = {ZERO: "zero", NEG: "neg", POS: "pos"}
            show = lambda track: ", ".join(f"{names[level]} {frames}" for level, frames in track)
            print(f"{name}: {total} frames, white [{show(tracks[1 + WHITE_CODE])}], "
                  f"black [{show(tracks[1 + BLACK_CODE])}], net charge 0")
        if header_path().read_text(encoding="utf-8") != header_text():
            print("parameter header is out of date: run --write-header", file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
