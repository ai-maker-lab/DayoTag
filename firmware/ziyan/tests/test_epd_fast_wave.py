"""The V2 status-update waveform: firmware encoder against the Python reference.

Checks that the C function and scripts/epd_fast_wave.py produce the same bytes, that
every track is charge balanced and all blocks have the same length, that unusable
parameters are refused, and that no byte table is left in the sources.
"""
import importlib.util
import os
import random
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "src"

sys.dont_write_bytecode = True
spec = importlib.util.spec_from_file_location("epd_fast_wave", ROOT / "scripts" / "epd_fast_wave.py")
wave = importlib.util.module_from_spec(spec)
spec.loader.exec_module(wave)

LEVEL = {wave.ZERO: 0, wave.NEG: 1, wave.POS: 2}


def args_for(profile):
    out = []
    for name in ("white", "black"):
        steps = list(profile[name]) + [(wave.ZERO, 0)] * (wave.STEPS - len(profile[name]))
        for level, frames in steps:
            out += [str(LEVEL[level]), str(frames)]
    return out


def random_track(rng):
    """A balanced track of up to three steps, sometimes with a pause or a single empty step."""
    frames = rng.randint(1, 55)
    first, second = rng.choice([(wave.NEG, wave.POS), (wave.POS, wave.NEG)])
    shape = rng.randrange(4)
    if shape == 0:
        return [(first, frames), (second, frames)]
    if shape == 1:
        return [(first, frames), (wave.ZERO, rng.randint(0, 9)), (second, frames)]
    if shape == 2:
        return [(wave.ZERO, rng.randint(0, 9)), (first, frames), (second, frames)]
    return [(first, frames), (second, frames), (wave.ZERO, rng.randint(0, 9))]


def main():
    # 1. The reference tables pass the checks made on the bytes themselves.
    totals = {}
    for name, profile in wave.PROFILES.items():
        table = wave.build(profile)
        totals[name], tracks = wave.check(profile, table)
        assert totals[name] <= wave.MAX_TRACK_FRAMES
        assert all(wave.track_charge(track) == 0 for track in tracks), name
        # A second build is identical: nothing depends on earlier state.
        assert wave.build(profile) == table
    assert set(wave.PROFILES) == {"normal", "white_erase"}
    # The white-erase pass is the stronger one and must not be shorter.
    assert totals["white_erase"] >= totals["normal"]

    # 2. The parameter header is what the script would write.
    header = (SRC / "micband_epd_fast_wave_params.h").read_text(encoding="utf-8")
    assert header == wave.header_text(), "run scripts/epd_fast_wave.py --write-header"

    # 3. The firmware encoder gives the same bytes.
    with tempfile.TemporaryDirectory() as tmp:
        exe = os.path.join(tmp, "epd_fast_wave_host")
        subprocess.run(
            [os.environ.get("CC", "cc"), "-std=c99", "-Wall", "-Wextra", "-Werror", "-I", str(SRC),
             str(ROOT / "tests" / "epd_fast_wave_host.c"), "-o", exe], check=True)

        def firmware(*argv):
            done = subprocess.run([exe, *argv], check=True, capture_output=True, text=True)
            return done.stdout.strip()

        for name, profile in wave.PROFILES.items():
            assert bytes.fromhex(firmware(name)) == wave.build(profile), name
            assert bytes.fromhex(firmware(*args_for(profile))) == wave.build(profile), name

        rng = random.Random(20261223)
        compared = 0
        for _ in range(300):
            profile = {"white": random_track(rng), "black": random_track(rng)}
            got = firmware(*args_for(profile))
            try:
                expected = wave.build(profile)
            except ValueError:
                assert got == "REJECT", profile
                continue
            assert bytes.fromhex(got) == expected, profile
            wave.check_bytes(expected)
            compared += 1
        assert compared > 200, compared

        # 4. Parameters that must be refused by both.
        refused = [
            {"white": [(wave.POS, 8), (wave.NEG, 7)], "black": [(wave.NEG, 8), (wave.POS, 8)]},
            {"white": [(wave.POS, 8), (wave.NEG, 8)], "black": [(wave.POS, 8)]},
            {"white": [(wave.POS, 61), (wave.NEG, 61)], "black": [(wave.NEG, 8), (wave.POS, 8)]},
            {"white": [(wave.ZERO, 0)], "black": [(wave.ZERO, 0)]},
        ]
        for profile in refused:
            assert firmware(*args_for(profile)) == "REJECT", profile
            try:
                wave.build(profile)
            except ValueError:
                pass
            else:
                raise AssertionError(f"reference accepted {profile}")
        # Level 3 does not exist; a step longer than seven bits cannot be stored.
        assert firmware("3", "4", "2", "8", "1", "8", "1", "8", "2", "8", "0", "0") == "REJECT"
        assert firmware("2", "128", "1", "128", "0", "0", "1", "8", "2", "8", "0", "0") == "REJECT"

    # 5. The sources hold parameters, not a table, and nothing reads one from storage.
    fast_ui = (SRC / "micband_epd_fast_ui.inc").read_text(encoding="utf-8")
    assert "micband_epd_wave_build(g_epd_fast_lut, &k_epd_wave_normal)" in fast_ui
    assert "micband_epd_wave_build(g_epd_fast_white_erase, &k_epd_wave_white_erase)" in fast_ui
    assert "storage" not in fast_ui and "epd-charge" not in fast_ui
    for path in sorted(SRC.glob("micband_epd*")):
        text = path.read_text(encoding="utf-8", errors="replace")
        assert not re.search(r"\[\s*799\s*\]\s*=", text), path.name
        assert "epd-charge" not in text, path.name
    for gone in ("micband_epd_fast_bench_profile.h", "micband_epd_wprobe.inc"):
        assert not (SRC / gone).exists(), gone

    print(f"EPD_FAST_WAVE_PASS normal={totals['normal']} white_erase={totals['white_erase']} "
          f"random={compared}")


if __name__ == "__main__":
    sys.exit(main())
