"""Exercise the application and both audio ports with a synchronous RT-Thread double."""
from pathlib import Path
import re
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
src = root / "src"
host = root / "tests" / "capture_host.cpp"
port = (src / "micband_sf32_platform_port.c").read_text()
auth = (src / "micband_sf32_auth.c").read_text()
app = (src / "micband_sf32_app.cpp").read_text()


def function(source, name):
    match = re.search(r"^(?:static )?\w+ " + name + r"\([^;]*?\) \{.*?^\}", source, re.M | re.S)
    assert match, name
    return match.group() + "\n"


OPUS_STUB = r'''
#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef int32_t opus_int32;
typedef struct OpusEncoder OpusEncoder;
#define OPUS_OK 0
#define OPUS_APPLICATION_VOIP 2048
#define OPUS_SET_BITRATE(x) (4002)
#define OPUS_SET_VBR(x) (4006)
#define OPUS_SET_COMPLEXITY(x) (4010)
#define OPUS_SET_SIGNAL(x) (4024)
#define OPUS_SET_LSB_DEPTH(x) (4036)
#define OPUS_SET_DTX(x) (4016)
#define OPUS_SET_INBAND_FEC(x) (4012)
#define OPUS_SET_PACKET_LOSS_PERC(x) (4014)
#define OPUS_SET_MAX_BANDWIDTH(x) (4004)
#define OPUS_SET_EXPERT_FRAME_DURATION(x) (4042)
#define OPUS_GET_LOOKAHEAD(x) (4027)
#define OPUS_SIGNAL_VOICE 3001
#define OPUS_BANDWIDTH_WIDEBAND 1103
#define OPUS_FRAMESIZE_20_MS 5004
OpusEncoder *opus_encoder_create(opus_int32, int, int, int *);
int opus_encoder_ctl(OpusEncoder *, int, ...);
int opus_encode(OpusEncoder *, const int16_t *, int, unsigned char *, opus_int32);
void opus_encoder_destroy(OpusEncoder *);
#ifdef __cplusplus
}
#endif
'''


def audio_port():
    constants = re.findall(r"^#define MICBAND_(?:AUDIO|MIC)_.*", port, re.M)
    end = port.index("} MicbandAudioEnv;") + len("} MicbandAudioEnv;")
    env = port[port.rindex("typedef struct {", 0, end):end]
    return "\n".join(constants + [env, "static MicbandAudioEnv g_audio;"]) + "\n" + "".join(
        function(port, name) for name in [
            "micband_audio_rx_indicate", "micband_audio_thread",
            "micband_audio_launch", "micband_audio_wait_thread_exit", "micband_audio_stop_streams",
            "micband_audio_cleanup",
            "audio_pause_locked", "audio_resume_locked", "audio_start_locked", "audio_lock",
            "micband_sf32_audio_pause", "micband_sf32_audio_resume",
            "micband_sf32_audio_start", "micband_sf32_audio_stop",
        ])


with tempfile.TemporaryDirectory() as temp:
    out = Path(temp)
    for header in ["rtconfig", "rtthread", "rthw", "mem_section", "webrtc_vad"]:
        (out / (header + ".h")).touch()
    (out / "opus.h").write_text(OPUS_STUB)
    (out / "audio.inc").write_text(audio_port())
    (out / "token.inc").write_text("".join(function(auth, name) for name in [
        "micband_auth_to_hex", "micband_hex_nibble", "micband_auth_from_hex",
        "micband_auth_hex_equal"]))
    (out / "app.inc").write_text(app)
    original = (src / "micband_version.h").read_bytes()
    tail_match = re.search(rb'^#define MICBAND_FW_VERSION_TAIL "(\.[0-9]+\.[0-9]+)"', original, re.M)
    assert tail_match
    tail = tail_match.group(1)
    prepared = original
    cases = [(1, "1.20.0", False), (2, "2.0.1", False),
             (1, "1.14.0", True), (2, "2.0.1", True),
             (1, "1.20.1", False), (2, "2.0.2", False), (2, "2.0.2", True)]
    for board, version, legacy in cases + [(1, None, False), (2, None, False), (2, None, True)]:
        binary = out / "test"
        if version is None:
            version = str(board) + tail.decode()
            (out / "micband_version.h").write_bytes(prepared)
        else:
            (out / "micband_version.h").write_bytes(re.sub(
                rb'(#define MICBAND_FW_VERSION_TAIL )".*"', rb'\1"' + version[1:].encode() + b'"',
                original))
        subprocess.run(["c++", "-std=c++17", "-ffunction-sections", "-fdata-sections",
                        "-Wl,--gc-sections", "-I", str(out), "-I", str(src),
                        f'-DTEST_EXPECTED_VERSION="{version}"',
                        *(["-DMICBAND_HW_V2"] if board == 2 else []),
                        *(["-DTEST_CODE_PAIRING"] if legacy else []),
                        str(host), "-o", str(binary)], check=True, timeout=30)
        if board == 1 and not legacy:
            subprocess.run([binary, "reset-during-prompt"], check=True, timeout=5)
        for scenario in ["unbound", "bound", "pending", "malformed", "unlink-error",
                         "commit-error", "pending-error", "invalid", "short", "stop-error",
                         "read-error", "status-error", "repair-readonly",
                         "reset-before-mount", "reset-before-mount-readonly"]:
            subprocess.run([binary, scenario], check=True, timeout=5)
        for scenario in ["repair-immediate", "repair-busy", "repair-stop-error",
                         "repair-marker-error", "repair-unlink-error",
                         "repair-cancel", "repair-disconnect", "repair-timeout",
                         "repair-write-error", "repair-commit-error", "repair-notify-error",
                         "repair-success", "reset-before-commit", "reset-after-commit",
                         "repair-start", "repair-resume"]:
            try:
                card = subprocess.run([binary, scenario], stdout=subprocess.PIPE, check=True, timeout=5)
                reboot = "restart-paired" if scenario == "repair-success" else "restart-closed"
                subprocess.run([binary, reboot], input=card.stdout, check=True, timeout=5)
            except subprocess.SubprocessError as error:
                raise AssertionError(f"reboot failure: {version}, {scenario}, legacy={legacy}") from error
        print(f"capture consent {version} {'code' if legacy else 'button'} OK")
