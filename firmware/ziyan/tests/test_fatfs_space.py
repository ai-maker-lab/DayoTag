"""Run with python3 tests/test_fatfs_space.py SDK_DIR for each patched board SDK."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

# Both boards use the same RT-Thread Elm FatFs settings.
RT_CONFIG = """
#pragma once
typedef void *rt_mutex_t;
#define MICBAND_SF32LB52_RECORDER 1
#define RT_DFS_ELM_REENTRANT 1
#define RT_DFS_ELM_CODE_PAGE 437
#define RT_DFS_ELM_WORD_ACCESS 1
#define RT_DFS_ELM_USE_LFN 3
#define RT_DFS_ELM_LFN_UNICODE 2
#define RT_DFS_ELM_MAX_LFN 255
#define RT_DFS_ELM_DRIVES 2
#define RT_DFS_ELM_MAX_SECTOR_SIZE 4096
"""


def functions(path, *signatures):
    text = path.read_text()
    for signature in signatures:
        start = text.index(signature)
        if signature == "_EXFUN(write,":  # Include both POSIX write declarations.
            start = text.rindex("#if ", 0, start)
        yield text[start:text.index("\n}\n", start) + 3]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sdk_dir", type=Path)
    fat = parser.parse_args().sdk_dir.resolve() / "rtos/rtthread/components/dfs/filesystems/elmfat"
    for name in ("ff.c", "ff.h", "ffconf.h", "diskio.h"):
        if not (fat / name).is_file():
            parser.error(f"Missing SDK file: {fat / name}")

    with tempfile.TemporaryDirectory(prefix="micband-fatfs-") as tmp:
        work = Path(tmp)
        (work / "rtthread.h").write_text("#include <rtdef.h>\n")
        (work / "rtdef.h").write_text(RT_CONFIG)
        fixture = Path(__file__).resolve().with_suffix(".c")
        dfs = fat.parents[1] / "src"
        port = fixture.parents[1] / "src/micband_sf32_platform_port.c"
        (work / "write_paths.inc").write_text("".join([
            *functions(fat / "dfs_elm.c", "static int elm_result_to_dfs(", "int dfs_elm_close(",
                       "int dfs_elm_open(", "int dfs_elm_write("),
            *functions(dfs / "dfs_file.c", "int dfs_file_close(", "int dfs_file_write("),
            *functions(dfs / "dfs_posix.c", "int close(", "_EXFUN(write,"),
            *functions(port, "static int fd_from_file(", "bool micband_sf32_storage_write(",
                       "bool micband_sf32_storage_close("),
        ]))
        exe = work / "fatfs-space"
        subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-I", work, "-I", fat,
                        fixture, fat / "ff.c", "-o", exe], check=True, cwd=work, timeout=30)
        subprocess.run([exe], check=True, cwd=work, timeout=5)
        failed = []
        for case in ("normal", "short", "resume", "full", "io", "timeout", "close", "append"):
            if subprocess.run([exe, case], cwd=work, timeout=5).returncode:
                failed.append(case)
        if failed:
            raise SystemExit("Failed write cases: " + ", ".join(failed))


if __name__ == "__main__":
    main()
