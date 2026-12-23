#!/usr/bin/env python3
"""Install the bundled board files and FlashDB into a SiFli SDK."""
import argparse
import shutil
from pathlib import Path


def is_under(path: Path, root: Path) -> bool:
    try:
        path.resolve().relative_to(root.resolve())
        return True
    except ValueError:
        return False


def replace_dir(source: Path, target: Path, allowed_root: Path) -> None:
    if target.exists() or target.is_symlink():
        if not is_under(target, allowed_root):
            raise SystemExit(f"Refusing to replace unexpected path: {target}")
        if target.is_dir() and not target.is_symlink():
            shutil.rmtree(target)
        else:
            target.unlink()
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copytree(source, target)


def write_utf8_no_bom(path: Path, content: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content, encoding="utf-8", newline="")


def read_text_any(path: Path) -> str:
    data = path.read_bytes()
    if data.startswith(b"\xef\xbb\xbf"):
        data = data[3:]
    return data.decode("utf-8", errors="replace")


SCONSCRIPT = """import os
from building import *

objs = []
cwd = GetCurrentDir()

for item in os.listdir(cwd):
    path = os.path.join(cwd, item)
    if os.path.isfile(os.path.join(path, 'SConscript')):
        objs = objs + SConscript(os.path.join(item, 'SConscript'))

Return('objs')
"""


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--sdk", required=True)
    parser.add_argument("--board", required=True)
    args = parser.parse_args()

    ziyan = Path(__file__).resolve().parents[1]
    sdk = Path(args.sdk).resolve()
    boards_root = sdk / "customer" / "boards"
    external_root = sdk / "external"
    if not boards_root.is_dir():
        raise SystemExit(f"SiFli board directory not found: {boards_root}")
    if not external_root.is_dir():
        raise SystemExit(f"SiFli external directory not found: {external_root}")

    source = ziyan / "boards" / args.board
    if not source.is_dir():
        raise SystemExit(f"Board not found: {source}")
    replace_dir(source, boards_root / args.board, boards_root)

    third_party = ziyan / "third_party" / "sifli_external"
    for package in ("FlashDB",):
        package_source = third_party / package
        if not package_source.is_dir():
            raise SystemExit(f"Missing bundled external package: {package_source}")
        replace_dir(package_source, external_root / package, external_root)

    sconscript = external_root / "SConscript"
    if sconscript.exists() or sconscript.is_symlink():
        if sconscript.is_file() and sconscript.read_bytes().startswith(b"\xef\xbb\xbf"):
            write_utf8_no_bom(sconscript, read_text_any(sconscript))
    else:
        write_utf8_no_bom(sconscript, SCONSCRIPT)

    kconfig = external_root / "Kconfig"
    content = read_text_any(kconfig) if kconfig.exists() else 'menu "External Components"\nendmenu\n'
    required = [
        'source "$SIFLI_SDK/external/FlashDB/Kconfig"',
    ]
    missing = [line for line in required if line not in content]
    if missing:
        insert = "\n".join(missing) + "\n"
        marker = content.lower().rfind("endmenu")
        if marker < 0:
            content = 'menu "External Components"\n' + content.rstrip() + "\n" + insert + "endmenu\n"
        else:
            content = content[:marker] + insert + content[marker:]
        write_utf8_no_bom(kconfig, content)
    elif kconfig.exists() and kconfig.read_bytes().startswith(b"\xef\xbb\xbf"):
        write_utf8_no_bom(kconfig, content)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
