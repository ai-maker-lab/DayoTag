#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
FW="$ROOT/firmware/ziyan"
DEPS="${MICBAND_FW_DEPS:-${XDG_CACHE_HOME:-$HOME/.cache}/micband-firmware-15.50}"
JOBS="${MICBAND_JOBS:-1}"
CACHE="$DEPS/cache"
TOOLS_ROOT="$DEPS/sifli-tools"
UV_DIR="$DEPS/uv"
UV_CACHE_DIR="$DEPS/uv-cache"
UV_PYTHON_INSTALL_DIR="$DEPS/uv-python"
export UV_CACHE_DIR UV_PYTHON_INSTALL_DIR
export SIFLI_SDK_TOOLS_PATH="$TOOLS_ROOT"
export SOURCE_DATE_EPOCH="${MICBAND_SOURCE_DATE_EPOCH:-1797990278}"
# Use the official SiFli mirror by default for toolchain release assets, since
# GitHub release assets can time out in some networks. Set
# SIFLI_SDK_MIRROR_CHINA=0 to download directly from GitHub/PyPI.
export SIFLI_SDK_MIRROR_CHINA="${SIFLI_SDK_MIRROR_CHINA:-1}"
export TZ=UTC
export PYTHONHASHSEED=0
export LC_ALL=C

SDK_COMMIT="72f76763bc4176b54d054b6acd84a558aa7ee7f3"
BT_COMMIT="12858e151fbc6bb4dab7f6bdb8d951f2e3589340"
SCHEMA_COMMIT="304658c6edd5497211b7d152932327ce6e4450ff"

log() { printf '[build-15.50] %s\n' "$*" >&2; }
die() { printf '[build-15.50] ERROR: %s\n' "$*" >&2; exit 1; }

# Parse command and options before touching any cache directories.
arg_command=""
while [ $# -gt 0 ]; do
  case "$1" in
    --deps)
      [ $# -ge 2 ] || die "--deps 需要参数"
      DEPS="$2"
      shift 2
      ;;
    --deps=*)
      DEPS="${1#*=}"
      shift
      ;;
    --jobs)
      [ $# -ge 2 ] || die "--jobs 需要参数"
      JOBS="$2"
      shift 2
      ;;
    --jobs=*)
      JOBS="${1#*=}"
      shift
      ;;
    -*)
      die "未知参数: $1"
      ;;
    *)
      [ -z "$arg_command" ] || die "多余参数: $1"
      arg_command="$1"
      shift
      ;;
  esac
done
cmd="${arg_command:-build}"
case "$JOBS" in
  ''|*[!0-9]*) die "--jobs 必须是正整数: $JOBS" ;;
esac
CACHE="$DEPS/cache"
TOOLS_ROOT="$DEPS/sifli-tools"
UV_DIR="$DEPS/uv"
UV_CACHE_DIR="$DEPS/uv-cache"
UV_PYTHON_INSTALL_DIR="$DEPS/uv-python"
export UV_CACHE_DIR UV_PYTHON_INSTALL_DIR SIFLI_SDK_TOOLS_PATH="$TOOLS_ROOT"

case "$(uname -s 2>/dev/null || echo unknown)" in
  Darwin) PLATFORM="macos" ;;
  Linux) PLATFORM="linux" ;;
  MINGW*|MSYS*|CYGWIN*) PLATFORM="windows-bash" ;;
  *) PLATFORM="unix" ;;
esac
log "平台: $PLATFORM"

mkdir -p "$DEPS" "$CACHE" "$UV_DIR"

ensure_uv() {
  if command -v uv >/dev/null 2>&1; then
    UV_BIN="$(command -v uv)"
    return 0
  fi
  log "uv 未安装, 自动下载到 $UV_DIR"
  if command -v curl >/dev/null 2>&1; then
    curl -LsSf https://astral.sh/uv/install.sh | env UV_UNMANAGED_INSTALL="$UV_DIR" sh
  elif command -v wget >/dev/null 2>&1; then
    wget -qO- https://astral.sh/uv/install.sh | env UV_UNMANAGED_INSTALL="$UV_DIR" sh
  else
    die "需要 curl 或 wget 以自动下载 uv"
  fi
  if [ -x "$UV_DIR/uv" ]; then
    UV_BIN="$UV_DIR/uv"
  elif [ -x "$UV_DIR/bin/uv" ]; then
    UV_BIN="$UV_DIR/bin/uv"
  else
    die "uv 安装失败"
  fi
  export PATH="$(dirname "$UV_BIN"):$PATH"
}

download() {
  local url="$1" out="$2"
  if [ -s "$out" ]; then
    return 0
  fi
  log "下载 $url"
  mkdir -p "$(dirname "$out")"
  if command -v curl >/dev/null 2>&1; then
    curl -fL --retry 3 --retry-delay 2 -o "$out.part" "$url"
  elif command -v wget >/dev/null 2>&1; then
    wget -qO "$out.part" "$url"
  else
    die "需要 curl 或 wget 下载 $url"
  fi
  mv "$out.part" "$out"
}

fetch_tar() {
  local name="$1" url="$2" dest="$3"
  local archive="$CACHE/$name.tar.gz"
  download "$url" "$archive"
  rm -rf "$dest"
  mkdir -p "$dest"
  log "解压 $name"
  tar -xzf "$archive" --strip-components=1 -C "$dest"
}

apply_patch_file() {
  local sdk_dir="$1" patch_file="$2"
  [ -s "$patch_file" ] || die "找不到 SDK 补丁: $patch_file"
  log "应用 SDK 补丁 $(basename "$patch_file")"
  (
    cd "$sdk_dir"
    if command -v git >/dev/null 2>&1; then
      git apply --check "$patch_file"
      git apply "$patch_file"
    elif command -v patch >/dev/null 2>&1; then
      patch -p1 --dry-run < "$patch_file"
      patch -p1 < "$patch_file"
    else
      die "需要 git 或 patch 来应用 SDK 补丁"
    fi
  )
}

setup_sdk() {
  local board="$1" sdk_dir="$2" patch_file="$3"
  local marker="$sdk_dir/.micband-ready-15.50"
  if [ -f "$marker" ]; then
    log "复用已准备 SDK: $sdk_dir"
    return 0
  fi

  log "准备 $board 的 SiFli SDK ($SDK_COMMIT)"
  fetch_tar "SiFli-SDK-$SDK_COMMIT" \
    "https://github.com/OpenSiFli/SiFli-SDK/archive/$SDK_COMMIT.tar.gz" \
    "$sdk_dir"
  fetch_tar "SiFli-Bluetooth-$BT_COMMIT" \
    "https://github.com/OpenSiFli/SiFli-Bluetooth/archive/$BT_COMMIT.tar.gz" \
    "$sdk_dir/middleware/bluetooth"
  fetch_tar "SiliconSchema-$SCHEMA_COMMIT" \
    "https://github.com/OpenSiFli/SiliconSchema/archive/$SCHEMA_COMMIT.tar.gz" \
    "$sdk_dir/tools/SiliconSchema"

  apply_patch_file "$sdk_dir" "$patch_file"
  log "安装板级文件和第三方库到 SDK"
  "$UV_BIN" run --python 3.13 --no-project python \
    "$FW/scripts/install_custom_board.py" --sdk "$sdk_dir" --board "$board"
  touch "$marker"
}

install_env() {
  local sdk_dir="$1" attempt
  for attempt in 1 2 3; do
    log "安装构建环境 (uv/Python 3.13/工具链, 第 $attempt 次): $sdk_dir"
    if (cd "$sdk_dir" && ./install.sh --profile default); then
      return 0
    fi
    sleep 5
  done
  die "安装构建环境失败: $sdk_dir"
}

prepare_source() {
  local work="$1"
  rm -rf "$work"
  mkdir -p "$work/firmware" "$work/home/.scons/site_scons"
  # Match the original deterministic build: pass SOURCE_DATE_EPOCH into the
  # compiler environment so the version banner timestamp is reproducible.
  printf '%s\n' \
    'import os' \
    'import SCons.Defaults' \
    'SCons.Defaults.ConstructionEnvironment["ENV"]["SOURCE_DATE_EPOCH"] = os.environ["SOURCE_DATE_EPOCH"]' \
    > "$work/home/.scons/site_scons/site_init.py"
  cp -R -p "$FW" "$work/firmware/ziyan"
  rm -rf "$work/firmware/ziyan/project"/build_* \
         "$work/firmware/ziyan/src/lcpu_img.c" \
         "$work/firmware/ziyan/.sconsign.dblite"
}

build_board() {
  local n="$1"
  local board version panel
  if [ "$n" = "1" ]; then
    board="sf32lb52-micband-v1"; version="1.15.50"; panel="jdi"
  else
    board="sf32lb52-micband-v2"; version="2.15.50"; panel=""
  fi
  local sdk_dir="$DEPS/sdk-v${n}"
  local work="$DEPS/work-v${n}"
  local src="$work/firmware/ziyan"
  local out_dir="$ROOT/dist/V${n}-${version}-NON-OTA"

  ensure_uv
  [ -f "$FW/src/micband_version.h" ] || die "找不到 firmware/ziyan/src/micband_version.h"
  grep -q 'MICBAND_FW_VERSION_TAIL ".15.50"' "$FW/src/micband_version.h" \
    || die "版本头不是 .15.50"

  setup_sdk "$board" "$sdk_dir" "$FW/sdk/sifli-dayotag-v${n}.patch"
  install_env "$sdk_dir"
  prepare_source "$work"

  log "编译 V${n} $version ($board)"
  (
    cd "$sdk_dir"
    . ./export.sh --profile default
    cd "$src"
    if [ -n "$panel" ]; then
      python3 "$src/scripts/check_panel_config.py" --panel jdi \
        --file "$sdk_dir/customer/peripherals/jdi387a/jdi387a.c"
    fi
    HOME="$work/home" scons -C "$src/project" --board="$board" \
      --board_search_path="$src/boards" -j"$JOBS"
  )

  local built="$src/project/build_${board}_hcpu/main.bin"
  [ -s "$built" ] || die "编译产物不存在: $built"
  mkdir -p "$out_dir"
  cp "$built" "$out_dir/main.bin"
  cp "$FW/THIRD-PARTY-NOTICES.txt" "$out_dir/THIRD-PARTY-NOTICES.txt"
  log "V${n} 产物: $out_dir/main.bin ($(wc -c < "$out_dir/main.bin") bytes)"
}

sha256_file() {
  if command -v sha256sum >/dev/null 2>&1; then
    sha256sum "$1" | awk '{print $1}'
  elif command -v shasum >/dev/null 2>&1; then
    shasum -a 256 "$1" | awk '{print $1}'
  else
    "$UV_BIN" run --python 3.13 --no-project python -c \
      'import hashlib,sys; print(hashlib.sha256(open(sys.argv[1],"rb").read()).hexdigest())' "$1"
  fi
}

cmd="${cmd:-build}"
case "$cmd" in
  deps)
    ensure_uv
    setup_sdk "sf32lb52-micband-v1" "$DEPS/sdk-v1" "$FW/sdk/sifli-dayotag-v1.patch"
    install_env "$DEPS/sdk-v1"
    setup_sdk "sf32lb52-micband-v2" "$DEPS/sdk-v2" "$FW/sdk/sifli-dayotag-v2.patch"
    install_env "$DEPS/sdk-v2"
    log "依赖已准备到 $DEPS"
    ;;
  v1) build_board 1 ;;
  v2) build_board 2 ;;
  build)
    build_board 1
    build_board 2
    log "完成"
    (
      cd "$ROOT/dist"
      for f in V1-*/main.bin V2-*/main.bin; do
        [ -f "$f" ] || continue
        printf '%s  ./%s\n' "$(sha256_file "$f")" "$f"
      done
    )
    ;;
  clean)
    rm -rf "$ROOT/dist" "$DEPS/work-v1" "$DEPS/work-v2"
    log "已清理构建产物 (保留依赖缓存: $DEPS)"
    ;;
  *)
    die "用法: $0 {deps|v1|v2|build|clean} [--deps DIR] [--jobs N]"
    ;;
esac
