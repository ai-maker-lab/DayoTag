#!/bin/sh
# Execution-only host harness; no SDK build, flash, or device access.
set -eu
wallpaper_test_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
wallpaper_test_tmp=$(mktemp -d "${TMPDIR:-/tmp}/dayotag-wallpaper-host.XXXXXX")
trap 'rm -f "$wallpaper_test_tmp/test_wallpaper_store" "$wallpaper_test_tmp/wallpaper_transfer_functions_under_test.inc" "$wallpaper_test_tmp/wallpaper_path_status_under_test.inc"; rmdir "$wallpaper_test_tmp"' 0
node "$wallpaper_test_dir/wallpaper_host/extract_controls.mjs" \
  "$wallpaper_test_dir/../src/micband_sf32_app.cpp" "$wallpaper_test_tmp"
for wallpaper_test_board in V1 V2; do
  if [ "$wallpaper_test_board" = V2 ]; then
    set -- -DMICBAND_HW_V2
  else
    set --
  fi
  "${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror \
    -fsanitize=address,undefined -fno-omit-frame-pointer "$@" \
    -DMICBAND_WALLPAPER_CONTROL_HOST -I "$wallpaper_test_tmp" \
    -I "$wallpaper_test_dir/wallpaper_host" \
    "$wallpaper_test_dir/test_wallpaper_store.cpp" \
    -o "$wallpaper_test_tmp/test_wallpaper_store"
  printf 'WALLPAPER_STORE_HOST_BOARD %s (shared helper; not physical display acceptance)\n' "$wallpaper_test_board"
  "$wallpaper_test_tmp/test_wallpaper_store"
  rm "$wallpaper_test_tmp/test_wallpaper_store"
done
