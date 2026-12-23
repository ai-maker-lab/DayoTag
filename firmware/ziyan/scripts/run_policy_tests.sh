#!/bin/sh
set -eu

repo_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
out_dir=${TMPDIR:-/tmp}/dayotag-policy-tests
mkdir -p "$out_dir"
python3 "$repo_dir/tests/test_record_write.py"
python3 "$repo_dir/tests/test_sync_checkpoint.py"
if [ "$#" -eq 0 ]; then
  echo "SKIP test_fatfs_space.py: pass the patched SDK directory for each board to test." >&2
fi
for sdk_dir in "$@"; do
  python3 "$repo_dir/tests/test_fatfs_space.py" "$sdk_dir"
done
python3 "$repo_dir/tests/test_sync_now_handoff.py"
python3 "$repo_dir/tests/test_file_spans.py"
python3 "$repo_dir/tests/test_pending_audio_scan.py"
python3 "$repo_dir/tests/test_storage_prune.py"
python3 "$repo_dir/tests/test_storage_clear.py"
python3 "$repo_dir/tests/test_transfer_progress.py"
python3 "$repo_dir/tests/test_epd_link_warning.py"
python3 "$repo_dir/tests/test_epd_fast_wave.py"
c++ -std=c++11 -Wall -Wextra -Werror \
  "$repo_dir/tests/test_button_pairing_policy.cpp" \
  -o "$out_dir/test_button_pairing_policy"
"$out_dir/test_button_pairing_policy"
c++ -std=c++11 -Wall -Wextra -Werror \
  "$repo_dir/tests/test_status_protocol.cpp" \
  -o "$out_dir/test_status_protocol"
"$out_dir/test_status_protocol"
c++ -std=c++11 -Wall -Wextra -Werror \
  "$repo_dir/tests/test_control_reply_protocol.cpp" \
  -o "$out_dir/test_control_reply_protocol"
"$out_dir/test_control_reply_protocol"
c++ -std=c++11 -Wall -Wextra -Werror \
  "$repo_dir/tests/test_night_config.cpp" \
  -o "$out_dir/test_night_config"
"$out_dir/test_night_config"
c++ -std=c++11 -Wall -Wextra -Werror \
  "$repo_dir/tests/test_night_wake.cpp" \
  -o "$out_dir/test_night_wake"
"$out_dir/test_night_wake"
c++ -std=c++11 -Wall -Wextra -Werror \
  "$repo_dir/tests/test_storage_clear_policy.cpp" \
  -o "$out_dir/test_storage_clear_policy"
"$out_dir/test_storage_clear_policy"
c++ -std=c++11 -Wall -Wextra -Werror \
  "$repo_dir/tests/test_ack_ledger.cpp" \
  -o "$out_dir/test_ack_ledger"
"$out_dir/test_ack_ledger"
c++ -std=c++11 -Wall -Wextra -Werror \
  "$repo_dir/tests/test_device_id.cpp" \
  -o "$out_dir/test_device_id"
"$out_dir/test_device_id"
python3 "$repo_dir/tests/test_idle_power.py"
python3 "$repo_dir/tests/test_capture_consent.py"
cc -std=c99 -Wall -Wextra -Werror "$repo_dir/tests/test_link_policy.c" -o "$out_dir/test_link_policy"
"$out_dir/test_link_policy"
python3 "$repo_dir/tests/test_adv_tier.py"
python3 "$repo_dir/tests/test_recording_hour.py"
