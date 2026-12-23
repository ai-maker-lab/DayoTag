#include "../src/micband_storage_clear_policy.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include <set>
#include <string>
#include <vector>

struct FakeStorage {
  std::set<std::string> existing;
  std::set<std::string> failed_removes;
  std::vector<std::string> remove_calls;
};

static bool fake_exists(const char *path, void *context) {
  FakeStorage *storage = static_cast<FakeStorage *>(context);
  return storage && path && storage->existing.count(path) != 0u;
}

static bool fake_remove(const char *path, void *context) {
  FakeStorage *storage = static_cast<FakeStorage *>(context);
  if (!storage || !path) return false;
  storage->remove_calls.push_back(path);
  if (storage->failed_removes.count(path) != 0u) return false;
  return storage->existing.erase(path) == 1u;
}

static void assert_call(const FakeStorage &storage, size_t index,
                        const char *expected) {
  assert(index < storage.remove_calls.size());
  assert(storage.remove_calls[index] == expected);
}

int main() {
  assert(micband_storage_clear_may_reset_quarantine(true, 0u));
  assert(!micband_storage_clear_may_reset_quarantine(false, 0u));
  assert(!micband_storage_clear_may_reset_quarantine(true, 1u));

  const char *audio = "/micband/20261008.opus";
  const char *start = "/micband/20261008.start";
  const char *crc = "/micband/20261008.crc";

  FakeStorage audio_failure;
  audio_failure.existing.insert(audio);
  audio_failure.existing.insert(start);
  audio_failure.existing.insert(crc);
  audio_failure.failed_removes.insert(audio);
  bool audio_removed = true;
  assert(!micband_storage_remove_recording_set(
      audio, start, crc, fake_remove, &audio_failure, &audio_removed));
  assert(!audio_removed);
  assert(audio_failure.remove_calls.size() == 1u);
  assert_call(audio_failure, 0u, audio);
  assert(audio_failure.existing.count(audio) == 1u);
  assert(audio_failure.existing.count(start) == 1u);
  assert(audio_failure.existing.count(crc) == 1u);

  FakeStorage sidecar_failure;
  sidecar_failure.existing.insert(audio);
  sidecar_failure.existing.insert(start);
  sidecar_failure.existing.insert(crc);
  sidecar_failure.failed_removes.insert(start);
  audio_removed = false;
  assert(!micband_storage_remove_recording_set(
      audio, start, crc, fake_remove, &sidecar_failure, &audio_removed));
  assert(audio_removed);
  assert(sidecar_failure.remove_calls.size() == 3u);
  assert_call(sidecar_failure, 0u, audio);
  assert_call(sidecar_failure, 1u, start);
  assert_call(sidecar_failure, 2u, crc);
  assert(sidecar_failure.existing.count(audio) == 0u);
  assert(sidecar_failure.existing.count(start) == 1u);
  assert(sidecar_failure.existing.count(crc) == 0u);

  FakeStorage success;
  success.existing.insert(audio);
  success.existing.insert(start);
  success.existing.insert(crc);
  audio_removed = false;
  assert(micband_storage_remove_recording_set(
      audio, start, crc, fake_remove, &success, &audio_removed));
  assert(audio_removed);
  assert(success.existing.empty());
  assert(success.remove_calls.size() == 3u);

  FakeStorage not_orphaned;
  not_orphaned.existing.insert(audio);
  not_orphaned.existing.insert(start);
  bool removed = true;
  assert(micband_storage_remove_orphan_sidecar(
      audio, start, fake_exists, fake_remove, &not_orphaned, &removed));
  assert(!removed);
  assert(not_orphaned.remove_calls.empty());
  assert(not_orphaned.existing.count(start) == 1u);

  FakeStorage orphaned;
  orphaned.existing.insert(start);
  removed = false;
  assert(micband_storage_remove_orphan_sidecar(
      audio, start, fake_exists, fake_remove, &orphaned, &removed));
  assert(removed);
  assert(orphaned.remove_calls.size() == 1u);
  assert_call(orphaned, 0u, start);
  assert(orphaned.existing.empty());

  FakeStorage orphan_remove_failure;
  orphan_remove_failure.existing.insert(start);
  orphan_remove_failure.failed_removes.insert(start);
  removed = true;
  assert(!micband_storage_remove_orphan_sidecar(
      audio, start, fake_exists, fake_remove, &orphan_remove_failure,
      &removed));
  assert(!removed);
  assert(orphan_remove_failure.existing.count(start) == 1u);

  puts("STORAGE_CLEAR_POLICY_HOST_PASS");
  return 0;
}
