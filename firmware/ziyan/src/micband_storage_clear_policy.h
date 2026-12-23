#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef bool (*MicbandStoragePathOperation)(const char *path, void *context);

/* Precise transfer quarantines may be reset only when no recording survived.
 * A partially failed clear must keep them so its surviving exact identities do
 * not immediately re-enter the sync queue. */
static inline bool micband_storage_clear_may_reset_quarantine(
    bool clear_completed, uint32_t failed_files) {
  return clear_completed && failed_files == 0u;
}

/* Audio is the ownership anchor. Never remove its transfer metadata unless the
 * audio unlink succeeds; a failed audio unlink must remain rediscoverable. */
static inline bool micband_storage_remove_recording_set(
    const char *audio_path,
    const char *start_path,
    const char *crc_path,
    MicbandStoragePathOperation remove_path,
    void *context,
    bool *audio_removed) {
  if (audio_removed) *audio_removed = false;
  if (!audio_path || !start_path || !crc_path || !remove_path) return false;
  if (!remove_path(audio_path, context)) return false;
  if (audio_removed) *audio_removed = true;
  const bool start_ok = remove_path(start_path, context);
  const bool crc_ok = remove_path(crc_path, context);
  return start_ok && crc_ok;
}

/* A sidecar is orphaned only when its exact basename audio no longer exists. */
static inline bool micband_storage_remove_orphan_sidecar(
    const char *audio_path,
    const char *sidecar_path,
    MicbandStoragePathOperation path_exists,
    MicbandStoragePathOperation remove_path,
    void *context,
    bool *removed) {
  if (removed) *removed = false;
  if (!audio_path || !sidecar_path || !path_exists || !remove_path) return false;
  if (path_exists(audio_path, context)) return true;
  const bool ok = remove_path(sidecar_path, context);
  if (ok && removed) *removed = true;
  return ok;
}
