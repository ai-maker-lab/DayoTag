#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

enum {
  MICBAND_ACK_SEEK_SET = 0,
  MICBAND_ACK_SEEK_END = 2,
  MICBAND_ACK_LEDGER_READ_CHUNK_BYTES = 512,
  MICBAND_ACK_LEDGER_MAX_BYTES = 32 * 1024,
  MICBAND_ACK_LEDGER_MAX_READ_CALLS = 128,
};

typedef struct MicbandAckLedgerOps {
  void *context;
  int64_t (*seek)(void *context, int64_t offset, int whence);
  int32_t (*read)(void *context, void *buffer, uint32_t length);
  int32_t (*write)(void *context, const void *buffer, uint32_t length);
  bool (*truncate)(void *context, uint64_t length);
  bool (*sync)(void *context);
  bool (*close)(void *context);
  /* Optional cooperative deadline. A single blocking I/O cannot be preempted.
   * Close and rollback cleanup still run after this returns false. */
  bool (*within_budget)(void *context);
} MicbandAckLedgerOps;

static inline bool micband_ack_name_valid(const char *name) {
  if (!name || !name[0] || strlen(name) >= 64u) return false;
  return strchr(name, '\n') == 0 && strchr(name, '\r') == 0;
}

static inline bool micband_ack_line_matches(const char *line, size_t line_len,
                                             const char *name) {
  return line && name && strlen(name) == line_len &&
         memcmp(line, name, line_len) == 0;
}

static inline bool micband_ack_ledger_finish(MicbandAckLedgerOps *ops,
                                              bool result) {
  if (!ops || !ops->close) return false;
  return ops->close(ops->context) && result;
}

static inline bool micband_ack_ledger_within_budget(MicbandAckLedgerOps *ops) {
  return ops &&
         (!ops->within_budget || ops->within_budget(ops->context));
}

static inline void micband_ack_ledger_rollback(MicbandAckLedgerOps *ops,
                                                uint64_t safe_end) {
  if (!ops || !ops->truncate || !ops->sync) return;
  if (ops->truncate(ops->context, safe_end)) (void)ops->sync(ops->context);
}

/* Append exactly one newline-delimited name. Scan at most 32 KiB in 512-byte
 * chunks, with at most 128 reads including readback. A full/oversized ledger or
 * exhausted read/deadline budget fails closed, never acknowledging an unchecked
 * name. The output also stays within the cap; no rolling eviction can forget a
 * durable ACK. A dirty partial tail is truncated to the last complete line.
 * Any append/readback failure rolls back to that boundary, so the next retry
 * cannot glue a second name onto corrupt bytes. Rollback/close are mandatory
 * cleanup and may outlive the cooperative deadline. */
static inline bool micband_ack_ledger_append_exact(MicbandAckLedgerOps *ops,
                                                    const char *name) {
  if (!ops || !ops->seek || !ops->read || !ops->write || !ops->truncate ||
      !ops->sync || !ops->close || !micband_ack_name_valid(name)) {
    return micband_ack_ledger_finish(ops, false);
  }
  if (!micband_ack_ledger_within_budget(ops)) {
    return micband_ack_ledger_finish(ops, false);
  }
  const int64_t end = ops->seek(ops->context, 0, MICBAND_ACK_SEEK_END);
  if (end < 0 || (uint64_t)end > MICBAND_ACK_LEDGER_MAX_BYTES ||
      !micband_ack_ledger_within_budget(ops) ||
      ops->seek(ops->context, 0, MICBAND_ACK_SEEK_SET) < 0) {
    return micband_ack_ledger_finish(ops, false);
  }

  uint64_t position = 0;
  uint64_t safe_end = 0;
  char line[96];
  size_t line_len = 0;
  bool overflow = false;
  uint32_t read_calls = 0;
  char chunk[MICBAND_ACK_LEDGER_READ_CHUNK_BYTES];
  while (position < (uint64_t)end) {
    if (read_calls >= MICBAND_ACK_LEDGER_MAX_READ_CALLS ||
        !micband_ack_ledger_within_budget(ops)) {
      return micband_ack_ledger_finish(ops, false);
    }
    const uint64_t remaining = (uint64_t)end - position;
    const uint32_t requested = remaining < sizeof(chunk)
                                   ? (uint32_t)remaining
                                   : (uint32_t)sizeof(chunk);
    ++read_calls;
    const int32_t n = ops->read(ops->context, chunk, requested);
    if (n <= 0 || (uint32_t)n > requested ||
        !micband_ack_ledger_within_budget(ops)) {
      return micband_ack_ledger_finish(ops, false);
    }
    for (uint32_t index = 0; index < (uint32_t)n; ++index) {
      const char ch = chunk[index];
      position += 1u;
      if (ch == '\n' || ch == '\r') {
        if (!overflow && micband_ack_line_matches(line, line_len, name)) {
          /* A prior failed sync plus failed rollback may have left this exact
           * complete line in cache. Confirm durability before acknowledging a
           * duplicate; merely reading it and closing is not proof of sync. */
          const bool durable = micband_ack_ledger_within_budget(ops) &&
                               ops->sync(ops->context) &&
                               micband_ack_ledger_within_budget(ops);
          return micband_ack_ledger_finish(ops, durable);
        }
        safe_end = position;
        line_len = 0;
        overflow = false;
      } else if (line_len < sizeof(line)) {
        line[line_len++] = ch;
      } else {
        overflow = true;
      }
    }
  }

  const size_t name_len = strlen(name);
  const uint32_t record_len = (uint32_t)name_len + 1u;
  if (safe_end + record_len > MICBAND_ACK_LEDGER_MAX_BYTES ||
      read_calls >= MICBAND_ACK_LEDGER_MAX_READ_CALLS ||
      !micband_ack_ledger_within_budget(ops)) {
    return micband_ack_ledger_finish(ops, false);
  }
  const bool trimmed_tail = (uint64_t)end != safe_end;
  if (trimmed_tail && !ops->truncate(ops->context, safe_end)) {
    return micband_ack_ledger_finish(ops, false);
  }
  if (!micband_ack_ledger_within_budget(ops) ||
      ops->seek(ops->context, (int64_t)safe_end, MICBAND_ACK_SEEK_SET) < 0) {
    if (trimmed_tail) micband_ack_ledger_rollback(ops, safe_end);
    return micband_ack_ledger_finish(ops, false);
  }
  char record[66];
  memcpy(record, name, name_len);
  record[name_len] = '\n';
  uint32_t written = 0;
  while (written < record_len) {
    if (!micband_ack_ledger_within_budget(ops)) {
      if (trimmed_tail || written > 0u) {
        micband_ack_ledger_rollback(ops, safe_end);
      }
      return micband_ack_ledger_finish(ops, false);
    }
    const int32_t n = ops->write(ops->context, record + written,
                                 record_len - written);
    if (n <= 0 || (uint32_t)n > record_len - written) {
      micband_ack_ledger_rollback(ops, safe_end);
      return micband_ack_ledger_finish(ops, false);
    }
    written += (uint32_t)n;
  }
  if (!micband_ack_ledger_within_budget(ops) || !ops->sync(ops->context) ||
      !micband_ack_ledger_within_budget(ops) ||
      ops->seek(ops->context, (int64_t)safe_end, MICBAND_ACK_SEEK_SET) < 0) {
    micband_ack_ledger_rollback(ops, safe_end);
    return micband_ack_ledger_finish(ops, false);
  }
  char verify[66];
  uint32_t verified = 0;
  while (verified < record_len) {
    if (read_calls >= MICBAND_ACK_LEDGER_MAX_READ_CALLS ||
        !micband_ack_ledger_within_budget(ops)) {
      micband_ack_ledger_rollback(ops, safe_end);
      return micband_ack_ledger_finish(ops, false);
    }
    ++read_calls;
    const int32_t n = ops->read(ops->context, verify + verified,
                                record_len - verified);
    if (n <= 0 || (uint32_t)n > record_len - verified) {
      micband_ack_ledger_rollback(ops, safe_end);
      return micband_ack_ledger_finish(ops, false);
    }
    verified += (uint32_t)n;
  }
  if (memcmp(record, verify, record_len) != 0 ||
      !micband_ack_ledger_within_budget(ops)) {
    micband_ack_ledger_rollback(ops, safe_end);
    return micband_ack_ledger_finish(ops, false);
  }
  return micband_ack_ledger_finish(ops, true);
}
