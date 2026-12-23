#include "../src/micband_ack_ledger.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <string>
#include <vector>

struct FakeLedger {
  std::string bytes;
  std::string durable_bytes;
  uint64_t position;
  std::vector<int32_t> read_plan;
  size_t read_plan_index;
  uint32_t read_max_bytes;
  int read_calls;
  uint64_t bytes_read;
  uint32_t max_read_request;
  int fail_read_call;
  int corrupt_read_call;
  std::vector<int32_t> write_plan;
  size_t write_plan_index;
  int write_calls;
  int truncate_calls;
  int fail_truncate_call;
  int seek_calls;
  int fail_seek_call;
  int sync_calls;
  int fail_sync_call;
  int close_calls;
  int fail_close_call;
  bool budget_enabled;
  uint32_t elapsed_ms;
  uint32_t budget_ms;
  uint32_t seek_ms;
  uint32_t read_ms;
  uint32_t write_ms;
  uint32_t truncate_ms;
  uint32_t sync_ms;

  FakeLedger()
      : position(0u),
        read_plan_index(0u),
        read_max_bytes(UINT32_MAX),
        read_calls(0),
        bytes_read(0u),
        max_read_request(0u),
        fail_read_call(0),
        corrupt_read_call(0),
        write_plan_index(0u),
        write_calls(0),
        truncate_calls(0),
        fail_truncate_call(0),
        seek_calls(0),
        fail_seek_call(0),
        sync_calls(0),
        fail_sync_call(0),
        close_calls(0),
        fail_close_call(0),
        budget_enabled(false),
        elapsed_ms(0u),
        budget_ms(150u),
        seek_ms(0u),
        read_ms(0u),
        write_ms(0u),
        truncate_ms(0u),
        sync_ms(0u) {}
};

static int64_t fake_seek(void *context, int64_t offset, int whence) {
  FakeLedger *ledger = static_cast<FakeLedger *>(context);
  if (!ledger || offset < 0) return -1;
  ++ledger->seek_calls;
  ledger->elapsed_ms += ledger->seek_ms;
  if (ledger->seek_calls == ledger->fail_seek_call) return -1;
  uint64_t base = 0u;
  if (whence == MICBAND_ACK_SEEK_END) {
    base = ledger->bytes.size();
  } else if (whence != MICBAND_ACK_SEEK_SET) {
    return -1;
  }
  const uint64_t next = base + static_cast<uint64_t>(offset);
  if (next > ledger->bytes.size()) return -1;
  ledger->position = next;
  return static_cast<int64_t>(next);
}

static int32_t fake_read(void *context, void *buffer, uint32_t length) {
  FakeLedger *ledger = static_cast<FakeLedger *>(context);
  if (!ledger || !buffer) return -1;
  ++ledger->read_calls;
  ledger->elapsed_ms += ledger->read_ms;
  ledger->max_read_request = std::max(ledger->max_read_request, length);
  if (ledger->read_calls == ledger->fail_read_call) return -1;
  uint32_t planned_length = std::min(length, ledger->read_max_bytes);
  if (ledger->read_plan_index < ledger->read_plan.size()) {
    const int32_t planned = ledger->read_plan[ledger->read_plan_index++];
    if (planned <= 0 || static_cast<uint32_t>(planned) > length) return planned;
    planned_length = std::min(planned_length, static_cast<uint32_t>(planned));
  }
  const uint64_t available = ledger->bytes.size() - ledger->position;
  const uint32_t amount = static_cast<uint32_t>(
      std::min<uint64_t>(available, static_cast<uint64_t>(planned_length)));
  if (amount == 0u) return 0;
  memcpy(buffer, ledger->bytes.data() + ledger->position, amount);
  if (ledger->read_calls == ledger->corrupt_read_call) {
    static_cast<char *>(buffer)[0] ^= 1;
  }
  ledger->position += amount;
  ledger->bytes_read += amount;
  return static_cast<int32_t>(amount);
}

static int32_t fake_write(void *context, const void *buffer, uint32_t length) {
  FakeLedger *ledger = static_cast<FakeLedger *>(context);
  if (!ledger || !buffer) return -1;
  ++ledger->write_calls;
  ledger->elapsed_ms += ledger->write_ms;
  int32_t planned = static_cast<int32_t>(length);
  if (ledger->write_plan_index < ledger->write_plan.size()) {
    planned = ledger->write_plan[ledger->write_plan_index++];
  }
  if (planned <= 0) return planned;
  const uint32_t amount =
      std::min<uint32_t>(length, static_cast<uint32_t>(planned));
  if (ledger->position + amount > ledger->bytes.size()) {
    ledger->bytes.resize(ledger->position + amount, '\0');
  }
  memcpy(&ledger->bytes[ledger->position], buffer, amount);
  ledger->position += amount;
  return static_cast<int32_t>(amount);
}

static bool fake_truncate(void *context, uint64_t length) {
  FakeLedger *ledger = static_cast<FakeLedger *>(context);
  if (!ledger || length > ledger->bytes.size()) return false;
  ++ledger->truncate_calls;
  ledger->elapsed_ms += ledger->truncate_ms;
  if (ledger->truncate_calls == ledger->fail_truncate_call) return false;
  ledger->bytes.resize(static_cast<size_t>(length));
  if (ledger->position > length) ledger->position = length;
  return true;
}

static bool fake_sync(void *context) {
  FakeLedger *ledger = static_cast<FakeLedger *>(context);
  if (!ledger) return false;
  ++ledger->sync_calls;
  ledger->elapsed_ms += ledger->sync_ms;
  if (ledger->sync_calls == ledger->fail_sync_call) return false;
  ledger->durable_bytes = ledger->bytes;
  return true;
}

static bool fake_close(void *context) {
  FakeLedger *ledger = static_cast<FakeLedger *>(context);
  if (!ledger) return false;
  ++ledger->close_calls;
  return ledger->close_calls != ledger->fail_close_call;
}

static bool fake_within_budget(void *context) {
  FakeLedger *ledger = static_cast<FakeLedger *>(context);
  return ledger && ledger->elapsed_ms <= ledger->budget_ms;
}

static MicbandAckLedgerOps make_ops(FakeLedger *ledger) {
  MicbandAckLedgerOps ops = {};
  ops.context = ledger;
  ops.seek = fake_seek;
  ops.read = fake_read;
  ops.write = fake_write;
  ops.truncate = fake_truncate;
  ops.sync = fake_sync;
  ops.close = fake_close;
  ops.within_budget = ledger->budget_enabled ? fake_within_budget : NULL;
  return ops;
}

static bool append(FakeLedger *ledger, const char *name) {
  ledger->position = 0u;
  ledger->read_plan_index = 0u;
  ledger->write_plan_index = 0u;
  MicbandAckLedgerOps ops = make_ops(ledger);
  return micband_ack_ledger_append_exact(&ops, name);
}

/* Valid complete names fill exactly the requested size, including long-ledger
 * chunk boundaries, without inserting an unterminated tail. */
static std::string complete_ledger(size_t size) {
  std::string bytes;
  while (size > 0u) {
    assert(size >= 2u);
    size_t record_size = std::min<size_t>(size, 64u);
    if (size - record_size == 1u) --record_size;
    bytes += std::string(record_size - 1u, 'o') + "\n";
    size -= record_size;
  }
  return bytes;
}

static void assert_no_mutation(const FakeLedger &ledger,
                               const std::string &original,
                               int expected_sync_calls = 0) {
  assert(ledger.bytes == original);
  assert(ledger.write_calls == 0);
  assert(ledger.truncate_calls == 0);
  assert(ledger.sync_calls == expected_sync_calls);
  assert(ledger.close_calls == 1);
}

static size_t exact_line_count(const std::string &bytes,
                               const std::string &name) {
  const std::string needle = name + "\n";
  size_t count = 0u;
  size_t position = 0u;
  while ((position = bytes.find(needle, position)) != std::string::npos) {
    ++count;
    position += needle.size();
  }
  return count;
}

int main() {
  const char *name = "20261008-120000.opus";
  const std::string complete = std::string(name) + "\n";

  FakeLedger dirty_tail;
  dirty_tail.bytes = "already.opus\n20261008-partial";
  dirty_tail.write_plan.push_back(4);
  dirty_tail.write_plan.push_back(-1);
  assert(!append(&dirty_tail, name));
  assert(dirty_tail.bytes == "already.opus\n");
  dirty_tail.write_plan.clear();
  assert(append(&dirty_tail, name));
  assert(dirty_tail.bytes == "already.opus\n" + complete);
  assert(exact_line_count(dirty_tail.bytes, name) == 1u);

  FakeLedger partial_name;
  partial_name.bytes = "already.opus\n";
  partial_name.write_plan.push_back(5);
  partial_name.write_plan.push_back(-1);
  assert(!append(&partial_name, name));
  assert(partial_name.bytes == "already.opus\n");
  partial_name.write_plan.clear();
  assert(append(&partial_name, name));
  assert(partial_name.bytes == "already.opus\n" + complete);
  assert(exact_line_count(partial_name.bytes, name) == 1u);

  FakeLedger newline_failure;
  newline_failure.write_plan.push_back(static_cast<int32_t>(strlen(name)));
  newline_failure.write_plan.push_back(0);
  assert(!append(&newline_failure, name));
  assert(newline_failure.bytes.empty());
  newline_failure.write_plan.clear();
  assert(append(&newline_failure, name));
  assert(newline_failure.bytes == complete);
  assert(exact_line_count(newline_failure.bytes, name) == 1u);

  FakeLedger short_writes;
  short_writes.write_plan.push_back(2);
  short_writes.write_plan.push_back(3);
  short_writes.write_plan.push_back(4);
  short_writes.write_plan.push_back(64);
  assert(append(&short_writes, name));
  assert(short_writes.bytes == complete);

  FakeLedger sync_failure;
  sync_failure.bytes = "already.opus\n";
  sync_failure.fail_sync_call = 1;
  assert(!append(&sync_failure, name));
  assert(sync_failure.bytes == "already.opus\n");
  sync_failure.fail_sync_call = 0;
  assert(append(&sync_failure, name));
  assert(sync_failure.bytes == "already.opus\n" + complete);
  assert(exact_line_count(sync_failure.bytes, name) == 1u);

  FakeLedger close_failure;
  close_failure.fail_close_call = 1;
  assert(!append(&close_failure, name));
  assert(close_failure.bytes == complete);
  close_failure.fail_close_call = 0;
  assert(append(&close_failure, name));
  assert(close_failure.bytes == complete);
  assert(exact_line_count(close_failure.bytes, name) == 1u);

  FakeLedger duplicate;
  duplicate.bytes = complete;
  assert(append(&duplicate, name));
  assert(duplicate.bytes == complete);
  assert(exact_line_count(duplicate.bytes, name) == 1u);

  const size_t cap = MICBAND_ACK_LEDGER_MAX_BYTES;
  FakeLedger long_ledger;
  long_ledger.bytes = complete_ledger(cap - complete.size());
  assert(append(&long_ledger, name));
  assert(long_ledger.bytes.size() == cap);
  assert(exact_line_count(long_ledger.bytes, name) == 1u);
  assert(long_ledger.read_calls == 65);
  assert(long_ledger.bytes_read == cap);
  assert(long_ledger.max_read_request ==
         MICBAND_ACK_LEDGER_READ_CHUNK_BYTES);
  assert(long_ledger.close_calls == 1);

  FakeLedger full_duplicate;
  full_duplicate.bytes = long_ledger.bytes;
  assert(append(&full_duplicate, name));
  assert_no_mutation(full_duplicate, long_ledger.bytes, 1);
  assert(full_duplicate.read_calls == 64);

  FakeLedger full_ledger;
  full_ledger.bytes = complete_ledger(cap);
  const std::string full_original = full_ledger.bytes;
  assert(!append(&full_ledger, name));
  assert_no_mutation(full_ledger, full_original);
  assert(full_ledger.read_calls == 64);
  assert(full_ledger.bytes_read == cap);

  FakeLedger oversized;
  oversized.bytes = complete + std::string(cap + 1u - complete.size(), 'x');
  const std::string oversized_original = oversized.bytes;
  assert(!append(&oversized, name));
  assert_no_mutation(oversized, oversized_original);
  assert(oversized.read_calls == 0);
  assert(oversized.seek_calls == 1);

  FakeLedger capped_tail;
  capped_tail.bytes = complete_ledger(cap - complete.size()) + "partial";
  assert(append(&capped_tail, name));
  assert(capped_tail.bytes == long_ledger.bytes);
  assert(capped_tail.truncate_calls == 1);
  assert(capped_tail.bytes_read <= cap + complete.size());

  FakeLedger no_tail_capacity;
  no_tail_capacity.bytes = complete_ledger(cap - 8u) + "partial";
  const std::string no_tail_capacity_original = no_tail_capacity.bytes;
  assert(!append(&no_tail_capacity, name));
  assert_no_mutation(no_tail_capacity, no_tail_capacity_original);

  FakeLedger scan_read_budget;
  scan_read_budget.bytes = complete_ledger(2048u);
  scan_read_budget.read_max_bytes = 1u;
  const std::string scan_read_budget_original = scan_read_budget.bytes;
  assert(!append(&scan_read_budget, name));
  assert_no_mutation(scan_read_budget, scan_read_budget_original);
  assert(scan_read_budget.read_calls == MICBAND_ACK_LEDGER_MAX_READ_CALLS);
  assert(scan_read_budget.bytes_read == MICBAND_ACK_LEDGER_MAX_READ_CALLS);

  FakeLedger last_read_duplicate;
  last_read_duplicate.bytes =
      complete_ledger(MICBAND_ACK_LEDGER_MAX_READ_CALLS - complete.size()) +
      complete;
  last_read_duplicate.read_max_bytes = 1u;
  const std::string last_read_original = last_read_duplicate.bytes;
  assert(append(&last_read_duplicate, name));
  assert_no_mutation(last_read_duplicate, last_read_original, 1);
  assert(last_read_duplicate.read_calls == MICBAND_ACK_LEDGER_MAX_READ_CALLS);

  FakeLedger last_scan_read;
  last_scan_read.bytes = complete_ledger(MICBAND_ACK_LEDGER_MAX_READ_CALLS);
  last_scan_read.read_max_bytes = 1u;
  const std::string last_scan_original = last_scan_read.bytes;
  assert(!append(&last_scan_read, name));
  assert_no_mutation(last_scan_read, last_scan_original);
  assert(last_scan_read.read_calls == MICBAND_ACK_LEDGER_MAX_READ_CALLS);

  FakeLedger verify_read_budget;
  verify_read_budget.bytes = complete_ledger(127u);
  verify_read_budget.read_max_bytes = 1u;
  const std::string verify_read_budget_original = verify_read_budget.bytes;
  assert(!append(&verify_read_budget, name));
  assert(verify_read_budget.bytes == verify_read_budget_original);
  assert(verify_read_budget.read_calls == MICBAND_ACK_LEDGER_MAX_READ_CALLS);
  assert(verify_read_budget.write_calls == 1);
  assert(verify_read_budget.truncate_calls == 1);
  assert(verify_read_budget.sync_calls == 2);
  assert(verify_read_budget.close_calls == 1);

  FakeLedger split_duplicate;
  split_duplicate.bytes = complete_ledger(510u) + complete;
  const std::string split_original = split_duplicate.bytes;
  assert(append(&split_duplicate, name));
  assert_no_mutation(split_duplicate, split_original, 1);
  assert(split_duplicate.read_calls == 2);

  FakeLedger split_dirty_tail;
  split_dirty_tail.bytes = complete_ledger(510u) + std::string(name);
  assert(append(&split_dirty_tail, name));
  assert(split_dirty_tail.bytes == split_original);
  assert(exact_line_count(split_dirty_tail.bytes, name) == 1u);

  FakeLedger long_dirty_tail;
  long_dirty_tail.bytes = "already.opus\n" + std::string(1025u, 'x');
  assert(append(&long_dirty_tail, name));
  assert(long_dirty_tail.bytes == "already.opus\n" + complete);
  assert(long_dirty_tail.truncate_calls == 1);

  FakeLedger overflow_line;
  overflow_line.bytes = std::string(600u, 'x') + "\n" + complete;
  const std::string overflow_original = overflow_line.bytes;
  assert(append(&overflow_line, name));
  assert_no_mutation(overflow_line, overflow_original, 1);

  FakeLedger crlf;
  crlf.bytes = "already.opus\r\n" + std::string(name) + "\r\n";
  const std::string crlf_original = crlf.bytes;
  assert(append(&crlf, name));
  assert_no_mutation(crlf, crlf_original, 1);

  FakeLedger scan_failure;
  scan_failure.bytes = complete_ledger(2048u);
  scan_failure.fail_read_call = 2;
  const std::string scan_failure_original = scan_failure.bytes;
  assert(!append(&scan_failure, name));
  assert_no_mutation(scan_failure, scan_failure_original);

  FakeLedger scan_zero;
  scan_zero.bytes = "already.opus\n";
  scan_zero.read_plan.push_back(0);
  const std::string scan_zero_original = scan_zero.bytes;
  assert(!append(&scan_zero, name));
  assert_no_mutation(scan_zero, scan_zero_original);

  FakeLedger scan_overreport;
  scan_overreport.bytes = "already.opus\n";
  scan_overreport.read_plan.push_back(100);
  const std::string scan_overreport_original = scan_overreport.bytes;
  assert(!append(&scan_overreport, name));
  assert_no_mutation(scan_overreport, scan_overreport_original);

  FakeLedger verify_short_reads;
  verify_short_reads.read_plan.push_back(3);
  assert(append(&verify_short_reads, name));
  assert(verify_short_reads.bytes == complete);
  assert(verify_short_reads.read_calls == 2);

  FakeLedger verify_failure;
  verify_failure.fail_read_call = 1;
  assert(!append(&verify_failure, name));
  assert(verify_failure.bytes.empty());
  assert(verify_failure.truncate_calls == 1);
  assert(verify_failure.sync_calls == 2);
  assert(verify_failure.close_calls == 1);

  FakeLedger verify_corruption;
  verify_corruption.corrupt_read_call = 1;
  assert(!append(&verify_corruption, name));
  assert(verify_corruption.bytes.empty());
  assert(verify_corruption.truncate_calls == 1);
  assert(verify_corruption.sync_calls == 2);

  FakeLedger trim_failure;
  trim_failure.bytes = "already.opus\npartial";
  trim_failure.fail_truncate_call = 1;
  const std::string trim_original = trim_failure.bytes;
  assert(!append(&trim_failure, name));
  assert(trim_failure.bytes == trim_original);
  assert(trim_failure.write_calls == 0);
  assert(trim_failure.sync_calls == 0);
  assert(trim_failure.close_calls == 1);

  FakeLedger seek_failure;
  seek_failure.bytes = "already.opus\n";
  seek_failure.fail_seek_call = 3;
  const std::string seek_original = seek_failure.bytes;
  assert(!append(&seek_failure, name));
  assert_no_mutation(seek_failure, seek_original);

  FakeLedger rollback_failure;
  rollback_failure.write_plan.push_back(4);
  rollback_failure.write_plan.push_back(-1);
  rollback_failure.fail_truncate_call = 1;
  assert(!append(&rollback_failure, name));
  assert(rollback_failure.bytes == std::string(name).substr(0u, 4u));
  rollback_failure.fail_truncate_call = 0;
  rollback_failure.write_plan.clear();
  assert(append(&rollback_failure, name));
  assert(rollback_failure.bytes == complete);

  FakeLedger unconfirmed_complete;
  unconfirmed_complete.fail_sync_call = 1;
  unconfirmed_complete.fail_truncate_call = 1;
  assert(!append(&unconfirmed_complete, name));
  assert(unconfirmed_complete.bytes == complete);
  assert(unconfirmed_complete.durable_bytes.empty());
  assert(unconfirmed_complete.write_calls == 1);
  unconfirmed_complete.fail_sync_call = 2;
  unconfirmed_complete.fail_truncate_call = 0;
  assert(!append(&unconfirmed_complete, name));
  assert(unconfirmed_complete.bytes == complete);
  assert(unconfirmed_complete.durable_bytes.empty());
  assert(unconfirmed_complete.write_calls == 1);
  assert(unconfirmed_complete.sync_calls == 2);
  unconfirmed_complete.fail_sync_call = 0;
  assert(append(&unconfirmed_complete, name));
  assert(unconfirmed_complete.bytes == complete);
  assert(unconfirmed_complete.durable_bytes == complete);
  assert(unconfirmed_complete.write_calls == 1);
  assert(unconfirmed_complete.sync_calls == 3);
  assert(unconfirmed_complete.close_calls == 3);
  assert(exact_line_count(unconfirmed_complete.bytes, name) == 1u);

  FakeLedger expired;
  expired.budget_enabled = true;
  expired.elapsed_ms = 151u;
  expired.bytes = "already.opus\npartial";
  const std::string expired_original = expired.bytes;
  assert(!append(&expired, name));
  assert_no_mutation(expired, expired_original);
  assert(expired.seek_calls == 0);

  FakeLedger slow_scan;
  slow_scan.budget_enabled = true;
  slow_scan.read_ms = 100u;
  slow_scan.bytes = complete_ledger(2048u);
  const std::string slow_scan_original = slow_scan.bytes;
  assert(!append(&slow_scan, name));
  assert_no_mutation(slow_scan, slow_scan_original);
  assert(slow_scan.read_calls == 2);
  assert(slow_scan.elapsed_ms == 200u);

  FakeLedger slow_duplicate;
  slow_duplicate.budget_enabled = true;
  slow_duplicate.read_ms = 151u;
  slow_duplicate.bytes = complete;
  assert(!append(&slow_duplicate, name));
  assert_no_mutation(slow_duplicate, complete);

  FakeLedger slow_duplicate_sync;
  slow_duplicate_sync.budget_enabled = true;
  slow_duplicate_sync.sync_ms = 151u;
  slow_duplicate_sync.bytes = complete;
  assert(!append(&slow_duplicate_sync, name));
  assert_no_mutation(slow_duplicate_sync, complete, 1);
  assert(slow_duplicate_sync.durable_bytes == complete);
  assert(slow_duplicate_sync.read_calls == 1);

  FakeLedger slow_seek;
  slow_seek.budget_enabled = true;
  slow_seek.seek_ms = 51u;
  slow_seek.bytes = "already.opus\n";
  const std::string slow_seek_original = slow_seek.bytes;
  assert(!append(&slow_seek, name));
  assert_no_mutation(slow_seek, slow_seek_original);
  assert(slow_seek.seek_calls == 3);

  FakeLedger slow_trim;
  slow_trim.budget_enabled = true;
  slow_trim.truncate_ms = 151u;
  slow_trim.bytes = "already.opus\npartial";
  assert(!append(&slow_trim, name));
  assert(slow_trim.bytes == "already.opus\n");
  assert(slow_trim.write_calls == 0);
  assert(slow_trim.truncate_calls == 2);
  assert(slow_trim.sync_calls == 1);
  assert(slow_trim.close_calls == 1);

  FakeLedger slow_write;
  slow_write.budget_enabled = true;
  slow_write.write_ms = 151u;
  slow_write.write_plan.push_back(4);
  assert(!append(&slow_write, name));
  assert(slow_write.bytes.empty());
  assert(slow_write.write_calls == 1);
  assert(slow_write.truncate_calls == 1);
  assert(slow_write.sync_calls == 1);
  assert(slow_write.close_calls == 1);

  FakeLedger slow_sync;
  slow_sync.budget_enabled = true;
  slow_sync.sync_ms = 151u;
  assert(!append(&slow_sync, name));
  assert(slow_sync.bytes.empty());
  assert(slow_sync.write_calls == 1);
  assert(slow_sync.read_calls == 0);
  assert(slow_sync.truncate_calls == 1);
  assert(slow_sync.sync_calls == 2);
  assert(slow_sync.close_calls == 1);

  FakeLedger slow_verify;
  slow_verify.budget_enabled = true;
  slow_verify.read_ms = 151u;
  assert(!append(&slow_verify, name));
  assert(slow_verify.bytes.empty());
  assert(slow_verify.read_calls == 1);
  assert(slow_verify.truncate_calls == 1);
  assert(slow_verify.sync_calls == 2);

  FakeLedger rollback_sync_failure;
  rollback_sync_failure.fail_sync_call = 2;
  rollback_sync_failure.corrupt_read_call = 1;
  assert(!append(&rollback_sync_failure, name));
  assert(rollback_sync_failure.bytes.empty());
  assert(rollback_sync_failure.sync_calls == 2);
  assert(rollback_sync_failure.close_calls == 1);

  FakeLedger deadline_boundary;
  deadline_boundary.budget_enabled = true;
  deadline_boundary.read_ms = 150u;
  assert(append(&deadline_boundary, name));
  assert(deadline_boundary.bytes == complete);

  FakeLedger max_name;
  const std::string longest_name(63u, 'n');
  max_name.read_max_bytes = 1u;
  assert(append(&max_name, longest_name.c_str()));
  assert(max_name.bytes == longest_name + "\n");
  assert(max_name.read_calls == 64);

  const char *invalid_names[] = {NULL, "", "bad\nname", "bad\rname"};
  for (size_t index = 0u; index < sizeof(invalid_names) / sizeof(*invalid_names);
       ++index) {
    FakeLedger invalid;
    assert(!append(&invalid, invalid_names[index]));
    assert_no_mutation(invalid, "");
    assert(invalid.seek_calls == 0);
  }
  FakeLedger too_long_name;
  assert(!append(&too_long_name, std::string(64u, 'n').c_str()));
  assert_no_mutation(too_long_name, "");

  printf("ACK_LEDGER_BOUNDED_PASS cap=%u chunk=%u reads_max=%u "
         "long_append_reads=%d long_duplicate_reads=%d\n",
         MICBAND_ACK_LEDGER_MAX_BYTES, MICBAND_ACK_LEDGER_READ_CHUNK_BYTES,
         MICBAND_ACK_LEDGER_MAX_READ_CALLS, long_ledger.read_calls,
         full_duplicate.read_calls);
  puts("ACK_LEDGER_HOST_PASS");
  return 0;
}
