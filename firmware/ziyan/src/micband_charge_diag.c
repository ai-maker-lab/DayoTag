#include "micband_charge_diag.h"

#if MICBAND_CHARGE_DIAG_ENABLED

#include "micband_version.h"
#include <rtthread.h>
#include <rthw.h>
#include <dfs_posix.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

/* Diagnostic-only rolling log; this module never scans/prunes the recording
 * directory. Three 128-KiB slots cap its file contents at 384 KiB. No growing
 * index/sidecar file is needed. Highest generation is the active slot; existing
 * active data is appended across reboots rather than removed at startup.
 *
 * CSV schema:
 *   MBCD1,<file generation>
 *   #session,fw=<semver>,build=<date time>,epoch_s=<RTC>,uptime_ms=<start>
 *   #health,uptime_ms=<...>,attempted=<...>,dropped=<...>,io_failures=<...>,
 *           last_error=<...>,retry_ms=<...>
 *   seq,uptime_ms,event,a,b,c
 * seq resets for each #session (boot). A missing sequence denotes RAM queue
 * overflow. Unsigned timestamps/sequence wrap at UINT32_MAX. An interrupted
 * append can leave an incomplete line; each batch begins with a newline and
 * the same seq may be replayed after an I/O failure. Offline readers must skip
 * malformed lines and deduplicate seq within each boot/session, never infer
 * missing key events as proof that no physical press occurred.
 *
 * Worker runs at low priority once per second, writes up to four bounded
 * batches with a yield between them, and synchronizes before each close.
 * Under CPU/storage starvation the delay may exceed
 * one second; last unflushed RAM events are lost on reset/power loss. */
#define DIAG_DIRECTORY "/micband/.charge-diag"
#define DIAG_SLOT_COUNT 3U
#define DIAG_SLOT_BYTES (128U * 1024U)
#define DIAG_QUEUE_CAPACITY 1024U
#define DIAG_BATCH_RECORDS 32U
#define DIAG_PENDING_BYTES 3584U
#define DIAG_WRITE_BYTES 4096U
#define DIAG_WORKER_STACK 6144U

typedef struct DiagRecord {
  uint32_t seq;
  uint32_t tick;
  uint16_t event;
  uint16_t reserved;
  uint32_t a;
  uint32_t b;
  uint32_t c;
} DiagRecord;

static DiagRecord g_diag_queue[DIAG_QUEUE_CAPACITY];
static uint16_t g_diag_head;
static uint16_t g_diag_tail;
static uint16_t g_diag_count;
static uint32_t g_diag_sequence;
static uint32_t g_diag_dropped;
static uint32_t g_diag_saved;
static uint32_t g_diag_io_failures;
static uint32_t g_diag_retry_at;
static uint32_t g_diag_retry_ms = 1000U;
static uint32_t g_diag_slot;
static uint32_t g_diag_generation;
static uint32_t g_diag_file_bytes;
static uint32_t g_diag_pending_records;
static uint32_t g_diag_start_tick;
static uint32_t g_diag_session_epoch_s;
static uint32_t g_diag_last_saved_tick;
static int g_diag_last_error;
static bool g_diag_discovered;
static bool g_diag_new_slot;
static bool g_diag_need_session = true;
static bool g_diag_started;
static size_t g_diag_pending_len;
static char g_diag_pending[DIAG_PENDING_BYTES];
static char g_diag_write[DIAG_WRITE_BYTES];
static struct rt_thread g_diag_thread;
ALIGN(RT_ALIGN_SIZE)
static unsigned char g_diag_stack[DIAG_WORKER_STACK];

void micband_diag_event(uint16_t event, uint32_t a, uint32_t b, uint32_t c) {
  rt_base_t level = rt_hw_interrupt_disable();
  uint32_t seq = ++g_diag_sequence;
  if (g_diag_count == DIAG_QUEUE_CAPACITY) {
    ++g_diag_dropped;
  } else {
    DiagRecord *record = &g_diag_queue[g_diag_head];
    record->seq = seq;
    record->tick = rt_tick_get_millisecond();
    record->event = event;
    record->reserved = 0;
    record->a = a;
    record->b = b;
    record->c = c;
    g_diag_head = (uint16_t)((g_diag_head + 1U) % DIAG_QUEUE_CAPACITY);
    ++g_diag_count;
  }
  rt_hw_interrupt_enable(level);
}

static bool diag_pop(DiagRecord *record) {
  rt_base_t level = rt_hw_interrupt_disable();
  if (!g_diag_count) {
    rt_hw_interrupt_enable(level);
    return false;
  }
  *record = g_diag_queue[g_diag_tail];
  g_diag_tail = (uint16_t)((g_diag_tail + 1U) % DIAG_QUEUE_CAPACITY);
  --g_diag_count;
  rt_hw_interrupt_enable(level);
  return true;
}

static void diag_path(char *path, size_t size, uint32_t slot) {
  snprintf(path, size, DIAG_DIRECTORY "/trace%lu.csv", (unsigned long)slot);
}

/* This SDK's DFS POSIX layer calls rt_set_errno(negative_result), whereas
 * host POSIX uses positive errno. Only normalize ENOENT; genuine I/O errors
 * still stop discovery without touching any existing file. */
static bool diag_missing_path(int error) {
  return error == ENOENT || error == -ENOENT;
}

/* stat/mkdir use DFS's reentrant filesystem implementation. All actual file
 * I/O uses the normal platform wrappers (shared storage lock/circuit breaker).
 * No filesystem operation happens while interrupts are disabled. */
static bool diag_discover(void) {
  struct stat st;
  char path[64];
  bool found = false;
  uint32_t highest = 0;
  if (stat(DIAG_DIRECTORY, &st) != 0) {
    if (!diag_missing_path(errno) || mkdir(DIAG_DIRECTORY, 0) != 0) return false;
  } else if (!S_ISDIR(st.st_mode)) {
    g_diag_last_error = EINVAL;
    return false;
  }
  for (uint32_t slot = 0; slot < DIAG_SLOT_COUNT; ++slot) {
    diag_path(path, sizeof(path), slot);
    if (stat(path, &st) != 0) {
      if (diag_missing_path(errno)) continue;
      return false;
    }
    /* Refuse to overwrite unknown/corrupt contents, including non-regular
     * files, even though these names are reserved to this diagnostic module. */
    if (!S_ISREG(st.st_mode) || st.st_size < 8 || st.st_size > DIAG_SLOT_BYTES) {
      g_diag_last_error = EINVAL;
      return false;
    }
    MicbandSf32File file = {0};
    if (!micband_sf32_storage_open_read(path, &file)) return false;
    char first[40];
    int32_t len = micband_sf32_storage_read(&file, first, sizeof(first) - 1U);
    bool closed = micband_sf32_storage_close(&file);
    if (len < 8 || !closed) return false;
    first[len] = '\0';
    if (strncmp(first, "MBCD1,", 6) != 0) {
      g_diag_last_error = EINVAL;
      return false;
    }
    char *end;
    unsigned long generation = strtoul(first + 6, &end, 10);
    if (end == first + 6 || *end != '\n' || !generation || generation > UINT32_MAX) {
      g_diag_last_error = EINVAL;
      return false;
    }
    if (!found || generation > highest) {
      found = true;
      highest = (uint32_t)generation;
      g_diag_slot = slot;
      g_diag_file_bytes = (uint32_t)st.st_size;
    }
  }
  g_diag_generation = found ? highest : 1U;
  g_diag_new_slot = !found;
  g_diag_discovered = true;
  return true;
}

static void diag_prepare_batch(void) {
  if (g_diag_pending_len) return;
  DiagRecord record;
  g_diag_pending_records = 0;
  while (g_diag_pending_records < DIAG_BATCH_RECORDS && diag_pop(&record)) {
    int n = snprintf(g_diag_pending + g_diag_pending_len,
                     sizeof(g_diag_pending) - g_diag_pending_len,
                     "%lu,%lu,%u,%lu,%lu,%lu\n",
                     (unsigned long)record.seq, (unsigned long)record.tick,
                     (unsigned)record.event, (unsigned long)record.a,
                     (unsigned long)record.b, (unsigned long)record.c);
    /* 6 decimal fields consume <= 64 bytes; 32 * 64 < pending capacity. */
    if (n <= 0 || (size_t)n >= sizeof(g_diag_pending) - g_diag_pending_len) {
      rt_base_t level = rt_hw_interrupt_disable();
      ++g_diag_dropped;
      rt_hw_interrupt_enable(level);
      break;
    }
    g_diag_pending_len += (size_t)n;
    ++g_diag_pending_records;
  }
}

static size_t diag_header(bool new_slot) {
  uint32_t attempted;
  uint32_t dropped;
  rt_base_t level = rt_hw_interrupt_disable();
  attempted = g_diag_sequence;
  dropped = g_diag_dropped;
  rt_hw_interrupt_enable(level);
  size_t len = 0;
  if (new_slot) {
    len = (size_t)snprintf(g_diag_write, sizeof(g_diag_write), "MBCD1,%lu\n",
                           (unsigned long)g_diag_generation);
  }
  if (g_diag_need_session || new_slot) {
    len += (size_t)snprintf(g_diag_write + len, sizeof(g_diag_write) - len,
        "\n#session,fw=%s,build=%s %s,epoch_s=%lu,uptime_ms=%lu\n"
        "#columns,seq,uptime_ms,event,a,b,c\n",
        MICBAND_FW_VERSION, __DATE__, __TIME__,
        (unsigned long)g_diag_session_epoch_s, (unsigned long)g_diag_start_tick);
  }
  len += (size_t)snprintf(g_diag_write + len, sizeof(g_diag_write) - len,
      "\n#health,uptime_ms=%lu,attempted=%lu,dropped=%lu,io_failures=%lu,"
      "last_error=%d,retry_ms=%lu\n",
      (unsigned long)rt_tick_get_millisecond(), (unsigned long)attempted,
      (unsigned long)dropped, (unsigned long)g_diag_io_failures,
      g_diag_last_error, (unsigned long)g_diag_retry_ms);
  return len;
}

static bool diag_flush_batch(void) {
  struct stat st;
  char path[64];
  if (!g_diag_discovered && !diag_discover()) return false;
  diag_path(path, sizeof(path), g_diag_slot);
  if (!g_diag_new_slot) {
    /* Recheck size after any partial write/sync failure. Never assume a failed
     * append wrote zero bytes, or repeated retries could exceed the cap. */
    if (stat(path, &st) != 0 || st.st_size < 0 || st.st_size > DIAG_SLOT_BYTES)
      return false;
    g_diag_file_bytes = (uint32_t)st.st_size;
  }
  size_t header = diag_header(g_diag_new_slot);
  if (g_diag_file_bytes + header + g_diag_pending_len > DIAG_SLOT_BYTES) {
    if (g_diag_generation == UINT32_MAX) return false;
    g_diag_slot = (g_diag_slot + 1U) % DIAG_SLOT_COUNT;
    ++g_diag_generation;
    g_diag_file_bytes = 0;
    g_diag_new_slot = true;
    diag_path(path, sizeof(path), g_diag_slot);
    header = diag_header(true);
  }
  if (header + g_diag_pending_len > sizeof(g_diag_write) ||
      header + g_diag_pending_len > DIAG_SLOT_BYTES) return false;
  memcpy(g_diag_write + header, g_diag_pending, g_diag_pending_len);
  size_t total = header + g_diag_pending_len;
  MicbandSf32File file = {0};
  bool opened = g_diag_new_slot
      ? micband_sf32_storage_open_write(path, &file)
      : micband_sf32_storage_open_append(path, &file);
  if (!opened) return false;
  bool wrote = micband_sf32_storage_write(&file, g_diag_write, total);
  bool synced = wrote && micband_sf32_storage_sync(&file);
  bool closed = micband_sf32_storage_close(&file);
  if (!wrote || !synced || !closed) return false;
  g_diag_new_slot = false;
  g_diag_need_session = false;
  g_diag_file_bytes += (uint32_t)total;
  g_diag_saved += g_diag_pending_records;
  g_diag_pending_len = 0;
  g_diag_pending_records = 0;
  g_diag_last_saved_tick = rt_tick_get_millisecond();
  return true;
}

/* One bounded worker iteration, kept separate for host-side fault injection. */
static void diag_worker_step(void) {
  uint32_t now = rt_tick_get_millisecond();
  if (g_diag_retry_at && (int32_t)(now - g_diag_retry_at) < 0) return;
  diag_prepare_batch();
  if (!g_diag_pending_len && !g_diag_need_session) return;
  errno = 0;
  if (!diag_flush_batch()) {
    ++g_diag_io_failures;
    if (errno) g_diag_last_error = errno;
    g_diag_retry_at = now + g_diag_retry_ms;
    if (g_diag_retry_ms < 30000U) {
      g_diag_retry_ms *= 2U;
      if (g_diag_retry_ms > 30000U) g_diag_retry_ms = 30000U;
    }
    return;
  }
  g_diag_retry_ms = 1000U;
  g_diag_retry_at = 0;
  g_diag_last_error = 0;
}

static void diag_worker(void *parameter) {
  (void)parameter;
  for (;;) {
    rt_thread_mdelay(1000);
    /* Preserve burst evidence without raising this worker above recording.
     * A frame produces about 25 events; drain at most four batches per wake,
     * yielding between them. Backoff still stops immediately on an I/O error. */
    for (unsigned batch = 0; batch < 4; ++batch) {
      diag_worker_step();
      rt_base_t level = rt_hw_interrupt_disable();
      const uint32_t queued = g_diag_count;
      rt_hw_interrupt_enable(level);
      if (g_diag_retry_at || queued == 0) break;
      rt_thread_mdelay(1);
    }
  }
}

void micband_diag_start(void) {
  if (g_diag_started) return;
  g_diag_start_tick = rt_tick_get_millisecond();
  g_diag_session_epoch_s = (uint32_t)(micband_sf32_clock_epoch_ms() / 1000ULL);
  rt_err_t result = rt_thread_init(&g_diag_thread, "mbdiag", diag_worker, RT_NULL,
                                  g_diag_stack, sizeof(g_diag_stack), 29, 10);
  if (result == RT_EOK) result = rt_thread_startup(&g_diag_thread);
  if (result == RT_EOK) {
    g_diag_started = true;
  } else {
    g_diag_last_error = (int)result;
    rt_kprintf("[mbdiag] worker start failed=%d; RAM events retained\n", (int)result);
  }
}

#ifdef RT_USING_FINSH
#include <finsh.h>
static int diagstat(int argc, char **argv) {
  (void)argc; (void)argv;
  rt_base_t level = rt_hw_interrupt_disable();
  uint32_t attempted = g_diag_sequence;
  uint32_t dropped = g_diag_dropped;
  uint32_t queued = g_diag_count;
  rt_hw_interrupt_enable(level);
  /* Each printf must fit RT_CONSOLEBUF_SIZE=128, including maximum counters. */
  rt_kprintf("[mbdiag] fw=%s started=%u\n", MICBAND_FW_VERSION,
             (unsigned)g_diag_started);
  rt_kprintf("[mbdiag] attempted=%lu queued=%lu dropped=%lu saved=%lu\n",
             (unsigned long)attempted, (unsigned long)queued,
             (unsigned long)dropped, (unsigned long)g_diag_saved);
  rt_kprintf("[mbdiag] pending=%lu io_failures=%lu error=%d last_saved_ms=%lu\n",
             (unsigned long)g_diag_pending_records, (unsigned long)g_diag_io_failures,
             g_diag_last_error, (unsigned long)g_diag_last_saved_tick);
  rt_kprintf("[mbdiag] " DIAG_DIRECTORY "/trace[0-2].csv limit=3x128KiB\n");
  rt_kprintf("[mbdiag] active=%lu generation=%lu bytes=%lu (read-only status)\n",
             (unsigned long)g_diag_slot, (unsigned long)g_diag_generation,
             (unsigned long)g_diag_file_bytes);
  return 0;
}
MSH_CMD_EXPORT(diagstat, Show charging diagnostic recorder status without clearing);
#endif

#endif /* MICBAND_CHARGE_DIAG_ENABLED */
