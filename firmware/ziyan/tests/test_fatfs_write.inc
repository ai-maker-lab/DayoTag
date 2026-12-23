// One open descriptor. Keep SDK write/close symbols private to the fixture.
#include <errno.h>
#include <fcntl.h>
#ifndef O_DIRECTORY
#define O_DIRECTORY 0x10000
#endif
#define write sdk_write
#define close sdk_close
#define FT_REGULAR 0
#define FT_DIRECTORY 2
#define DFS_F_OPEN 0x01000000
#define RT_NULL NULL
#define RT_EOK 0
#define RT_ASSERT assert
#define rt_kprintf(...) ((void)0)
#define rt_snprintf snprintf

struct dfs_filesystem { void *data; };
struct dfs_fd;
struct ops {
  int (*close)(struct dfs_fd *);
  int (*write)(struct dfs_fd *, const void *, size_t);
};
static struct dfs_fd {
  int type, flags;
  char *path;
  void *data;
  const struct ops *fops;
  FSIZE_t pos, size;
} slot;
static int refs, allocations, error;
static void *rt_malloc(size_t n) { ++allocations; return malloc(n); }
static void rt_free(void *p) { if (p) --allocations; free(p); }
static void rt_set_errno(int n) { error = n; }
static struct dfs_fd *fd_get(int fd) { assert(fd == 0 && refs == 1); ++refs; return &slot; }
static void fd_put(struct dfs_fd *d) { assert(d == &slot && refs > 0); --refs; }

typedef struct { void *impl; } MicbandSf32File;
static MicbandSf32File handle;
static bool locked;
static bool storage_lock(int why) { assert(!locked && (why == 4 || why == 8)); locked = true; return true; }
static void storage_unlock(void) { assert(locked); locked = false; }
static bool storage_breaker_blocked(void) { return false; }
static void storage_note_result(bool ok) { (void)ok; }
#include <write_paths.inc>

static BYTE payload[2 * SECTOR];
static int calls;
static bool resume;
static int observe_write(struct dfs_fd *d, const void *p, size_t n) {
  ++calls;
  assert(locked && calls <= 2);
  if (calls == 2) assert(p == payload + SECTOR && n == SECTOR);
  int result = dfs_elm_write(d, p, n);
  if (result > 0 && (size_t)result < n) {
    assert(result == SECTOR && n == sizeof(payload));
    if (resume) assert(f_unlink("0:/FILL.BIN") == FR_OK);
  }
  return result;
}

static int open_file(int flags) {
  static const struct ops ops = {dfs_elm_close, observe_write};
  static struct dfs_filesystem volume = {&fs};
  assert(!refs && !allocations && !held && !locked);
  slot = (struct dfs_fd){.type = FT_REGULAR, .flags = O_RDWR | flags, .data = &volume, .fops = &ops};
  slot.path = rt_malloc(sizeof("/TEST.BIN"));
  strcpy(slot.path, "/TEST.BIN");
  int rc = dfs_elm_open(&slot);
  if (rc < 0) rt_free(slot.path);
  else {
    slot.flags |= DFS_F_OPEN;
    refs = 1;
    handle.impl = (void *)1;
  }
  return rc;
}

static void readback(size_t len) {
  FIL f;
  UINT got;
  BYTE out[sizeof(payload)];
  assert(f_open(&f, "0:/TEST.BIN", FA_READ) == FR_OK && f_size(&f) == len);
  assert(f_read(&f, out, len, &got) == FR_OK && got == len && !memcmp(out, payload, len));
  assert(f_close(&f) == FR_OK);
}

static void write_sectors(int expected_calls, int expected_error, size_t end) {
  assert(micband_sf32_storage_write(&handle, payload, sizeof(payload)) == !expected_error);
  assert(error == expected_error && calls == expected_calls && !locked && !held);
  assert(slot.pos == end && slot.size == end);
}

static int check_write(const char *name) {
  bool full = !strcmp(name, "full"), partial = !strcmp(name, "short");
  bool io = !strcmp(name, "io"), flush = !strcmp(name, "close"), append = !strcmp(name, "append");
  resume = !strcmp(name, "resume");
  DWORD room = full ? 0 : partial ? 1 : 2;
  prepare(room, room);
  memset(payload, 'A', SECTOR);
  memset(payload + SECTOR, 'B', SECTOR);
  if (resume) {
    // Leave one free cluster, then reclaim the other between real write calls.
    FIL f;
    UINT n;
    assert(f_open(&f, "0:/FILL.BIN", FA_CREATE_NEW | FA_WRITE) == FR_OK);
    assert(f_write(&f, payload, SECTOR, &n) == FR_OK && n == SECTOR && f_close(&f) == FR_OK);
  }
  assert(open_file(O_CREAT) == 0);
  if (flush || append) {
    assert(micband_sf32_storage_write(&handle, payload, 1) && slot.pos == 1);
    if (flush) bad_write = fs.database + 1;  // First data sector, buffered until close.
  } else if (io) {
    bad_write = fs.database + 2;  // Second data sector, after a committed prefix.
    write_sectors(1, -EIO, SECTOR);
    assert(!memcmp(media + (fs.database + 1) * SECTOR, payload, SECTOR));
  } else if (!strcmp(name, "timeout")) {
    deny_lock = 1;
    write_sectors(1, -1, 0);
    deny_lock = 0;
  } else if (full) write_sectors(1, -ENOSPC, 0);
  else if (partial) write_sectors(2, -ENOSPC, SECTOR);
  else if (resume) write_sectors(2, 0, sizeof(payload));
  else {
    assert(!strcmp(name, "normal"));
    assert(dfs_elm_write(&slot, payload, 0) == 0);
    write_sectors(1, 0, sizeof(payload));
  }
  assert(micband_sf32_storage_close(&handle) == !flush);
  assert(bad_write == -1 && (!flush || error == -EIO));
  assert(!refs && !allocations && !handle.impl && !slot.path && !locked && !held);
  if (!flush && !io) readback(slot.pos);
  if (append) {
    deny_nth = 2;  // f_open succeeds, f_lseek times out.
    assert(open_file(O_APPEND) < 0 && !deny_nth && slot.size == 1 && !allocations);
    readback(1);
    assert(open_file(O_APPEND) == 0 && slot.pos == 1);
    calls = 0;
    payload[1] = 'C';
    assert(micband_sf32_storage_write(&handle, payload + 1, 1));
    assert(micband_sf32_storage_close(&handle));
    readback(2);
  }
  assert(!refs && !allocations && !locked && f_unmount("0:") == FR_OK && !held);
  printf("PASS FatFs write %s\n", name);
  return 0;
}
#undef close
#undef write
