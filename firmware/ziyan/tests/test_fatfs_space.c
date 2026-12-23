// The SDK's FatFs talks only to this RAM disk. No device or host file I/O.
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ff.h>
#include <diskio.h>

#if defined(NDEBUG) || !FF_FS_REENTRANT
#error This test requires assertions and volume locking.
#endif

// 96 MiB logical volume. Only the boot area, one FAT and the first few data clusters are accessed.
enum { SECTOR = 512, PER_MIB = 1024 * 1024 / SECTOR, FSINFO_FREE_COUNT = SECTOR + 488 };
static BYTE media[1024 * 1024];
static FATFS fs;
static int deny_nth, bad_write = -1;
static int held, deny_lock, fail_sector = -1, fat_reads, info_writes, root_writes;

int ff_cre_syncobj(BYTE drive, FF_SYNC_t *lock) { assert(!drive); *lock = &held; return 1; }
int ff_del_syncobj(FF_SYNC_t lock) { assert(lock == &held && !held); return 1; }
int ff_req_grant(FF_SYNC_t lock) {
  assert(lock == &held && !held);
  if (deny_nth && --deny_nth == 0) return 0;
  held = !deny_lock;
  return held;
}
void ff_rel_grant(FF_SYNC_t lock) { assert(lock == &held && held); held = 0; }
void *ff_memalloc(UINT n) { return malloc(n); }
void ff_memfree(void *p) { free(p); }
WCHAR ff_oem2uni(WCHAR c, WORD cp) { (void)cp; return c; }
WCHAR ff_uni2oem(DWORD c, WORD cp) { (void)cp; return (WCHAR)c; }
DWORD ff_wtoupper(DWORD c) { return c; }  // Only uppercase ASCII filenames.
DWORD get_fattime(void) { return 0; }
DSTATUS disk_initialize(BYTE drive) { assert(!drive); return 0; }
DSTATUS disk_status(BYTE drive) { assert(!drive); return 0; }

DRESULT disk_ioctl(BYTE drive, BYTE cmd, void *arg) {
  assert(!drive);
  if (cmd == GET_SECTOR_COUNT) *(LBA_t *)arg = 96 * PER_MIB;
  else if (cmd == GET_SECTOR_SIZE) *(WORD *)arg = SECTOR;
  else if (cmd != CTRL_SYNC) return RES_PARERR;
  return RES_OK;
}

DRESULT disk_read(BYTE drive, BYTE *out, LBA_t sector, UINT n) {
  assert(!drive && n && (uint64_t)sector + n <= sizeof(media) / SECTOR);
  if (sector >= fs.fatbase && sector < fs.database) {
    fat_reads += n;
    if (fail_sector == (int)(sector - fs.fatbase)) {
      fail_sector = -1;
      return RES_ERROR;
    }
  }
  memcpy(out, media + sector * SECTOR, n * SECTOR);
  return RES_OK;
}

DRESULT disk_write(BYTE drive, const BYTE *data, LBA_t sector, UINT n) {
  assert(!drive && n && (uint64_t)sector + n <= sizeof(media) / SECTOR);
  if (sector == (LBA_t)bad_write) {
    bad_write = -1;
    return RES_ERROR;
  }
  if (sector == 1) ++info_writes;
  if (sector == fs.database) ++root_writes;
  memcpy(media + sector * SECTOR, data, n * SECTOR);
  return RES_OK;
}

static void prepare(DWORD free_clusters, DWORD cached) {
  const MKFS_PARM layout = {FM_FAT32 | FM_SFD, 1, 1, 0, SECTOR};
  BYTE scratch[4096];
  assert(f_unmount("0:") == FR_OK);
  assert(f_mkfs("0:", &layout, scratch, sizeof(scratch)) == FR_OK);
  assert(f_mount(&fs, "0:", 1) == FR_OK && !held);
  assert(fs.fs_type == FS_FAT32 && fs.csize == 1 && fs.n_fatent >= 3 + free_clusters);

  // Keep clusters starting at 3 free, then mark the rest occupied. Cluster 2 is the root.
  const size_t first_used = 3 + free_clusters;
  const size_t base = fs.fatbase * SECTOR;
  const size_t entries = fs.n_fatent;
  assert(base + entries * 4 <= sizeof(media));
  assert(f_unmount("0:") == FR_OK);
  memset(media + base + first_used * 4, 0xff, (entries - first_used) * 4);
  for (unsigned i = 0; i < 4; ++i) media[FSINFO_FREE_COUNT + i] = (BYTE)(cached >> (8 * i));
  assert(f_mount(&fs, "0:", 1) == FR_OK && !held);
  fat_reads = info_writes = root_writes = 0;
}

static void check_space(DWORD expected, bool scan) {
  FATFS *volume = NULL;
  DWORD count = UINT32_MAX;
  fat_reads = 0;
  assert(f_getfree("0:", &count, &volume) == FR_OK && !held);
  assert(volume == &fs && count == expected && (fat_reads > 0) == scan);
  count = UINT32_MAX;
  fat_reads = 0;
  assert(f_getfree("0:", &count, &volume) == FR_OK && !held);
  assert(count == expected && fat_reads == 0);
}

static void interrupted_scan(int sector, bool remount) {
  prepare(64 * PER_MIB, UINT32_MAX);
  const BYTE flags = fs.fsi_flag;
  FATFS *volume;
  DWORD count = 123456;
  fail_sector = sector;
  FRESULT result = f_getfree("0:", &count, &volume);
  assert(fail_sector == -1 && result == FR_DISK_ERR && !held);
  assert(count == 123456 && fs.free_clst == UINT32_MAX && fs.fsi_flag == flags);
  if (remount) {
    // An unrelated directory update must not persist a partial scan in FSInfo.
    FIL file;
    assert(f_open(&file, "0:/PROBE.TXT", FA_CREATE_NEW | FA_WRITE) == FR_OK);
    assert(f_close(&file) == FR_OK && !held && root_writes && !info_writes);
    assert(f_mount(&fs, "0:", 1) == FR_OK && !held);
  }
  check_space(64 * PER_MIB, true);
}

#include "test_fatfs_write.inc"

int main(int argc, char **argv) {
  if (argc == 2) return check_write(argv[1]);
  const DWORD amounts[] = {0, 23 * PER_MIB, 24 * PER_MIB, 64 * PER_MIB};
  for (unsigned i = 0; i < sizeof(amounts) / sizeof(amounts[0]); ++i) {
    prepare(amounts[i], UINT32_MAX);
    check_space(amounts[i], true);
    prepare(amounts[i], amounts[i]);
    check_space(amounts[i], false);
  }
  prepare(64 * PER_MIB, UINT32_MAX);
  deny_lock = 1;
  FATFS *volume;
  DWORD count;
  assert(f_getfree("0:", &count, &volume) == FR_TIMEOUT && !held && !fat_reads);
  deny_lock = 0;
  check_space(64 * PER_MIB, true);
  // Fail before counting any free clusters and after counting a nonzero prefix.
  for (int remount = 0; remount <= 1; ++remount) {
    interrupted_scan(0, remount);
    interrupted_scan(251, remount);
  }
  assert(f_unmount("0:") == FR_OK && !held);
  puts("PASS FatFs space, failed scans and remount");
}
