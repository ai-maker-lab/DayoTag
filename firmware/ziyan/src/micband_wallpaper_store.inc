// Included in the app namespace: reuse its RAM buffers, CRC and storage API.
// Two self-contained slots keep the last valid wallpaper through interrupted writes.
struct WallpaperDiskHeader {
  uint32_t magic, version, sequence;
  uint16_t width, height;
  uint32_t bytes, pixels_crc, epoch_low, epoch_high;
  char category[32], title[32], mark[12], subtitle[48];
  uint32_t header_crc;
};
static_assert(sizeof(WallpaperDiskHeader) == 160, "wallpaper disk layout changed");
static const char *const kWallpaperSlots[] = {
    "/micband/.wallpaper0", "/micband/.wallpaper1"};
static int g_wallpaper_disk_slot = -1;
static uint32_t g_wallpaper_disk_sequence;
static bool g_boot_wallpaper_prepared;
static bool g_boot_display_started;
static rt_thread_t g_wallpaper_save_thread;
struct WallpaperSaveRequest {
  volatile bool busy;
  MicbandSf32WallpaperStatus status;
  uint8_t buffer_index;
  uint32_t conn_generation;
  uint32_t session_id;
};
static WallpaperSaveRequest g_wallpaper_save;

// BLE owns the pixels and transfer state. Other threads only observe progress
// and latch expiry under the same short lock as admission to the save queue.
struct WallpaperImageTransferState {
  bool active;
  uint32_t conn_generation;
  uint32_t last_progress_ms;
  uint8_t *buffer;
  uint8_t buffer_index;
  uint32_t session_id;
  uint16_t width;
  uint16_t height;
  uint32_t total_bytes;
  uint32_t received_bytes;
  uint32_t expected_crc;
  uint32_t crc;
};
static WallpaperImageTransferState g_wallpaper_transfer;
static bool g_wallpaper_rx_expired;
static bool g_wallpaper_worker_ready;
enum class WallpaperSleep { Open, Draining, Sealed };
static WallpaperSleep g_wallpaper_sleep = WallpaperSleep::Open;
static uint32_t g_wallpaper_drain_ms;
static constexpr uint32_t kWallpaperIdleMs = 30000u;
static constexpr uint32_t kWallpaperDrainMs = 600000u;

static bool wallpaper_consumer_ready_locked() {
  return g_wallpaper_worker_ready && g_wallpaper_save_thread &&
      g_boot_wallpaper_prepared && !g_wallpaper_save.busy;
}

static bool wallpaper_receiving_locked() {
  if (!g_wallpaper_transfer.active || g_wallpaper_rx_expired) return false;
  MicbandSf32BleStatus ble = {};
  micband_sf32_ble_get_status(&ble);
  const uint32_t now = micband_sf32_millis();
  // Latch expiry so a failed sleep intent cannot revive an unfinished image.
  g_wallpaper_rx_expired = !ble.connected || ble.conn_generation != g_wallpaper_transfer.conn_generation ||
      now - g_wallpaper_transfer.last_progress_ms >= kWallpaperIdleMs ||
      g_wallpaper_sleep == WallpaperSleep::Sealed ||
      (g_wallpaper_sleep == WallpaperSleep::Draining && now - g_wallpaper_drain_ms >= kWallpaperDrainMs);
  return !g_wallpaper_rx_expired;
}

static bool wallpaper_seal_for_sleep() {
  CriticalSectionScope lock;
  if (g_wallpaper_sleep == WallpaperSleep::Sealed) return false;
  // Never interrupt a submitted save, including readback and reply handoff.
  if (g_wallpaper_save.busy || wallpaper_receiving_locked()) {
    if (g_wallpaper_sleep == WallpaperSleep::Open) {
      g_wallpaper_sleep = WallpaperSleep::Draining;
      g_wallpaper_drain_ms = micband_sf32_millis();
    }
    return false;
  }
  g_wallpaper_sleep = WallpaperSleep::Sealed;
  return true;
}

static void wallpaper_cancel_sleep(bool intent_failed = false) {
  CriticalSectionScope lock;
  if (g_wallpaper_sleep == WallpaperSleep::Draining) {
    (void)wallpaper_receiving_locked();
  } else if (!intent_failed) {
    return;
  }
  g_wallpaper_sleep = WallpaperSleep::Open;
}

static bool wallpaper_header_valid(const WallpaperDiskHeader &h) {
  return h.magic == 0x3150574du && h.version == 1 &&
      h.header_crc == g_crc32.update(0, reinterpret_cast<const uint8_t *>(&h),
                                    offsetof(WallpaperDiskHeader, header_crc)) &&
      h.category[31] == 0 && h.title[31] == 0 && h.mark[11] == 0 && h.subtitle[47] == 0 &&
      ((h.bytes == 0 && h.width == 0 && h.height == 0 && h.pixels_crc == 0) ||
       (h.width > 0 && h.height > 0 && h.width <= 512 && h.height <= 512 &&
        h.bytes == uint32_t(h.width) * h.height * 2u &&
        h.bytes <= kWallpaperStaticImageBytes));
}

static bool wallpaper_read_header(int slot, WallpaperDiskHeader *h, bool *io_error = nullptr) {
  const int present = micband_sf32_storage_path_status(kWallpaperSlots[slot]);
  if (present <= 0) {
    if (io_error && present < 0) *io_error = true;
    return false;
  }
  MicbandSf32File f = {};
  if (!micband_sf32_storage_open_read(kWallpaperSlots[slot], &f)) {
    if (io_error) *io_error = true;
    return false;
  }
  const int32_t count = micband_sf32_storage_read(&f, h, sizeof(*h));
  bool ok = count == (int32_t)sizeof(*h);
  if (count < 0 && io_error) *io_error = true;
  if (!micband_sf32_storage_close(&f)) {
    ok = false;
    if (io_error) *io_error = true;
  }
  return ok && wallpaper_header_valid(*h);
}

static bool wallpaper_read_slot(int slot, const WallpaperDiskHeader &expected,
                                uint8_t *pixels, bool *io_error = nullptr) {
  MicbandSf32File f = {};
  if (!micband_sf32_storage_open_read(kWallpaperSlots[slot], &f)) {
    if (io_error) *io_error = true;
    return false;
  }
  WallpaperDiskHeader actual = {};
  const int32_t header_count = micband_sf32_storage_read(&f, &actual, sizeof(actual));
  if (header_count < 0 && io_error) *io_error = true;
  bool ok = header_count == (int32_t)sizeof(actual) &&
      memcmp(&actual, &expected, sizeof(actual)) == 0;
  uint32_t crc = 0;
  for (uint32_t offset = 0; ok && offset < actual.bytes;) {
    const uint32_t remaining = actual.bytes - offset;
    const uint32_t count = remaining < 2048u ? remaining : 2048u;
    const int32_t n = micband_sf32_storage_read(&f, pixels + offset, count);
    if (n < 0 && io_error) *io_error = true;
    ok = n == (int32_t)count;
    if (ok) crc = g_crc32.update(crc, pixels + offset, count);
    offset += count;
    rt_thread_mdelay(1); // Give audio/keys/BLE time between SD bands.
  }
  uint8_t extra;
  const int32_t tail_count = ok ? micband_sf32_storage_read(&f, &extra, 1) : 0;
  if (tail_count < 0 && io_error) *io_error = true;
  ok = ok && crc == actual.pixels_crc && tail_count == 0;
  if (!micband_sf32_storage_close(&f)) {
    ok = false;
    if (io_error) *io_error = true;
  }
  return ok;
}

static MicbandSf32WallpaperStatus wallpaper_from_header(const WallpaperDiskHeader &h,
                                                       uint8_t *pixels) {
  MicbandSf32WallpaperStatus status = {};
  status.active = true;
  memcpy(status.category, h.category, sizeof(h.category));
  memcpy(status.title, h.title, sizeof(h.title));
  memcpy(status.mark, h.mark, sizeof(h.mark));
  memcpy(status.subtitle, h.subtitle, sizeof(h.subtitle));
  status.image_width = h.width;
  status.image_height = h.height;
  status.image_bytes = h.bytes;
  status.image_crc32 = h.pixels_crc;
  status.image_pixels = h.bytes ? reinterpret_cast<const uint16_t *>(pixels) : nullptr;
  status.epoch_ms = (uint64_t(h.epoch_high) << 32) | h.epoch_low;
  status.restored_from_storage = true;
  return status;
}

static void restore_boot_wallpaper(void) {
  if (g_boot_wallpaper_prepared || !g_storage_ready) return;
  WallpaperDiskHeader headers[2] = {};
  bool io_error = false;
  const bool valid0 = wallpaper_read_header(0, &headers[0], &io_error);
  const bool valid1 = wallpaper_read_header(1, &headers[1], &io_error);
  if (io_error) return; // Unavailable storage is not a first-use device.
  int first = valid1 && (!valid0 || (int32_t)(headers[1].sequence - headers[0].sequence) > 0) ? 1 : 0;
  for (int attempt = 0; attempt < 2; ++attempt) {
    const int slot = first ^ attempt;
    if (!(slot ? valid1 : valid0)) continue;
    if (!wallpaper_read_slot(slot, headers[slot], g_wallpaper_buffers[0], &io_error)) {
      if (io_error) return;
      continue;
    }
    const MicbandSf32WallpaperStatus status = wallpaper_from_header(headers[slot], g_wallpaper_buffers[0]);
    g_wallpaper_disk_slot = slot;
    g_wallpaper_disk_sequence = headers[slot].sequence;
    g_wallpaper_active_buffer = 0;
    g_wallpaper_buffer_ready = status.image_bytes != 0;
    micband_sf32_display_set_wallpaper(&status);
    rt_kprintf("[micband] boot wallpaper restored slot=%d seq=%lu bytes=%lu\n", slot,
        (unsigned long)headers[slot].sequence, (unsigned long)status.image_bytes);
    g_boot_wallpaper_prepared = true;
    return;
  }
  // No valid saved wallpaper: leave the original factory/first-pairing policy intact.
  g_boot_wallpaper_prepared = true;
  rt_kprintf("[micband] boot wallpaper: no valid saved image; factory fallback\n");
}

static bool queue_wallpaper_save(const MicbandSf32WallpaperStatus &status, uint8_t buffer_index,
                                 uint32_t session_id = 0, uint32_t expected_generation = 0) {
  CriticalSectionScope lock;
  if (!wallpaper_consumer_ready_locked()) return false;
  MicbandSf32BleStatus ble = {};
  micband_sf32_ble_get_status(&ble);
  if (!ble.connected || (expected_generation && expected_generation != ble.conn_generation)) return false;
  if (g_wallpaper_transfer.active) {
    if (!status.image_pixels || session_id != g_wallpaper_transfer.session_id ||
        !wallpaper_receiving_locked()) return false;
  } else if (g_wallpaper_sleep != WallpaperSleep::Open) {
    return false;
  }
  g_wallpaper_save.status = status;
  g_wallpaper_save.buffer_index = buffer_index;
  g_wallpaper_save.conn_generation = ble.conn_generation;
  g_wallpaper_save.session_id = session_id;
  g_wallpaper_save.busy = true; // Publish last; receive callbacks cannot recycle its pixels.
  return true;
}

static void wallpaper_save_worker_tick(void) {
  if (!g_wallpaper_save.busy) return;
  MicbandSf32WallpaperStatus status;
  uint8_t buffer_index;
  uint32_t generation, session_id;
  {
    CriticalSectionScope lock;
    status = g_wallpaper_save.status;
    buffer_index = g_wallpaper_save.buffer_index;
    generation = g_wallpaper_save.conn_generation;
    session_id = g_wallpaper_save.session_id;
  }
  WallpaperDiskHeader h = {};
  h.magic = 0x3150574du;
  h.version = 1;
  h.sequence = g_wallpaper_disk_sequence + 1u;
  h.width = status.image_width;
  h.height = status.image_height;
  h.bytes = status.image_bytes;
  h.pixels_crc = status.image_crc32;
  h.epoch_low = (uint32_t)status.epoch_ms;
  h.epoch_high = (uint32_t)(status.epoch_ms >> 32);
  memcpy(h.category, status.category, sizeof(h.category));
  memcpy(h.title, status.title, sizeof(h.title));
  memcpy(h.mark, status.mark, sizeof(h.mark));
  memcpy(h.subtitle, status.subtitle, sizeof(h.subtitle));
  h.header_crc = g_crc32.update(0, reinterpret_cast<const uint8_t *>(&h), offsetof(WallpaperDiskHeader, header_crc));
  const int slot = g_wallpaper_disk_slot == 0 ? 1 : 0;
  MicbandSf32File f = {};
  bool ok = wallpaper_header_valid(h) && micband_sf32_storage_open_write(kWallpaperSlots[slot], &f);
  if (ok) {
    ok = micband_sf32_storage_write(&f, &h, sizeof(h));
    const uint8_t *pixels = reinterpret_cast<const uint8_t *>(status.image_pixels);
    for (uint32_t offset = 0; ok && offset < h.bytes;) {
      const uint32_t remaining = h.bytes - offset;
      const uint32_t count = remaining < 2048u ? remaining : 2048u;
      ok = micband_sf32_storage_write(&f, pixels + offset, count);
      offset += count;
      rt_thread_mdelay(1);
    }
    if (ok) ok = micband_sf32_storage_sync(&f);
    if (!micband_sf32_storage_close(&f)) ok = false;
    if (ok) ok = wallpaper_read_slot(slot, h, g_wallpaper_buffers[buffer_index]);
  }
  if (ok) {
    g_wallpaper_disk_slot = slot;
    g_wallpaper_disk_sequence = h.sequence;
    g_wallpaper_active_buffer = buffer_index;
    g_wallpaper_buffer_ready = status.image_bytes != 0;
    micband_sf32_display_set_wallpaper(&status);
    rt_kprintf("[micband] wallpaper saved slot=%d seq=%lu bytes=%lu\n", slot,
               (unsigned long)h.sequence, (unsigned long)h.bytes);
  } else {
    // Never leave a known-failed new slot eligible for the next boot.
    if (!micband_sf32_storage_remove(kWallpaperSlots[slot])) {
      rt_kprintf("[micband] wallpaper failed slot cleanup unavailable slot=%d\n", slot);
    }
    rt_kprintf("[micband] wallpaper save failed; previous wallpaper retained\n");
  }
  // Only reply to the connection that submitted this image.
  char reply[160];
  snprintf(reply, sizeof(reply), "{\"type\":\"wallpaper_result\",\"status\":\"%s\",\"reason\":\"%s\",\"session_id\":%lu}",
           ok ? "done" : "error", ok ? "" : "storage", (unsigned long)session_id);
  (void)send_or_queue_control_reply(reply, generation, true);
  {
    CriticalSectionScope lock;
    g_wallpaper_save.busy = false;
  }
}

bool prepare_boot_display_auth_state(void);
// The boot/low-battery caller runs before mbwall is created. After that mbwall
// exclusively owns startup retries; wallpaper readiness is not display readiness.
static bool start_prepared_boot_display(void) {
  if (g_boot_display_started) return true;
  if (!g_boot_wallpaper_prepared) return false;
  g_boot_display_started = micband_sf32_display_start();
  if (!g_boot_display_started) rt_kprintf("[micband] display start deferred; retry pending\n");
  return g_boot_display_started;
}

static void wallpaper_save_worker(void *) {
  for (;;) {
    if (!g_boot_display_started) {
      // Retry off the key/BLE loop, including a transient display allocation/init
      // failure after wallpaper preparation. Successful startup is never repeated.
      if (!g_storage_ready || !prepare_boot_display_auth_state() || !start_prepared_boot_display()) {
        rt_thread_mdelay(5000);
        continue;
      }
    }
    if (!g_wallpaper_worker_ready) {
      CriticalSectionScope lock;
      g_wallpaper_worker_ready = true; // Running and able to consume, independent of the first panel refresh.
    }
    wallpaper_save_worker_tick();
    rt_thread_mdelay(20);
  }
}
