// Mechanically extract the actual callback-owned transfer state/functions.
// No production source is rewritten; output goes only to the runner's mktemp.
import assert from "node:assert/strict";
import { createHash } from "node:crypto";
import { readFileSync, writeFileSync } from "node:fs";
import { dirname, join } from "node:path";
const [appPath, output] = process.argv.slice(2);
const source = readFileSync(appPath, "utf8");
function block(start, code = source) {
  const open = code.indexOf("{", start);
  let depth = 0, quote = "", escape = false, line = false, comment = false;
  for (let at = open; at < code.length; ++at) {
    const c = code[at], next = code[at + 1];
    if (line) { if (c === "\n") line = false; continue; }
    if (comment) { if (c === "*" && next === "/") { comment = false; ++at; } continue; }
    if (quote) { if (escape) escape = false; else if (c === "\\") escape = true;
      else if (c === quote) quote = ""; continue; }
    if (c === "/" && next === "/") { line = true; ++at; continue; }
    if (c === "/" && next === "*") { comment = true; ++at; continue; }
    if (c === "\"" || c === "'") { quote = c; continue; }
    if (c === "{") ++depth;
    if (c === "}" && --depth === 0) return code.slice(start, at + 1);
  }
  throw new Error("Unclosed production block");
}
function definition(name, code = source) {
  const match = new RegExp(`(?:(?:static )?int |bool |void |uint16_t |uint32_t |const char \\*)${name}\\s*\\([^;{}]*\\)\\s*\\{`).exec(code);
  assert.ok(match, `Missing production function ${name}`);
  return block(match.index, code);
}
const constants = source.match(/^constexpr \w+ (?:kNightDefault(?:Start|End)Minute|kNightClockSanityMs|kLowBatt(?:BootResumeMv|WorkerCloseTimeoutMs)|kWallpaper(?:MaxImage|StartFrame|ChunkHeader|EndFrame)Bytes) = .*?;/gm);
assert.equal(constants?.length, 9);
const capacity = source.indexOf("uint32_t g_wallpaper_buffer_capacity[2] =");
const clean = source.indexOf("  {\n    static uint32_t checked_day;", source.indexOf("night_shutdown_tick();"));
assert.ok(capacity >= 0 && clean >= 0);
const helpers = ["fmt", "find_token", "find_json_key", "parse_uint64_after", "parse_json_string_after",
  "fill_if_empty", "read_le16", "read_le32", "close_wallpaper_transfer", "notify_wallpaper_result",
  "drop_stale_wallpaper_transfer", "handle_wallpaper_image_start", "handle_wallpaper_image_chunk",
  "handle_wallpaper_image_end", "handle_wallpaper_image_control", "handle_wallpaper_control",
  "pending_ack_busy", "transfer_work_pending", "night_initiate_shutdown", "night_shutdown_tick"];
writeFileSync(join(output, "wallpaper_transfer_functions_under_test.inc"), [
  ...constants, block(capacity) + ";",
  "uint16_t g_night_start_minute = kNightDefaultStartMinute, g_night_end_minute = kNightDefaultEndMinute;",
  ...helpers.map(name => definition(name)),
  "#ifdef MICBAND_HW_V2", definition("micband_sf32_app_wallpaper_cleanup_allowed"),
  "void run_clean_tick()" + block(clean), "#endif", ""
].join("\n\n"));

// Source-wiring guards supplement, never replace, the actual host execution.
const image = definition("handle_wallpaper_image_control");
const text = definition("handle_wallpaper_control");
assert.ok(image.indexOf("drop_stale_wallpaper_transfer(data, len);") >= 0);
assert.ok(image.indexOf("drop_stale_wallpaper_transfer(data, len);") < image.indexOf("switch"));
assert.ok(text.indexOf("drop_stale_wallpaper_transfer();") >= 0);
assert.ok(text.indexOf("drop_stale_wallpaper_transfer();") < text.indexOf("if (g_wallpaper_save.busy"));
const start = definition("handle_wallpaper_image_start");
assert.ok(start.includes("g_wallpaper_transfer.conn_generation = ble.conn_generation;"));
const store = readFileSync(join(dirname(appPath), "micband_wallpaper_store.inc"), "utf8");
assert.match(store, /return g_wallpaper_worker_ready && g_wallpaper_save_thread &&\s+g_boot_wallpaper_prepared && !g_wallpaper_save.busy/);
const clear = start.indexOf("memset(g_wallpaper_buffers");
assert.ok(start.indexOf("wallpaper_consumer_ready_locked()") >= 0 &&
  start.indexOf("wallpaper_consumer_ready_locked()") < clear && clear < start.lastIndexOf("wallpaper_consumer_ready_locked()"));
assert.equal((source.match(/restore_boot_wallpaper\s*\(/g) || []).length, 1, "Only prepare owns boot restore");
assert.ok(!definition("start_recording_pipeline").includes("restore_boot_wallpaper"));
assert.ok(!definition("sync_auth_connection_lifecycle").includes("close_wallpaper_transfer"), "Main lifecycle must not reset callback-owned pixels");
const init = definition("micband_sf32_app_init");
const prepareAt = init.indexOf("prepare_boot_display_auth_state()");
const workerAt = init.indexOf('rt_thread_create("mbwall"');
assert.ok(prepareAt >= 0 && workerAt > prepareAt);
assert.ok(init.includes("rt_thread_startup(wall) == RT_EOK"));
assert.ok(init.includes("if (display_prepared) start_prepared_boot_display();"));
assert.ok(definition("low_battery_boot_gate").includes("if (display_prepared) start_prepared_boot_display();"));
assert.ok(!source.includes("micband_sf32_display_start();"), "All app startup paths must record successful startup");
const platform = readFileSync(join(dirname(appPath), "micband_sf32_platform_port.c"), "utf8");
const pathStatus = ["path_status_locked", "micband_sf32_storage_path_size", "micband_sf32_storage_path_status"]
  .map(name => definition(name, platform));
writeFileSync(join(output, "wallpaper_path_status_under_test.inc"), pathStatus.join("\n\n") + "\n");
console.log("WALLPAPER_CALLBACK_SOURCE_WIRING_PASS app_sha256=" + createHash("sha256").update(source).digest("hex"));
