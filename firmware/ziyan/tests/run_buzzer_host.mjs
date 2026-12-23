// Pure host verification: production functions extracted without hardware/SDK access.
import assert from 'node:assert/strict';
import { readFileSync, writeFileSync, mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { execFileSync } from 'node:child_process';
const here = dirname(fileURLToPath(import.meta.url));
const source = readFileSync(join(here, '../src/micband_sf32_app.cpp'), 'utf8');
const extract = (pattern) => {
  const match = source.match(pattern);
  assert.ok(match, `Missing production code: ${pattern}`);
  return match[0];
};
const state = extract(/struct PendingBuzzerOperation \{[\s\S]*?\n\};\nPendingBuzzerOperation g_buzzer_operation = \{\};/);
const functions = ['read_buzzer_config', 'persist_buzzer_config', 'restore_buzzer_config', 'buzzer_operation_worker_tick']
  .map(name => extract(new RegExp(`(?:bool|void) ${name}\\([^]*?\\n\\}`)));
const scratch = mkdtempSync(join(tmpdir(), 'dayotag-buzzer-host-'));
try {
  writeFileSync(join(scratch, 'buzzer_config_under_test.inc'), [state, ...functions].join('\n'));
  for (const file of ['test_buzzer_config.cpp', 'test_status_protocol.cpp', 'test_ota_session.cpp']) {
    const binary = join(scratch, file + '.bin');
    execFileSync(process.env.CXX || 'c++', ['-std=c++17', '-Wall', '-Wextra', '-Werror',
      '-fsanitize=address,undefined', '-fno-omit-frame-pointer', '-I', scratch,
      join(here, file), '-o', binary], {stdio: 'inherit'});
    execFileSync(binary, [], {stdio: 'inherit'});
  }
} finally {
  rmSync(scratch, {recursive: true, force: true});
}
