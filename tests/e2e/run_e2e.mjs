import path from 'node:path';
import { run } from 'node:test';
import { fileURLToPath } from 'node:url';

const __filename = fileURLToPath(import.meta.url);
const E2E_DIR = path.dirname(__filename);

const TIER_FILES = {
  1: path.join(E2E_DIR, 'tier1_features.test.mjs'),
  2: path.join(E2E_DIR, 'tier2_boundaries.test.mjs'),
  3: path.join(E2E_DIR, 'tier3_combinations.test.mjs'),
  4: path.join(E2E_DIR, 'tier4_scenarios.test.mjs'),
};

function parseArgs(argv) {
  let tier = 'all';
  let verbose = false;
  for (const arg of argv) {
    if (arg.startsWith('--tier=')) {
      tier = arg.slice('--tier='.length).trim().toLowerCase();
    } else if (arg === '--verbose' || arg === '-v') {
      verbose = true;
    } else if (arg === '--help' || arg === '-h') {
      console.log('Usage: node tests/e2e/run_e2e.mjs [--tier=1|2|3|4|all] [--verbose]');
      process.exit(0);
    }
  }
  return { tier, verbose };
}

function selectTiers(tierArg) {
  if (tierArg === 'all') {
    return [1, 2, 3, 4];
  }
  const num = Number(tierArg);
  if (!Number.isInteger(num) || !TIER_FILES[num]) {
    console.error(`Invalid --tier=${tierArg}. Expected 1, 2, 3, 4, or all.`);
    process.exit(1);
  }
  return [num];
}

function formatError(err) {
  if (!err) return 'Unknown failure';
  if (err.cause && err.cause.message) return err.cause.message;
  if (err.message) return err.message;
  return String(err);
}

async function runSingleTier(tierNum, verbose) {
  const file = TIER_FILES[tierNum];
  const counts = { tier: tierNum, file: path.basename(file), passed: 0, failed: 0, skipped: 0, streamError: false };
  const failures = [];

  const stream = run({
    files: [file],
    concurrency: false,
    timeout: 300000,
  });

  stream.on('test:pass', (event) => {
    if (event.nesting === 0 || !event.details) return;
    if (event.details.type === 'suite') return;
    counts.passed += 1;
    if (verbose) {
      console.log(`  [PASS] T${tierNum}: ${event.name}`);
    }
  });

  stream.on('test:fail', (event) => {
    if (event.details && event.details.type === 'suite') return;
    counts.failed += 1;
    const msg = formatError(event.details?.error);
    failures.push({ name: event.name, msg });
    console.log(`  [FAIL] T${tierNum}: ${event.name} -> ${msg}`);
  });

  stream.on('test:skip', (event) => {
    if (event.details && event.details.type === 'suite') return;
    counts.skipped += 1;
    if (verbose) {
      console.log(`  [SKIP] T${tierNum}: ${event.name}`);
    }
  });

  stream.on('error', (err) => {
    counts.streamError = true;
    console.error(`  [ERROR] T${tierNum} stream error: ${formatError(err)}`);
  });

  await new Promise((resolve) => {
    stream.once('end', resolve);
    stream.once('close', resolve);
    // Drain stream so 'end' fires reliably
    stream.resume();
  });

  return { counts, failures };
}

async function main() {
  const { tier, verbose } = parseArgs(process.argv.slice(2));
  const selected = selectTiers(tier);

  console.log(`Running E2E Suite (--tier=${tier})...`);
  const summary = [];
  let totalPassed = 0;
  let totalFailed = 0;
  let totalSkipped = 0;
  let anyStreamError = false;

  for (const tierNum of selected) {
    console.log(`\n=== Tier ${tierNum}: ${path.basename(TIER_FILES[tierNum])} ===`);
    const { counts } = await runSingleTier(tierNum, verbose);
    summary.push(counts);
    totalPassed += counts.passed;
    totalFailed += counts.failed;
    totalSkipped += counts.skipped;
    if (counts.streamError) anyStreamError = true;
    console.log(
      `Tier ${tierNum} Summary: passed=${counts.passed}, failed=${counts.failed}, skipped=${counts.skipped}`
    );
  }

  console.log('\n================ E2E TOTAL SUMMARY ================');
  for (const s of summary) {
    console.log(
      `Tier ${s.tier} (${s.file}): passed=${s.passed}, failed=${s.failed}, skipped=${s.skipped}${s.streamError ? ' [STREAM_ERROR]' : ''}`
    );
  }
  console.log(
    `TOTAL: passed=${totalPassed}, failed=${totalFailed}, skipped=${totalSkipped}`
  );
  console.log('===================================================');

  if (totalPassed > 0 && totalFailed === 0 && !anyStreamError) {
    process.exit(0);
  } else {
    process.exit(1);
  }
}

main().catch((err) => {
  console.error('Fatal runner error:', err);
  process.exit(1);
});
