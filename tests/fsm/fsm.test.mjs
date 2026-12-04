import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { spawnSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const repoRoot = path.resolve(__dirname, '..', '..');

const coreDir = path.join(repoRoot, 'firmware', 'lib', 'robot_core');
const libraryJsonPath = path.join(coreDir, 'library.json');
const typesHeaderPath = path.join(coreDir, 'include', 'robot_types.h');
const controllerHeaderPath = path.join(coreDir, 'include', 'delivery_controller.h');
const controllerSourcePath = path.join(coreDir, 'src', 'delivery_controller.cpp');
const cppTestPath = path.join(repoRoot, 'firmware', 'test', 'test_delivery_controller.cpp');

function stripCppComments(source) {
  return source
    .replace(/\/\*[\s\S]*?\*\//g, '')
    .replace(/\/\/.*$/gm, '');
}

function findCompiler() {
  for (const candidate of ['g++', 'clang++']) {
    const res = spawnSync(candidate, ['--version'], { encoding: 'utf8' });
    if (res.status === 0) {
      return { kind: 'gnu', bin: candidate };
    }
  }
  const clRes = spawnSync('cl', [], { encoding: 'utf8' });
  if (!clRes.error && (clRes.status === 0 || (clRes.stderr && clRes.stderr.includes('Microsoft')))) {
    return { kind: 'msvc', bin: 'cl' };
  }
  return null;
}

test('M1 file layout and library.json manifest', () => {
  for (const filePath of [
    libraryJsonPath,
    typesHeaderPath,
    controllerHeaderPath,
    controllerSourcePath,
    cppTestPath,
  ]) {
    assert.ok(fs.existsSync(filePath), `Missing required M1 file: ${filePath}`);
  }

  const libJson = JSON.parse(fs.readFileSync(libraryJsonPath, 'utf8'));
  assert.equal(libJson.name, 'robot_core');
  assert.equal(libJson.build?.includeDir, 'include');
  assert.equal(libJson.build?.srcDir, 'src');
  assert.ok(Array.isArray(libJson.build?.flags) && libJson.build.flags.includes('-std=c++17'));
});

test('Zero-heap portable C++17 header and allocation constraints', () => {
  const coreFiles = [typesHeaderPath, controllerHeaderPath, controllerSourcePath];
  const allowedIncludes = new Set([
    '<array>',
    '<cstddef>',
    '<cstdint>',
    '<algorithm>',
    '<cmath>',
    '"robot_types.h"',
    '"delivery_controller.h"',
  ]);

  const bannedPatterns = [
    /Arduino\.h/,
    /WiFi\.h/,
    /std::string\b/,
    /std::vector\b/,
    /\bnew\b/,
    /\bdelete\b/,
    /\bmalloc\b/,
    /\bcalloc\b/,
    /\brealloc\b/,
    /\bfree\b/,
    /\bString\b/,
  ];

  for (const filePath of coreFiles) {
    const raw = fs.readFileSync(filePath, 'utf8');
    const code = stripCppComments(raw);

    const includes = [...code.matchAll(/^\s*#include\s+([<"][^>"]+[>"])/gm)].map((m) => m[1]);
    for (const inc of includes) {
      assert.ok(allowedIncludes.has(inc), `Disallowed #include ${inc} in ${path.basename(filePath)}`);
    }

    for (const pattern of bannedPatterns) {
      assert.equal(
        pattern.test(code),
        false,
        `Banned pattern ${pattern} found in ${path.basename(filePath)}`
      );
    }
  }
});

test('robot_types.h exposes exact states, thresholds, and TelemetrySnapshot fields', () => {
  const typesCode = stripCppComments(fs.readFileSync(typesHeaderPath, 'utf8'));

  const expectedStateStrings = [
    '"idle"',
    '"delivering"',
    '"arrived"',
    '"waiting_for_pickup"',
    '"returning"',
    '"blocked"',
    '"failsafe"',
  ];
  for (const stateStr of expectedStateStrings) {
    assert.ok(typesCode.includes(stateStr), `Missing state string ${stateStr}`);
  }

  const expectedConfigDefaults = [
    /markerDebounceMs\s*=\s*500U/,
    /blockedWaitMs\s*=\s*5000U/,
    /excuseMeBeepMs\s*=\s*500U/,
    /pickupTimeoutMs\s*=\s*20000U/,
    /lineLossFailsafeMs\s*=\s*1000U/,
    /arrivedDwellMs\s*=\s*500U/,
    /completeChimeMs\s*=\s*600U/,
    /turnMinMs\s*=\s*600U/,
    /turnTimeoutMs\s*=\s*4500U/,
    /obstacleThresholdCm\s*=\s*20\.0f/,
    /maxValidDistanceCm\s*=\s*400\.0f/,
    /baseSpeed\s*=\s*170/,
    /steerFastSpeed\s*=\s*170/,
    /steerSlowSpeed\s*=\s*70/,
    /pivotSpeed\s*=\s*140/,
    /failsafeOnBothWhite\s*=\s*true/,
  ];
  for (const re of expectedConfigDefaults) {
    assert.match(typesCode, re, `Missing expected RobotConfig default: ${re}`);
  }

  for (const field of [
    'state',
    'mode',
    'targets',
    'targetCount',
    'currentTargetIndex',
    'currentTarget',
    'markersCrossed',
    'returnMarkersRemaining',
    'tripTimeMs',
    'lastTripTimeMs',
    'sensors',
    'timers',
    'blockedBeepCount',
    'failsafeReason',
  ]) {
    assert.ok(
      new RegExp(`\\b${field}\\b`).test(typesCode),
      `TelemetrySnapshot missing field ${field}`
    );
  }
});

test('delivery_controller.cpp implements DT rollover safety, departure guards, and turnaround sub-phase', () => {
  const implCode = stripCppComments(fs.readFileSync(controllerSourcePath, 'utf8'));

  assert.match(implCode, /0x80000000u/, 'Missing uint32_t rollover-safe dt check');
  assert.match(implCode, /markerArmed_/, 'Missing markerArmed_ departure guard');
  assert.match(implCode, /prevBothBlack_/, 'Missing prevBothBlack_ rising-edge guard');
  assert.match(implCode, /markerCooldownMs_/, 'Missing markerCooldownMs_ debounce cooldown');
  assert.match(implCode, /ReturnPhase::TURNING_AROUND/, 'Missing turnaround phase');
  assert.match(implCode, /ReturnPhase::FOLLOWING_HOME/, 'Missing following-home phase');
  assert.match(implCode, /std::isfinite\(distanceCm\)/, 'Missing NaN/Inf distance guard');
  assert.match(implCode, /lineLossMs_\s*>\s*config_\.lineLossFailsafeMs/, 'Missing strict > 1000ms line-loss check');
  assert.match(implCode, /lastTripTimeMs_\s*=\s*tripTimeMs_/, 'Missing lastTripTimeMs handoff on trip completion');
  assert.match(implCode, /markerCooldownMs_\s*=\s*config_\.markerDebounceMs/, 'Missing turnaround exit marker cooldown');
  assert.match(implCode, /blockedCycleMs_\s*\/\s*config_\.blockedWaitMs/, 'Missing O(1) BLOCKED beep cycle division');
  assert.match(implCode, /lastSensors_\s*=\s*SensorInputs\{\}/, 'Missing lastSensors_ reset in reset()');
});

test('test_delivery_controller.cpp covers all 31 test cases T01-T31', () => {
  const testCode = fs.readFileSync(cppTestPath, 'utf8');
  for (let i = 1; i <= 31; i += 1) {
    const id = `T${String(i).padStart(2, '0')}`;
    assert.match(
      testCode,
      new RegExp(`test_${id}_`),
      `Missing C++ unit test function for ${id}`
    );
    assert.match(
      testCode,
      new RegExp(`\\{"${id}",\\s*test_${id}_`),
      `Missing ${id} registration in main() test table`
    );
  }
});

test('Compile and execute C++17 test_delivery_controller.cpp when compiler is present', (t) => {
  const compiler = findCompiler();
  if (!compiler) {
    t.skip('No C++17 compiler (g++/clang++/cl) installed in environment');
    return;
  }

  const outExe = path.join(
    __dirname,
    process.platform === 'win32' ? '.tmp_test_delivery_controller.exe' : '.tmp_test_delivery_controller'
  );
  const objFile = path.join(__dirname, '.tmp_delivery_controller.obj');

  try {
    const includeDir = path.join(coreDir, 'include');
    if (compiler.kind === 'gnu') {
      const compile = spawnSync(
        compiler.bin,
        [
          '-std=c++17',
          '-Wall',
          '-Wextra',
          '-Werror',
          `-I${includeDir}`,
          controllerSourcePath,
          cppTestPath,
          '-o',
          outExe,
        ],
        { encoding: 'utf8' }
      );
      assert.equal(compile.status, 0, `C++ compile failed:\n${compile.stderr}`);
    } else {
      const compile = spawnSync(
        compiler.bin,
        [
          '/std:c++17',
          '/W4',
          '/WX',
          '/EHsc',
          `/I${includeDir}`,
          controllerSourcePath,
          cppTestPath,
          `/Fo${objFile}`,
          `/Fe${outExe}`,
        ],
        { encoding: 'utf8' }
      );
      assert.equal(compile.status, 0, `MSVC compile failed:\n${compile.stdout}\n${compile.stderr}`);
    }

    const run = spawnSync(outExe, [], { encoding: 'utf8' });
    assert.equal(run.status, 0, `C++ unit tests failed:\n${run.stdout}\n${run.stderr}`);
    assert.match(run.stdout, /Passed 31\/31 tests\./);
  } finally {
    for (const f of [outExe, objFile]) {
      if (fs.existsSync(f)) {
        fs.unlinkSync(f);
      }
    }
  }
});
