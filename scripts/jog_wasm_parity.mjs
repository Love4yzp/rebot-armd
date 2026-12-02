// Replays the native jog parity vectors in the WASM module (wasm-jog-spec A2 / §4 CI job).
//   node scripts/jog_wasm_parity.mjs <armd_jog.wasm> <vectors.json> [served.wasm]
// Vectors: ARMD_JOG_VECTORS_OUT=<file> cargo test --features testing --test test_jog parity.
// Also checks the sandbox exports (armd_call_json version, armd_alloc / armd_dealloc /
// armd_free_result) and, given `served.wasm`, that its sha256 equals the artifact's.
import { readFileSync } from 'node:fs';
import { createHash } from 'node:crypto';
import { createRequire } from 'node:module';

const require = createRequire(import.meta.url);
const { JogWasm, IO } = require('../src/api/jog_wasm.js');
const [wasmPath, vecPath, servedPath] = process.argv.slice(2);
if (!wasmPath || !vecPath) { console.error('usage: jog_wasm_parity.mjs <wasm> <vectors.json> [served.wasm]'); process.exit(2); }

const bytes = readFileSync(wasmPath);
const sha = (b) => createHash('sha256').update(b).digest('hex');
const vectors = JSON.parse(readFileSync(vecPath, 'utf8'));
const jog = await JogWasm.load(bytes);
let fail = 0;
const check = (ok, msg) => { if (!ok) { fail++; if (fail < 20) console.error('FAIL', msg); } };

// sandbox exports unchanged
const ver = jog.callJson({ op: 'version' });
check(ver && ver.ok !== false, `armd_call_json version: ${JSON.stringify(ver)}`);
for (const e of ['armd_alloc', 'armd_dealloc', 'armd_free_result', 'armd_call_json', 'armd_jog_abi', 'armd_jog_init', 'armd_jog_io', 'armd_jog_step', 'armd_jog_commit', 'armd_jog_free']) {
  check(typeof jog.x[e] === 'function', `export ${e}`);
}

let maxQ = 0, maxTcp = 0, steps = 0, statusMismatch = 0;
for (const prof of vectors.profiles) {
  const r = jog.init(prof.snapshot);
  check(r.ok, `${prof.name} init: ${JSON.stringify(r)}`);
  if (!r.ok) continue;
  for (const seq of prof.sequences) {
    const io = jog.io();
    io.fill(0);
    io.set(seq.seed, IO.Q_RESEED);
    io[IO.FLAGS] = 1;
    for (const s of seq.steps) {
      io.set(s.q_meas, IO.Q_MEAS);
      io.set(s.echo, IO.ECHO);
      io.set(s.twist, IO.TWIST);
      io[IO.FRAME] = s.frame; io[IO.DT] = s.dt_s; io[IO.SPEED_SCALE] = s.speed_scale;
      const st = jog.step();
      const out = jog.io();
      steps++;
      if (st !== s.status) { statusMismatch++; check(false, `${prof.name} step ${steps}: status ${st} != ${s.status}`); }
      for (let i = 0; i < prof.arm_dof; i++) maxQ = Math.max(maxQ, Math.abs(out[IO.Q_TARGET + i] - s.q_target[i]));
      for (let i = 0; i < 3; i++) maxTcp = Math.max(maxTcp, Math.abs(out[IO.TCP + i] - s.tcp[i]));
      check(out[IO.LIMITED] === s.limited, `${prof.name} step ${steps}: limited ${out[IO.LIMITED]} != ${s.limited}`);
      if (s.commit) jog.commit();
    }
  }
  check(jog.free() === 0, `${prof.name} free`);
}
check(jog.step() === 5, 'stale handle -> INVALID_HANDLE');
check(maxQ <= 1e-9, `max |dq| ${maxQ}`);
check(maxTcp <= 1e-9, `max |dtcp| ${maxTcp}`);
if (servedPath) check(sha(readFileSync(servedPath)) === sha(bytes), 'served bytes sha256 differs from the artifact');
console.log(JSON.stringify({ wasm_bytes: bytes.length, sha256: sha(bytes), profiles: vectors.profiles.length, steps, status_mismatch: statusMismatch, max_q_diff_rad: maxQ, max_tcp_diff_m: maxTcp, failures: fail }));
process.exit(fail ? 1 : 0);
