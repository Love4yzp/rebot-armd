// Loader of the armd jog WASM module (kin_abi 3, wasm-jog-spec 1.3 / 1.6.5 P2). No DOM access:
// the same file runs in the cockpit and in Node (scripts/jog_wasm_parity.mjs). CommonJS or a
// global `ArmdJogWasm`.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.ArmdJogWasm = factory();
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  'use strict';
  const KIN_ABI = 3;
  const IO = {
    Q_RESEED: 0, Q_MEAS: 8, ECHO: 16, TWIST: 24, FRAME: 30, DT: 31, SPEED_SCALE: 32, FLAGS: 33, MODE: 34,
    Q_TARGET: 40, TCP: 48, STATUS: 54, LIMITED: 55, SCALE: 56, LAG: 57, RESIDUAL: 58, LEN: 64,
  };
  const STEP_MODE = { CARTESIAN: 0, JOINT_RATE: 1 };
  const LIMITED = {
    LINEAR_CAP: 1 << 8,
    ANGULAR_CAP: 1 << 9,
    VELOCITY: 1 << 10,
    LAG_CAP: 1 << 11,
    ECHO_HOLD: 1 << 12,
    POSITION_LIMIT: 1 << 13,
    LAG_HOLD: 1 << 14,
    FLOOR: 1 << 15,
  };
  const STATUS = ['OK', 'SINGULAR', 'REFUSED', 'BRANCH', 'INVALID_INPUT', 'INVALID_HANDLE'];
  const enc = new TextEncoder();
  const dec = new TextDecoder();

  // One wrapper per instance: the module has one model slot, so two wrappers would hold views
  // into storage the other one frees.
  const wrappers = new WeakMap();

  class JogWasm {
    constructor(instance) {
      const existing = wrappers.get(instance.exports);
      if (existing) return existing;
      wrappers.set(instance.exports, this);
      this.x = instance.exports;
      this.handle = 0;
      this._io = null;
      this._ioBuf = null;
      this._ioPtr = 0;
      if (this.x.armd_jog_abi() !== KIN_ABI) throw new Error(`kin_abi ${this.x.armd_jog_abi()} != ${KIN_ABI}`);
    }

    static async load(bytes) {
      const { instance } = await WebAssembly.instantiate(bytes, {});
      return new JogWasm(instance);
    }

    _pair(r) {
      const v = BigInt.asUintN(64, BigInt(r));
      return [Number(v >> 32n), Number(v & 0xffffffffn)];
    }

    /** Calls a `(ptr, len) -> u64` JSON export; frees request and result. */
    _json(fn, text) {
      const bytes = enc.encode(text);
      const ptr = this.x.armd_alloc(bytes.length);
      new Uint8Array(this.x.memory.buffer, ptr, bytes.length).set(bytes);
      let out;
      try {
        const [rp, rl] = this._pair(fn(ptr, bytes.length));
        out = dec.decode(new Uint8Array(this.x.memory.buffer, rp, rl).slice());
        this.x.armd_free_result(rp, rl);
      } finally {
        this.x.armd_dealloc(ptr, bytes.length);
      }
      return JSON.parse(out);
    }

    callJson(request) { return this._json(this.x.armd_call_json, JSON.stringify(request)); }

    /** `model`: the GET /api/v1/kinematics/model body or a bare snapshot (object or JSON text). */
    init(model) {
      const r = this._json(this.x.armd_jog_init, typeof model === 'string' ? model : JSON.stringify(model));
      if (r.ok) { this.handle = r.handle; this._io = null; }
      return r;
    }

    /** The IO block of the current slot; rebuilt when the slot or the memory changed. */
    io() {
      const p = this.x.armd_jog_io(this.handle);
      if (!p) { this._io = null; throw new Error('INVALID_HANDLE'); }
      if (!this._io || this._ioPtr !== p || this._ioBuf !== this.x.memory.buffer) {
        this._ioPtr = p;
        this._ioBuf = this.x.memory.buffer;
        this._io = new Float64Array(this._ioBuf, p, IO.LEN);
      }
      return this._io;
    }

    step() { return this.x.armd_jog_step(this.handle); }
    commit() { return this.x.armd_jog_commit(this.handle); }
    free() { const s = this.x.armd_jog_free(this.handle); this.handle = 0; this._io = null; return s; }
  }

  return { JogWasm, IO, STEP_MODE, LIMITED, STATUS, KIN_ABI };
});
