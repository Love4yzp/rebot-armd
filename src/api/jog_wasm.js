// Loader of the armd jog WASM module (kin_abi 1, wasm-jog-spec 1.3). No DOM access: the same
// file runs in the cockpit and in Node (scripts/jog_wasm_parity.mjs). CommonJS or a global
// `ArmdJogWasm`.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.ArmdJogWasm = factory();
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  'use strict';
  const KIN_ABI = 1;
  const IO = {
    Q_RESEED: 0, Q_MEAS: 8, ECHO: 16, TWIST: 24, FRAME: 30, DT: 31, SPEED_SCALE: 32, FLAGS: 33,
    Q_TARGET: 40, TCP: 48, STATUS: 54, LIMITED: 55, SCALE: 56, LAG: 57, RESIDUAL: 58, LEN: 64,
  };
  const STATUS = ['OK', 'SINGULAR', 'REFUSED', 'BRANCH', 'INVALID_INPUT', 'INVALID_HANDLE'];
  const enc = new TextEncoder();
  const dec = new TextDecoder();

  class JogWasm {
    constructor(instance) {
      this.x = instance.exports;
      this.handle = 0;
      this._io = null;
      this._ioBuf = null;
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

    /** The IO block; rebuilt when memory grew. */
    io() {
      if (!this._io || this._ioBuf !== this.x.memory.buffer) {
        const p = this.x.armd_jog_io(this.handle);
        if (!p) throw new Error('INVALID_HANDLE');
        this._ioBuf = this.x.memory.buffer;
        this._io = new Float64Array(this._ioBuf, p, IO.LEN);
      }
      return this._io;
    }

    step() { return this.x.armd_jog_step(this.handle); }
    commit() { return this.x.armd_jog_commit(this.handle); }
    free() { const s = this.x.armd_jog_free(this.handle); this.handle = 0; this._io = null; return s; }
  }

  return { JogWasm, IO, STATUS, KIN_ABI };
});
