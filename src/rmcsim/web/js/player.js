// Plays sampled timelines (from the server) with pause / resume / cancel.
export class Player {
  constructor(onSample) {
    this.onSample = onSample; // (q, p, tau, progress)
    this.rate = 1; this.paused = false; this._cancel = null;
  }
  cancel() { if (this._cancel) this._cancel(); }
  get playing() { return !!this._cancel; }

  /** Resolves 'done' or 'cancelled'. */
  play(tl, { onSample } = {}) {
    this.cancel();
    return new Promise((resolve) => {
      const T = tl.duration, n = tl.t.length;
      if (n <= 1 || T <= 0) { resolve('done'); return; }
      let t = 0, last = null, raf = 0, idx = 0;
      const finish = (why) => { cancelAnimationFrame(raf); this._cancel = null; resolve(why); };
      this._cancel = () => finish('cancelled');
      const emit = (tt) => {
        while (idx < n - 2 && tl.t[idx + 1] <= tt) idx++;
        const t0 = tl.t[idx], t1 = tl.t[idx + 1];
        const a = t1 > t0 ? Math.min(Math.max((tt - t0) / (t1 - t0), 0), 1) : 0;
        const lerp = (A, B) => A.map((v, k) => v + a * (B[k] - v));
        const q = lerp(tl.q[idx], tl.q[idx + 1]), p = lerp(tl.p[idx], tl.p[idx + 1]);
        const tau = tl.tau ? lerp(tl.tau[idx], tl.tau[idx + 1]) : null;
        (onSample || this.onSample)(q, p, tau, tt / T);
      };
      const frame = (now) => {
        if (last == null) last = now;
        const dt = Math.min((now - last) / 1000, 0.1);
        last = now;
        if (!this.paused) t += dt * this.rate;
        if (t >= T) { (onSample || this.onSample)(tl.q[n - 1], tl.p[n - 1], tl.tau ? tl.tau[n - 1] : null, 1); finish('done'); return; }
        emit(t);
        raf = requestAnimationFrame(frame);
      };
      emit(0);
      raf = requestAnimationFrame(frame);
    });
  }
}
