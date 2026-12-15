// Small synchronized time-series plots (canvas 2D). They draw numbers computed by the server.
const COLORS = ['#e67e22', '#2d6cdf', '#27ae60', '#8e44ad', '#c0392b', '#16a085', '#7f8c8d', '#d4ac0d'];

export class Plot {
  constructor(host, title, unit) {
    this.title = title; this.unit = unit;
    host.insertAdjacentHTML('beforeend', `<div class="plotbox"><div class="plothead"><b>${title}</b> <span class="muted small">${unit}</span><span class="legend"></span></div><canvas height="120"></canvas></div>`);
    const box = host.lastElementChild;
    this.canvas = box.querySelector('canvas'); this.legend = box.querySelector('.legend');
    this.data = null; this.cursor = null; this.note = null;
  }
  /** t: number[], series: [{name, v: number[]}] */
  set(t, series, note = null) { this.data = { t, series }; this.note = note; this.draw(); }
  clear(note = null) { this.data = null; this.note = note; this.draw(); }
  setCursor(tc) { this.cursor = tc; this.draw(); }
  draw() {
    const c = this.canvas, dpr = window.devicePixelRatio || 1;
    const W = c.clientWidth || 380, H = 120;
    if (c.width !== Math.round(W * dpr)) { c.width = Math.round(W * dpr); c.height = H * dpr; }
    const g = c.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
    g.font = '10px system-ui'; g.fillStyle = '#6b7886';
    if (!this.data || !this.data.t.length) { g.fillText(this.note || 'sin datos', 8, 20); this.legend.innerHTML = ''; return; }
    const { t, series } = this.data;
    const L = 38, R = 6, T = 6, B = 16, w = W - L - R, h = H - T - B;
    const t0 = t[0], t1 = Math.max(t[t.length - 1], t0 + 1e-6);
    let lo = Infinity, hi = -Infinity;
    series.forEach((s) => s.v.forEach((x) => { if (x != null && Number.isFinite(x)) { lo = Math.min(lo, x); hi = Math.max(hi, x); } }));
    if (!Number.isFinite(lo)) { g.fillText('sin datos', 8, 20); return; }
    if (hi - lo < 1e-9) { lo -= 0.5; hi += 0.5; }
    const pad = (hi - lo) * 0.06; lo -= pad; hi += pad;
    const X = (x) => L + ((x - t0) / (t1 - t0)) * w, Y = (y) => T + (1 - (y - lo) / (hi - lo)) * h;
    g.strokeStyle = '#e3e8ed'; g.lineWidth = 1;
    for (let k = 0; k <= 4; k++) {
      const y = T + (k / 4) * h, val = hi - (k / 4) * (hi - lo);
      g.beginPath(); g.moveTo(L, y); g.lineTo(L + w, y); g.stroke(); g.fillText(val.toFixed(Math.abs(val) < 10 ? 2 : 1), 2, y + 3);
    }
    for (let k = 0; k <= 4; k++) { const x = L + (k / 4) * w; g.fillText((t0 + (k / 4) * (t1 - t0)).toFixed(1) + ' s', Math.min(x - 8, W - 30), H - 3); }
    series.forEach((s, i) => {
      g.strokeStyle = COLORS[i % COLORS.length]; g.lineWidth = 1.5; g.beginPath(); let pen = false;
      s.v.forEach((x, k) => { if (x == null || !Number.isFinite(x)) { pen = false; return; } const px = X(t[k]), py = Y(x); if (!pen) { g.moveTo(px, py); pen = true; } else g.lineTo(px, py); });
      g.stroke();
    });
    this.legend.innerHTML = series.map((s, i) => `<span style="color:${COLORS[i % COLORS.length]}">━ ${s.name}</span>`).join(' ');
    if (this.cursor != null && this.cursor >= t0 && this.cursor <= t1) {
      g.strokeStyle = '#111'; g.setLineDash([3, 3]); g.beginPath(); g.moveTo(X(this.cursor), T); g.lineTo(X(this.cursor), T + h); g.stroke(); g.setLineDash([]);
    }
  }
}

/** Four plots fed by one recording {t, q, qd, p, tau|null, names, units, tauNote}. */
export class PlotSet {
  constructor(host) {
    host.innerHTML = '';
    this.pq = new Plot(host, 'Articulaciones q(t)', 'rad · m');
    this.pqd = new Plot(host, 'Velocidades q̇(t)', 'rad/s · m/s');
    this.pp = new Plot(host, 'Punta p(t)', 'm');
    this.ptau = new Plot(host, 'Esfuerzos τ(t)', 'N·m · N');
    this.all = [this.pq, this.pqd, this.pp, this.ptau];
  }
  set(rec) {
    if (!rec || !rec.t.length) { this.all.forEach((p) => p.clear('Ejecuta un movimiento o un programa')); return; }
    const col = (A, j) => A.map((row) => row[j]);
    const n = rec.q[0].length;
    this.pq.set(rec.t, Array.from({ length: n }, (_, j) => ({ name: rec.names[j], v: col(rec.q, j) })));
    this.pqd.set(rec.t, Array.from({ length: n }, (_, j) => ({ name: rec.names[j], v: col(rec.qd, j) })));
    this.pp.set(rec.t, ['x', 'y', 'z'].map((nm, j) => ({ name: nm, v: col(rec.p, j) })));
    if (rec.tau) this.ptau.set(rec.t, Array.from({ length: n }, (_, j) => ({ name: rec.names[j], v: col(rec.tau, j) })));
    else this.ptau.clear(rec.tauNote || 'no disponible (faltan datos físicos o modo cinemático)');
  }
  cursor(t) { this.all.forEach((p) => p.setCursor(t)); }
}
