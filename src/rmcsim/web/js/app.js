import { ArmScene } from './scene3d.js';
import { Player } from './player.js';
import { CodeEditor } from './editor.js';
import { api } from './api.js';
import { chainFrames, positionOf } from './kin.js';

const $ = (s, el = document) => el.querySelector(s);
const $$ = (s, el = document) => [...el.querySelectorAll(s)];
const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const fmt = (x, d = 3) => (x == null || !Number.isFinite(x) ? '—' : (Math.abs(x) < 5 * 10 ** -(d + 1) ? 0 : x).toFixed(d));
const deg = (r) => (r * 180) / Math.PI;
const STATUS_TEXT = { reachable: 'Alcanzable', unreachable: 'Fuera del espacio de trabajo', limits: 'Configuración no admisible (límites)', singular: 'Singularidad', no_convergence: 'Fallo de convergencia' };

const S = {
  model: null, cfg: null, q: [0, 0, 0], speed: 0.5, dynamic: false, mode: 'basic', tab: 'joints',
  selected: -1, target: null, trace: [], marks: [], qMin: null, qMax: null, fk: null, fkSeq: 0,
  prog: null, motionMeta: null, lastIK: null, lastIter: null, solved: JSON.parse(localStorage.getItem('rmc-solved') || '[]'),
};
let scene, player, editor, examples = [], challenges = [], currentChallenge = null, hints = {};

function toast(msg, kind = '', ms = 4200) {
  const t = $('#toast'); t.textContent = msg; t.className = `show ${kind}`;
  clearTimeout(toast._t); toast._t = setTimeout(() => (t.className = ''), ms);
}

// ===================================================================== state
function resetExtremes() { S.qMin = S.q.slice(); S.qMax = S.q.slice(); }

function setQ(q, { trace = true, fk = true } = {}) {
  S.q = q.slice();
  scene.setQ(S.q);
  S.qMin = S.qMin.map((v, i) => Math.min(v, q[i])); S.qMax = S.qMax.map((v, i) => Math.max(v, q[i]));
  const p = scene.tcp();
  if (trace) pushTrace(p);
  $('#hud-p').textContent = p.map((v) => fmt(v)).join(', ') + ' m';
  $('#hud-q').textContent = q.map((v, i) => fmt(v) + (S.cfg.joints[i].unit === 'rad' ? ` rad (${fmt(deg(v), 1)}°)` : ' m')).join('  ·  ');
  syncJointCards();
  if (fk) scheduleFK();
}
function pushTrace(p) {
  const last = S.trace[S.trace.length - 1];
  if (last && Math.hypot(p[0] - last[0], p[1] - last[1], p[2] - last[2]) < 0.004) return;
  S.trace.push(p.map((v) => +v.toFixed(5))); scene.addTrace(p);
  if (S.trace.length > 30000) S.trace = S.trace.filter((_, i) => i % 2 === 0);
}
function clearSession() { S.trace = []; S.marks = []; scene.clearTrace(); scene.clearMarks(); resetExtremes(); S.trace.push(scene.tcp()); }

let fkTimer = 0;
function scheduleFK() { clearTimeout(fkTimer); fkTimer = setTimeout(refreshFK, 60); }
async function refreshFK() {
  const seq = ++S.fkSeq;
  const rep = await api.fk(S.q, S.mode === 'engineering');
  if (seq !== S.fkSeq) return;
  S.fk = rep; renderCartesian(); renderTech(); renderFlags();
}

function renderFlags() {
  const r = S.fk; if (!r) return;
  const f = [];
  if (r.violations.length) f.push(['fuera de límites', '#c0392b']);
  if (r.singularities.length) f.push(['SINGULAR: ' + r.singularities.join(', '), '#8e44ad']);
  else if (r.near_singular) f.push(['cerca de singularidad', '#d68910']);
  const lims = S.cfg.joints;
  r.q.forEach((v, i) => { const span = lims[i].upper - lims[i].lower; if (Math.min(v - lims[i].lower, lims[i].upper - v) < 0.03 * span && !(lims[i].kind === 'R' && span >= 6.28)) f.push([`q${i + 1} en el límite`, '#d68910']); });
  $('#hud-flags').innerHTML = f.map(([t, c]) => `<span class="flag" style="background:${c}">${esc(t)}</span>`).join('');
}

// ===================================================================== motion
async function animate(kind, target) {
  if (S.prog?.running) return toast('Detén el programa antes de mover el brazo a mano.', 'bad');
  player.cancel();
  const res = await api.move(kind, S.q, target, S.speed, S.dynamic ? 'dynamic' : 'kinematic');
  if (!res.ok) { reportError(res); return false; }
  if (res.timeline.meta.empty) { setQ(res.timeline.q[0], { trace: false }); return true; }
  S.motionMeta = res.timeline.meta; renderAlgo();
  if (res.timeline.meta.warnings?.length) toast(res.timeline.meta.warnings.join(' '), '', 5000);
  $('#btn-stop-motion').hidden = false;
  const why = await player.play(res.timeline);
  $('#btn-stop-motion').hidden = true;
  if (why === 'done') setQ(res.timeline.q.at(-1), { trace: false });
  return why === 'done';
}
function reportError(res) {
  toast(`${STATUS_TEXT[res.category] || res.category}: ${res.message}`, 'bad', 6500);
  $$('.jcard').forEach((c) => c.classList.remove('bad'));
  (res.violations || []).forEach((v) => $(`.jcard[data-j="${Number(v.joint.slice(1)) - 1}"]`)?.classList.add('bad'));
  setIKStatus(res.category, res.message);
}
function onSample(q, p) { setQ(q, { trace: false, fk: false }); pushTrace(p); throttleFK(); }
let fkThrottle = 0;
function throttleFK() { const n = performance.now(); if (n - fkThrottle > 120) { fkThrottle = n; scheduleFK(); } }

// ===================================================================== joints panel
function buildJointCards() {
  const host = $('#joint-cards'); host.innerHTML = '';
  S.model.joints.forEach((j, i) => {
    const spec = S.cfg.joints[i], R = j.type === 'R';
    const step = R ? 0.05 : 0.02;
    const el = document.createElement('div');
    el.className = `jcard ${j.type}`; el.dataset.j = i;
    el.innerHTML = `<header><b>${j.name}</b><span class="chip">${R ? 'revoluta · giro' : 'prismática · desliza'} · ${spec.unit}</span>
      <span class="chip prov" title="El repositorio no documenta límites: valores didácticos editables (pestaña Espacio de trabajo)">límites provisionales</span></header>
      <div class="line"><button class="dec" title="Decrementar">−</button><input type="range" class="sl" min="${spec.lower}" max="${spec.upper}" step="0.001" value="${spec.home}">
      <button class="inc" title="Incrementar">+</button><input type="number" class="num" step="0.001" value="${spec.home}"></div>
      <div class="lims"><span class="lo">${fmt(spec.lower, 2)}</span><span class="degs"></span><span>paso <input type="number" class="step" value="${step}" step="${step}" style="width:4.6em"></span><span class="hi">${fmt(spec.upper, 2)}</span></div>
      <div class="jmsg"></div>`;
    host.appendChild(el);
    const sl = $('.sl', el), num = $('.num', el), stepIn = $('.step', el);
    sl.addEventListener('input', () => { if (S.prog?.running) { sl.value = S.q[i]; return; } player.cancel(); const q = S.q.slice(); q[i] = +sl.value; setQ(q); $('.jmsg', el).textContent = ''; el.classList.remove('bad'); });
    num.addEventListener('change', async () => {
      const v = parseFloat(num.value); const q = S.q.slice(); q[i] = v;
      const s = S.cfg.joints[i];
      if (!Number.isFinite(v) || v < s.lower - 1e-9 || v > s.upper + 1e-9) {
        el.classList.add('bad'); $('.jmsg', el).textContent = `Fuera de límites [${fmt(s.lower, 3)}, ${fmt(s.upper, 3)}] ${s.unit}: no se mueve.`; return;
      }
      el.classList.remove('bad'); $('.jmsg', el).textContent = ''; await animate('joint', q);
    });
    const bump = (sign) => { const q = S.q.slice(); const s = S.cfg.joints[i]; q[i] = Math.min(s.upper, Math.max(s.lower, q[i] + sign * (+stepIn.value || step))); animate('joint', q); };
    $('.dec', el).addEventListener('click', () => bump(-1)); $('.inc', el).addEventListener('click', () => bump(1));
    el.addEventListener('click', (e) => { if (!e.target.closest('input,button')) selectJoint(i); });
  });
}
function syncJointCards() {
  $$('.jcard').forEach((el, i) => {
    const v = S.q[i];
    const sl = $('.sl', el), num = $('.num', el);
    if (document.activeElement !== sl) sl.value = v;
    if (document.activeElement !== num) num.value = (+v).toFixed(4);
    $('.degs', el).textContent = S.cfg.joints[i].unit === 'rad' ? `${fmt(deg(v), 1)}°` : '';
  });
}
function selectJoint(i) {
  S.selected = i; scene.setSelected(i);
  $$('.jcard').forEach((el, k) => el.classList.toggle('sel', k === i));
  const info = $('#joint-info');
  if (i < 0) { info.innerHTML = '<span class="muted">Haz clic en un eslabón, motor o tarjeta para ver su articulación.</span>'; return; }
  const j = S.model.joints[i], s = S.cfg.joints[i], R = j.type === 'R';
  info.innerHTML = `<b>${j.name}</b>: ${R ? 'giro' : 'deslizamiento'} alrededor de/a lo largo de <b>z<sub>${j.axis_frame}</sub></b> (sistema ${esc(S.model.frame_names[j.axis_frame + 1] ?? j.axis_frame)}).<br>
   Sentido positivo: ${R ? `giro antihorario visto desde +z<sub>${j.axis_frame}</sub> (regla de la mano derecha)` : `hacia +z<sub>${j.axis_frame}</sub>`}.<br>
   Fila DH: θ=${fmt(j.theta, 4)}${R ? '+q' : ''}, d=${fmt(j.d, 3)}${R ? '' : '+q'}, a=${fmt(j.a, 3)}, α=${fmt(j.alpha, 4)}.<br>
   Posición inicial (HOME) ${s.home}; límites [${fmt(s.lower, 3)}, ${fmt(s.upper, 3)}] ${s.unit}; velocidad máx. ${s.vmax} ${s.unit}/s <span class="chip prov">provisional</span>.`;
  switchTab('joints');
}

// ===================================================================== cartesian panel
function renderCartesian() {
  const r = S.fk, p = scene.tcp();
  $('#cart-now').innerHTML = `<tr><th>Posición actual</th><td>x ${fmt(p[0], 4)}</td><td>y ${fmt(p[1], 4)}</td><td>z ${fmt(p[2], 4)}</td></tr>` + (r
    ? `<tr><th>Euler ZXZ (φ θ ψ)</th><td>${fmt(r.euler_zxz[0], 3)}</td><td>${fmt(r.euler_zxz[1], 3)}</td><td>${fmt(r.euler_zxz[2], 3)} rad</td></tr>` + (r.gimbal_lock ? '<tr><td colspan="4" class="muted small">Bloqueo de cardán (θ≈0 o π): φ y ψ no son independientes.</td></tr>' : '') : '');
  const err = $('#cart-err');
  if (S.target) {
    const e = S.target.map((v, k) => v - p[k]);
    err.innerHTML = `<tr><th>Error de posición</th><td>Δx ${fmt(e[0], 4)}</td><td>Δy ${fmt(e[1], 4)}</td><td>Δz ${fmt(e[2], 4)}</td></tr><tr><th>|error|</th><td colspan="3">${fmt(Math.hypot(...e), 5)} m</td></tr><tr><th>Error de orientación</th><td colspan="3" class="muted">no aplica (solo 3 GDL de posición)</td></tr>`;
  } else err.innerHTML = '';
}
function setTarget(p, { fill = true } = {}) {
  S.target = p ? p.map(Number) : null;
  if (fill && p) { $('#tx').value = (+p[0]).toFixed(3); $('#ty').value = (+p[1]).toFixed(3); $('#tz').value = (+p[2]).toFixed(3); }
  scene.setMarkerSet('target', S.target ? [{ p: S.target, label: 'objetivo', color: '#8e44ad', ring: true }] : []);
  renderCartesian();
}
const readTarget = () => ['tx', 'ty', 'tz'].map((id) => parseFloat($('#' + id).value));
function setIKStatus(cat, msg) { $('#ik-status').innerHTML = cat ? `<span class="badge ${cat}">${esc(STATUS_TEXT[cat] || cat)}</span> <span class="small">${esc(msg || '')}</span>` : ''; }
async function runIK() {
  const p = readTarget(); if (p.some((v) => !Number.isFinite(v))) return toast('Introduce X, Y, Z.', 'bad');
  setTarget(p, { fill: false });
  const r = await api.ik(p, S.q); S.lastIK = r; renderAlgo();
  setIKStatus(r.status, r.status === 'reachable' ? `${r.solutions.filter((s) => s.admissible).length} de ${r.solutions.length} soluciones admisibles` : `${r.solutions.length} solución(es) matemática(s), ninguna admisible`);
  const rows = r.solutions.map((s, i) => {
    const why = s.admissible ? 'admisible' : !s.within_limits ? 'límites' : s.near_singular ? 'singular' : 'error';
    return `<tr class="${i === r.best ? 'best' : s.admissible ? '' : 'bad'}"><td>${i + 1}</td><td>${fmt(s.q[0])}</td><td>${fmt(s.q[1])}</td><td>${fmt(s.q[2])}</td><td>${s.error.toExponential(1)}</td><td>${fmt(s.det, 2)}</td><td>${why}</td><td><button data-prev="${i}">ver</button> <button data-go="${i}" ${s.within_limits ? '' : 'disabled'}>ir</button></td></tr>`;
  }).join('');
  $('#ik-table').innerHTML = r.solutions.length ? `<table class="sol"><tr><th>#</th><th>q1</th><th>q2</th><th>q3</th><th>|FK−p|</th><th>det J</th><th>estado</th><th></th></tr>${rows}</table><p class="small muted">Resaltada: la admisible más cercana a la q actual. «ver» muestra el brazo fantasma.</p>` : '<p class="small muted">Sin solución matemática: el punto está fuera del espacio de trabajo.</p>';
  scene.setGhost(null);
  $$('#ik-table [data-prev]').forEach((b) => b.addEventListener('click', () => scene.setGhost(r.solutions[+b.dataset.prev].q)));
  $$('#ik-table [data-go]').forEach((b) => b.addEventListener('click', () => { scene.setGhost(null); animate('joint', r.solutions[+b.dataset.go].q); }));
}

// ===================================================================== technical panel
const matTable = (a, rows, cols, d = 3) => `<table class="mat">${Array.from({ length: rows }, (_, i) => `<tr>${Array.from({ length: cols }, (_, j) => `<td>${fmt(a[i * cols + j], d)}</td>`).join('')}</tr>`).join('')}</table>`;
function renderTech() {
  const r = S.fk; if (!r || S.mode !== 'engineering') return;
  const m = S.model;
  $('#tech-dh').innerHTML = `<p class="small muted">${esc(m.dh_convention)}. Joint → fila: ${m.joints.map((j) => j.name).join(', ')}.</p><table class="kv"><tr><th>fila</th><th>θ</th><th>d</th><th>a</th><th>α</th><th>q</th></tr>
    <tr><td>B→0</td><td colspan="5" class="muted">transformación fija (columna de altura L0)</td></tr>
    ${m.joints.map((j, i) => `<tr><td>${i}→${i + 1}</td><td>${fmt(j.theta, 3)}${j.type === 'R' ? ' + q' + (i + 1) : ''}</td><td>${fmt(j.d, 3)}${j.type === 'P' ? ' + q' + (i + 1) : ''}</td><td>${fmt(j.a, 3)}</td><td>${fmt(j.alpha, 3)}</td><td>${fmt(r.q[i], 4)} ${S.cfg.joints[i].unit}</td></tr>`).join('')}</table>`;
  const names = ['B→0 (fija)', ...m.joints.map((j, i) => `A${i + 1}(q${i + 1}): ${i}→${i + 1}`)];
  $('#tech-T').innerHTML = `<p class="small muted">Transformaciones entre sistemas consecutivos y acumuladas respecto a la base (p<sub>B</sub> = T·p<sub>i</sub>).</p>` +
    r.relative.map((t, i) => `<b class="small">${esc(names[i])}</b>${matTable(t, 4, 4)}`).join('') +
    r.frames.map((t, i) => (i === 0 ? '' : `<b class="small">T<sub>B,${i}</sub> (acumulada)</b>${matTable(t, 4, 4)}`)).join('');
  $('#tech-pose').innerHTML = `<table class="kv"><tr><th>p (m)</th><td>${r.position.map((v) => fmt(v, 4)).join('</td><td>')}</td></tr></table><b class="small">R (base ← sistema 3)</b>${matTable(r.rotation, 3, 3)}
    <table class="kv"><tr><th>φ, θ, ψ (rad)</th><td>${r.euler_zxz.map((v) => fmt(v, 4)).join('</td><td>')}</td></tr><tr><th>en grados</th><td>${r.euler_zxz.map((v) => fmt(deg(v), 2)).join('</td><td>')}</td></tr></table>${r.gimbal_lock ? '<p class="small">⚠ bloqueo de cardán</p>' : ''}`;
  const sing = r.singularities.length ? `<span class="badge singular">${esc(r.singularities.join(', '))}</span>` : r.near_singular ? '<span class="badge limits">cerca de singularidad</span>' : '<span class="badge reachable">regular</span>';
  $('#tech-jac').innerHTML = `<b class="small">J(q): ṗ = J q̇ (m/s por rad/s o m/s)</b>${matTable(r.jacobian, 3, 3, 4)}<table class="kv">
    <tr><th>det J = −d·w</th><td>${fmt(r.det, 5)} m²</td></tr><tr><th>valores singulares σ</th><td>${r.singular_values.map((v) => fmt(v, 3)).join(' · ')}</td></tr>
    <tr><th>número de condición</th><td>${r.condition == null ? '∞' : fmt(r.condition, 2)}</td></tr></table>${sing}
    <p class="small muted">σ pequeño ⇒ el efector no puede moverse con velocidad apreciable en esa dirección (elipsoide aplastado).</p>`;
  $('#tech-dyn').innerHTML = r.mass_matrix ? `<b class="small">M(q)+N²Jm (kg·m², kg)</b>${matTable(r.mass_matrix, 3, 3, 3)}<table class="kv"><tr><th>g(q)</th><td>${r.gravity_torque.map((v) => fmt(v, 2)).join('</td><td>')}</td></tr></table><p class="small muted">Unidades: N·m, N·m, N.</p>` : '';
  updateVelocity(); renderAlgo();
}
function updateVelocity() {
  const r = S.fk; if (!r) return;
  const qd = ['qd1', 'qd2', 'qd3'].map((id) => parseFloat($('#' + id).value) || 0);
  const v = [0, 1, 2].map((i) => r.jacobian[i * 3] * qd[0] + r.jacobian[i * 3 + 1] * qd[1] + r.jacobian[i * 3 + 2] * qd[2]);
  $('#tech-vel').innerHTML = `v = J·q̇ = (${v.map((x) => fmt(x, 4)).join(', ')}) m/s, |v| = ${fmt(Math.hypot(...v), 4)}`;
  scene.setVelocityArrow($('#chk-ellipsoid').checked ? scene.tcp() : null, v, 1.0);
  scene.setEllipsoid($('#chk-ellipsoid').checked ? scene.tcp() : null, r.svd_u, r.singular_values);
}
function renderAlgo() {
  const el = $('#tech-algo'); if (!el) return;
  const m = S.motionMeta, k = S.lastIK, it = S.lastIter;
  el.innerHTML = `<table class="kv">
   <tr><th>FK</th><td>producto de DH (rmc.kinematics)</td></tr>
   <tr><th>IK</th><td>forma cerrada · hasta 4 soluciones${k ? ` · último objetivo: <span class="badge ${k.status}">${esc(STATUS_TEXT[k.status])}</span>` : ''}</td></tr>
   ${k && k.solutions.length ? `<tr><th>error FK(IK(p))−p</th><td>${Math.max(...k.solutions.map((s) => s.error)).toExponential(1)} m</td></tr>` : ''}
   <tr><th>IK iterativa</th><td>${it ? `${esc(it.method)}: ${esc(STATUS_TEXT[it.status])}, ${it.iterations} it., error final ${it.final_error.toExponential(1)} m` : 'no ejecutada'}</td></tr>
   <tr><th>Último movimiento</th><td>${m?.peak_qd ? `${fmt(m.duration, 2)} s · modo ${m.mode} · long. ${fmt(m.path_length, 3)} m · min|det J| ${fmt(m.min_abs_det, 3)}` : '—'}</td></tr>
   ${m?.peak_qd ? `<tr><th>pico q̇</th><td>${m.peak_qd.map((v) => fmt(v, 3)).join(' · ')}</td></tr><tr><th>pico q̈</th><td>${m.peak_qdd.map((v) => fmt(v, 3)).join(' · ')}</td></tr>${m.peak_tau ? `<tr><th>par pico (calc.)</th><td>${m.peak_tau.map((v) => fmt(v, 1)).join(' · ')} N·m, N</td></tr>` : ''}` : ''}
   </table>`;
}

// iterative IK
async function runIter() {
  const p = readTarget(); if (p.some((v) => !Number.isFinite(v))) return toast('Define un objetivo (pestaña Cartesiano).', 'bad');
  const method = $('#iter-method').value;
  const r = await api.ikIter(p, S.q, method, parseFloat($('#iter-damp').value) || 0.05);
  S.lastIter = r; renderAlgo();
  const cv = $('#iter-plot'), g = cv.getContext('2d'); g.clearRect(0, 0, cv.width, cv.height);
  const errs = r.history.map((h) => Math.max(h.error, 1e-12)), lo = Math.log10(Math.min(...errs)), hi = Math.log10(Math.max(...errs));
  g.strokeStyle = '#2d6cdf'; g.beginPath();
  errs.forEach((e, i) => { const x = 8 + (i / Math.max(1, errs.length - 1)) * (cv.width - 16), y = 10 + ((hi - Math.log10(e)) / Math.max(1e-9, hi - lo)) * (cv.height - 24); i ? g.lineTo(x, y) : g.moveTo(x, y); }); g.stroke();
  g.fillStyle = '#555'; g.font = '11px sans-serif'; g.fillText(`log10 error: ${hi.toFixed(1)} → ${lo.toFixed(1)}  (${errs.length - 1} iteraciones)`, 8, cv.height - 3);
  $('#iter-out').innerHTML = `<span class="badge ${r.status}">${esc(STATUS_TEXT[r.status])}</span> q final = (${r.q.map((v) => fmt(v, 4)).join(', ')}) <button id="btn-iter-anim">Animar iteraciones</button>`;
  $('#btn-iter-anim').addEventListener('click', async () => { for (const h of r.history) { setQ(h.q); await new Promise((res) => setTimeout(res, 220)); } });
}

// ===================================================================== workspace panel
async function showWorkspace() { toast('Calculando espacio de trabajo…'); const ws = await api.workspace(8000); scene.setWorkspace(ws); toast('Espacio de trabajo calculado.', 'ok', 1500); $('#ws-info').innerHTML = `${ws.n} configuraciones muestreadas. Alcance máximo desde el eje de q1: <b>${fmt(ws.max_reach, 3)} m</b>. Cilindro prohibido de radio <b>${fmt(ws.inner_cylinder_radius, 2)} m</b> (A = L1+L3B). Rojo: |det J| &lt; umbral.`; }
const SLICE_COLORS = { 0: '#a5d6a7', 1: '#ef9a9a', 2: '#ffcc80', 3: '#ce93d8' };
let sliceData = null;
async function runSlice() {
  const axis = $('#sl-axis').value, value = parseFloat($('#sl-val').value);
  sliceData = await api.slice(axis, value, 41, 3.0); drawSlice();
}
function drawSlice() {
  if (!sliceData) return;
  const d = sliceData, cv = $('#slice-canvas'), g = cv.getContext('2d'), n = d.u.length, cell = cv.width / n;
  g.clearRect(0, 0, cv.width, cv.height);
  d.grid.forEach((row, i) => row.forEach((c, j) => { g.fillStyle = SLICE_COLORS[c]; g.fillRect(i * cell, cv.height - (j + 1) * cell, cell + 0.5, cell + 0.5); }));
  g.strokeStyle = '#789'; g.beginPath(); g.moveTo(cv.width / 2, 0); g.lineTo(cv.width / 2, cv.height); g.moveTo(0, cv.height / 2); g.lineTo(cv.width, cv.height / 2); g.stroke();
  g.fillStyle = '#222'; g.font = '11px sans-serif'; g.fillText(`${d.u_axis} →`, cv.width - 22, cv.height / 2 - 4); g.fillText(`${d.v_axis} ↑`, cv.width / 2 + 4, 12);
  const p = scene.tcp(), ia = 'xyz'.indexOf(d.axis);
  if (Math.abs(p[ia] - d.value) < 0.08) { const u = 'xyz'.indexOf(d.u_axis), v = 'xyz'.indexOf(d.v_axis), half = d.u.at(-1); g.fillStyle = '#111'; g.beginPath(); g.arc(((p[u] + half) / (2 * half)) * cv.width, cv.height - ((p[v] + half) / (2 * half)) * cv.height, 4, 0, 7); g.fill(); }
  $('#slice-legend').innerHTML = `Plano ${d.axis} = ${fmt(d.value, 2)} m. <span style="color:#2e7d32">■ alcanzable</span> <span style="color:#c62828">■ sin solución</span> <span style="color:#ef6c00">■ fuera de límites</span> <span style="color:#8e24aa">■ singular</span>. Clic en el mapa = nuevo objetivo.`;
}
function buildLimitsEditor() {
  const host = $('#limits-editor');
  host.innerHTML = `<p class="small muted">El repositorio no documenta límites ni velocidades: estos valores son didácticos y se pueden cambiar (afectan a deslizadores, IK, movimientos y espacio de trabajo).</p><table class="kv"><tr><th></th><th>mín</th><th>máx</th><th>vmáx/s</th></tr>${S.cfg.joints.map((j, i) => `<tr><th>${j.name} (${j.unit})</th>${['lower', 'upper', 'vmax'].map((k) => `<td><input type="number" step="0.05" data-i="${i}" data-k="${k}" value="${j[k]}" style="width:5.2em"></td>`).join('')}</tr>`).join('')}</table><div class="row"><button id="btn-limits">Aplicar límites</button></div>`;
  $('#btn-limits').addEventListener('click', async () => {
    const patch = [0, 1, 2].map((i) => Object.fromEntries(['lower', 'upper', 'vmax'].map((k) => [k, parseFloat($(`input[data-i="${i}"][data-k="${k}"]`).value)])));
    try { S.cfg = await api.setConfig({ joints: patch }); S.model.config = S.cfg; scene.updateModelConfig(S.cfg); buildJointCards(); syncJointCards(); selectJoint(S.selected); scene.setWorkspace(null); toast('Límites actualizados.', 'ok'); }
    catch (e) { toast('Límites no válidos: ' + e.message, 'bad'); }
  });
}

// ===================================================================== program panel
const P_ = () => S.prog;
function conLog(text, cls = '') { const c = $('#console'); const d = document.createElement('div'); if (cls) d.className = cls; d.textContent = text; c.appendChild(d); c.scrollTop = c.scrollHeight; }
function setProgStatus(html) { $('#prog-status').innerHTML = html; }
function renderVars(vars) { $('#vars-table').innerHTML = Object.entries(vars || {}).map(([k, v]) => `<tr><th>${esc(k)}</th><td>${esc(JSON.stringify(v))}</td></tr>`).join('') || '<tr><td class="muted">—</td></tr>'; }
function setProgButtons(running) {
  $('#btn-run').disabled = running; $('#btn-stop').disabled = !running; $('#btn-pause').disabled = !running;
  $('#btn-step').disabled = false; editor.readOnly = running;
}
function waitRelease(P) { return new Promise((res) => { P.release = res; }); }

async function runProgram({ stepFirst = false } = {}) {
  if (S.prog?.running) return;
  player.cancel(); scene.setGhost(null);
  const P = S.prog = { running: true, abort: false, halt: $('#chk-stepmode').checked || stepFirst, release: null };
  $('#console').innerHTML = ''; editor.setErrorLine(null); editor.setActiveLine(null); renderVars({});
  scene.clearMarks(); S.marks = [];
  setProgButtons(true); setProgStatus('Calculando el programa…');
  let res;
  try { res = await api.program(editor.value, S.q); } catch (e) { conLog('Error del servidor: ' + e.message, 'err'); P.running = false; setProgButtons(false); return; }
  const startQ = S.q.slice();
  for (const ev of res.events) {
    if (P.abort) break;
    if (ev.type === 'line') {
      editor.setActiveLine(ev.line); renderVars(ev.vars);
      if (P.halt) { setProgStatus(`Pausado antes de la línea ${ev.line}. Pulsa ⏭ Paso o ▶ Reanudar.`); $('#btn-pause').textContent = '▶ Reanudar'; await waitRelease(P); $('#btn-pause').textContent = '⏸ Pausa'; if (P.abort) break; }
      setProgStatus(`Ejecutando línea <b>${ev.line}</b>`);
    } else if (ev.type === 'motion') {
      setProgStatus(`Línea <b>${ev.line}</b>: <code>${esc(ev.label)}</code> · ${fmt(ev.duration, 2)} s${ev.meta.warnings?.length ? ' ⚠ ' + esc(ev.meta.warnings.join(' ')) : ''}`);
      S.motionMeta = ev.meta; renderAlgo();
      const why = await player.play(ev, { onSample });
      if (why === 'cancelled') break;
      setQ(ev.q.at(-1), { trace: false });
    } else if (ev.type === 'print') conLog(ev.text);
    else if (ev.type === 'mark') { S.marks.push({ label: ev.label, p: ev.p }); scene.addMark(ev.p, ev.label); conLog(`marca «${ev.label}» en (${ev.p.map((v) => fmt(v)).join(', ')})`, 'ok'); }
    else if (ev.type === 'error') {
      editor.setErrorLine(ev.line);
      conLog(`Línea ${ev.line} · ${STATUS_TEXT[ev.category] || ev.category}: ${ev.message}`, 'err');
      (ev.violations || []).forEach((v) => conLog(`  restricción incumplida: ${v.joint} = ${fmt(v.value, 4)} fuera de [${fmt(v.lower, 3)}, ${fmt(v.upper, 3)}]`, 'err'));
      toast(`Línea ${ev.line}: ${ev.message}`, 'bad', 7000);
    } else if (ev.type === 'end') renderVars(ev.vars);
  }
  const wasAborted = P.abort;
  P.running = false; setProgButtons(false); $('#btn-pause').textContent = '⏸ Pausa'; player.paused = false;
  if (!wasAborted) {
    setQ(res.final_q, { trace: false }); editor.setActiveLine(null);
    setProgStatus(res.ok ? `Programa terminado · ${fmt(res.total_time, 1)} s simulados · ${res.n_motions} movimientos` : '<span class="fb bad">El programa terminó con un error (ver salida).</span>');
    if (res.truncated) conLog('(registro de líneas truncado por longitud)');
  } else setProgStatus('Programa detenido.');
  void startQ;
}
function pauseResume() {
  const P = P_(); if (!P?.running) return;
  if (!P.halt) { P.halt = true; player.paused = true; $('#btn-pause').textContent = '▶ Reanudar'; setProgStatus('Pausado…'); }
  else { P.halt = $('#chk-stepmode').checked; player.paused = false; $('#btn-pause').textContent = '⏸ Pausa'; P.release?.(); }
}
function stepOnce() {
  const P = P_();
  if (!P?.running) { runProgram({ stepFirst: true }); return; }
  player.paused = false; P.halt = true; P.release?.();
}
function stopProgram() { const P = P_(); if (!P?.running) return; P.abort = true; player.cancel(); P.release?.(); }
async function restart() {
  stopProgram();
  while (S.prog?.running) await new Promise((r) => setTimeout(r, 20));
  player.cancel();
  await animate('joint', S.cfg.joints.map((j) => j.home));
  clearSession(); editor.setActiveLine(null); editor.setErrorLine(null);
  $('#console').innerHTML = ''; renderVars({}); setProgStatus('Reiniciado en HOME.');
}

// ===================================================================== challenges
async function initChallenges() {
  challenges = await api.challenges();
  const list = $('#challenge-list');
  list.innerHTML = challenges.map((c) => `<button data-id="${c.id}" class="${S.solved.includes(c.id) ? 'done' : ''}" title="${esc(c.title)}">${c.id}</button>`).join('') + '<p class="small muted">1–2 introducción · 3–4 cinemática · 5–7 y 10 programación · 8–9 ingeniería.</p>';
  $$('button', list).forEach((b) => b.addEventListener('click', () => openChallenge(+b.dataset.id)));
}
function openChallenge(id) {
  const c = challenges.find((x) => x.id === id); currentChallenge = c; hints[id] ??= 0;
  $$('#challenge-list button').forEach((b) => b.classList.toggle('on', +b.dataset.id === id));
  scene.setMarkerSet('chal', []); scene.setGuideCircle(null);
  if (c.target) { setTarget(c.target); scene.setMarkerSet('chal', [{ p: c.target, label: 'objetivo', color: '#8e44ad', ring: true }]); }
  if (c.points) scene.setMarkerSet('chal', Object.entries(c.points).map(([k, p]) => ({ p, label: k, color: '#8e44ad' })));
  if (id === 6) scene.setGuideCircle([-1.3, -1.3, 2.0], 0.3);
  const ans = c.answer?.type;
  const inputs = ans === 'joint_types' ? `<div class="row">${[1, 2, 3].map((i) => `<label>q${i} <select data-ans="t${i}"><option value="">?</option><option>R</option><option>P</option></select></label>`).join('')}</div>`
    : ans === 'fk_ik' ? '<div class="row xyz"><label>x <input type="number" step="0.001" data-ans="fx"></label><label>y <input type="number" step="0.001" data-ans="fy"></label><label>z <input type="number" step="0.001" data-ans="fz"></label><label>nº soluciones IK <input type="number" step="1" data-ans="nsol" style="width:4em"></label></div>'
    : ans === 'points' ? [1, 2, 3].map((k) => `<div class="row xyz"><span>P${k}</span><input type="number" step="0.01" data-ans="p${k}0"><input type="number" step="0.01" data-ans="p${k}1"><input type="number" step="0.01" data-ans="p${k}2"></div>`).join('')
    : ans === 'configs' ? [1, 2].map((k) => `<div class="row xyz"><span>q${k}</span><input type="number" step="0.01" data-ans="c${k}0"><input type="number" step="0.01" data-ans="c${k}1"><input type="number" step="0.01" data-ans="c${k}2"></div>`).join('') : '';
  $('#challenge-detail').innerHTML = `<b>${c.id}. ${esc(c.title)}</b> <span class="chip">${esc(c.level)}</span>
    <p><b>Objetivo.</b> ${esc(c.goal)}</p><ol>${c.instructions.map((s) => `<li>${esc(s)}</li>`).join('')}</ol>
    <p class="small"><b>Éxito:</b> ${esc(c.success)}</p>${inputs}
    <div class="row"><button class="primary" id="btn-check">Comprobar</button><button id="btn-hint">Pista (${hints[id]}/${c.hints.length})</button><button id="btn-chal-reset" title="Borra traza, marcas y recorrido registrado">Reiniciar intento</button></div>
    <div id="hints">${c.hints.slice(0, hints[id]).map((h, i) => `<div class="hint"><b>Pista ${i + 1}.</b> ${esc(h)}</div>`).join('')}</div><div id="chal-fb" class="fb"></div>`;
  $('#btn-hint').addEventListener('click', () => { if (hints[id] < c.hints.length) { hints[id]++; openChallenge(id); } });
  $('#btn-chal-reset').addEventListener('click', () => { clearSession(); toast('Intento reiniciado.'); });
  $('#btn-check').addEventListener('click', () => checkChallenge(c));
}
async function checkChallenge(c) {
  const g = (k) => parseFloat($(`[data-ans="${k}"]`)?.value);
  const answers = {};
  if (c.answer?.type === 'joint_types') answers.types = [1, 2, 3].map((i) => $(`[data-ans="t${i}"]`).value);
  if (c.answer?.type === 'fk_ik') { answers.position = ['fx', 'fy', 'fz'].map(g); answers.n_solutions = g('nsol'); }
  if (c.answer?.type === 'points') answers.points = [1, 2, 3].map((k) => [0, 1, 2].map((i) => g(`p${k}${i}`)));
  if (c.answer?.type === 'configs') answers.configs = [1, 2].map((k) => [0, 1, 2].map((i) => g(`c${k}${i}`)));
  const state = { q: S.q, q_min: S.qMin, q_max: S.qMax, trace: S.trace.slice(-8000), marks: S.marks, answers };
  const r = await api.check(c.id, JSON.parse(JSON.stringify(state, (k, v) => (typeof v === 'number' && !Number.isFinite(v) ? null : v))));
  const fb = $('#chal-fb'); fb.className = 'fb ' + (r.passed ? 'ok' : 'bad'); fb.textContent = (r.passed ? '✔ ' : '✘ ') + r.message;
  if (r.passed && !S.solved.includes(c.id)) { S.solved.push(c.id); localStorage.setItem('rmc-solved', JSON.stringify(S.solved)); $(`#challenge-list [data-id="${c.id}"]`).classList.add('done'); }
}

// ===================================================================== tabs and modes
const TABS = [
  ['joints', 'Articulaciones', ['basic', 'programming', 'engineering']],
  ['cartesian', 'Cartesiano', ['basic', 'programming', 'engineering']],
  ['program', 'Programación', ['programming', 'engineering']],
  ['tech', 'Técnico', ['engineering']],
  ['workspace', 'Espacio de trabajo', ['engineering']],
  ['challenges', 'Retos', ['basic', 'programming', 'engineering']],
];
function switchTab(name) {
  S.tab = name;
  $$('#tabs button').forEach((b) => b.classList.toggle('on', b.dataset.tab === name));
  $$('.panel').forEach((p) => p.classList.toggle('on', p.dataset.tab === name));
  if (name === 'tech') refreshFK();
  if (name === 'workspace') drawSlice();
}
function setMode(mode) {
  S.mode = mode; document.body.dataset.mode = mode;
  $$('#mode-switch button').forEach((b) => b.classList.toggle('on', b.dataset.mode === mode));
  const tabs = TABS.filter((t) => t[2].includes(mode));
  $('#tabs').innerHTML = tabs.map(([id, label]) => `<button data-tab="${id}">${label}</button>`).join('');
  $$('#tabs button').forEach((b) => b.addEventListener('click', () => switchTab(b.dataset.tab)));
  if (!tabs.some((t) => t[0] === S.tab)) S.tab = tabs[0][0];
  if (mode === 'programming' && !['program'].includes(S.tab) && S._lastMode !== mode) S.tab = 'program';
  S._lastMode = mode;
  switchTab(S.tab);
  if (mode !== 'engineering') { scene.setEllipsoid(null); scene.setVelocityArrow(null); }
  else { scene.setFramesVisible(true); $('#chk-frames').checked = true; }
  refreshFK();
}

// ===================================================================== boot
async function boot() {
  S.model = await api.model(); S.cfg = S.model.config; S.q = S.cfg.joints.map((j) => j.home);
  scene = new ArmScene($('#canvas-host'), S.model);
  player = new Player(onSample);
  resetExtremes();
  buildJointCards(); buildLimitsEditor();
  editor = new CodeEditor($('#editor-host'));
  examples = await api.examples();
  $('#example-select').innerHTML = examples.map((e) => `<option value="${e.id}">${esc(e.title)}</option>`).join('');
  editor.value = localStorage.getItem('rmc-code') || examples[1]?.code || '';
  editor.onChange = () => localStorage.setItem('rmc-code', editor.value);
  await initChallenges();

  // toolbar
  $$('#mode-switch button').forEach((b) => b.addEventListener('click', () => setMode(b.dataset.mode)));
  const applySkin = (skin, pal) => {
    $$('#skin-switch button').forEach((x) => x.classList.toggle('on', x.dataset.skin === skin));
    $('#skin-palette').hidden = skin !== 'industrial'; $('#skin-palette').value = pal;
    scene.setSkin(skin, pal);
    try { localStorage.setItem('rmc.skin', JSON.stringify({ skin, pal })); } catch { /* private mode */ }
  };
  $$('#skin-switch button').forEach((b) => b.addEventListener('click', () => applySkin(b.dataset.skin, $('#skin-palette').value)));
  $('#skin-palette').addEventListener('change', () => applySkin('industrial', $('#skin-palette').value));
  try { const sv = JSON.parse(localStorage.getItem('rmc.skin') || 'null'); if (sv && sv.skin === 'industrial') applySkin('industrial', sv.pal || 'kuka'); } catch { /* ignore */ }
  window.__skin = applySkin;
  $$('#cam-switch button').forEach((b) => b.addEventListener('click', () => { $$('#cam-switch button').forEach((x) => x.classList.toggle('on', x === b)); scene.setOrthographic(b.dataset.cam === 'ortho'); }));
  $$('#view-switch button').forEach((b) => b.addEventListener('click', () => scene.setView(b.dataset.view)));
  $('#btn-reset-view').addEventListener('click', () => scene.resetView());
  $('#chk-frames').addEventListener('change', (e) => scene.setFramesVisible(e.target.checked));
  $('#chk-axes').addEventListener('change', (e) => scene.setAxesVisible(e.target.checked));
  $('#chk-limits').addEventListener('change', (e) => scene.setLimitsVisible(e.target.checked));
  $('#chk-trace').addEventListener('change', (e) => scene.setTraceVisible(e.target.checked));
  $('#btn-clear-trace').addEventListener('click', () => { clearSession(); });
  $('#btn-stop-motion').addEventListener('click', () => player.cancel());
  scene.onPick = (i) => selectJoint(i);
  scene.setLimitsVisible(true);

  // joints panel
  $('#speed').addEventListener('input', (e) => { S.speed = +e.target.value / 100; $('#speed-out').textContent = `${e.target.value} %`; });
  $('#chk-dynamic').addEventListener('change', (e) => { S.dynamic = e.target.checked; toast(S.dynamic ? 'Modo dinámico: los movimientos se reproducen sobre el modelo dinámico (par calculado).' : 'Modo cinemático.'); });
  $('#btn-home').addEventListener('click', () => animate('joint', S.cfg.joints.map((j) => j.home)));
  $('#btn-home-now').addEventListener('click', () => { player.cancel(); setQ(S.cfg.joints.map((j) => j.home)); });
  $('#limits-note').textContent = 'Límites provisionales (ver Espacio de trabajo).';

  // cartesian
  $('#btn-ik').addEventListener('click', runIK);
  $('#btn-go-joint').addEventListener('click', () => { const p = readTarget(); setTarget(p, { fill: false }); animate('to', p); });
  $('#btn-go-line').addEventListener('click', () => { const p = readTarget(); setTarget(p, { fill: false }); animate('linear', p); });
  $('#btn-target-here').addEventListener('click', () => setTarget(scene.tcp()));
  $('#btn-target-clear').addEventListener('click', () => { setTarget(null); $('#ik-table').innerHTML = ''; setIKStatus(null); scene.setGhost(null); });
  ['tx', 'ty', 'tz'].forEach((id) => $('#' + id).addEventListener('input', () => { const p = readTarget(); if (p.every(Number.isFinite)) setTarget(p, { fill: false }); }));

  // program
  $('#btn-example').addEventListener('click', () => { editor.value = examples.find((e) => e.id === $('#example-select').value).code; localStorage.setItem('rmc-code', editor.value); });
  $('#btn-run').addEventListener('click', () => runProgram());
  $('#btn-pause').addEventListener('click', pauseResume);
  $('#btn-step').addEventListener('click', stepOnce);
  $('#btn-stop').addEventListener('click', stopProgram);
  $('#btn-restart').addEventListener('click', restart);
  $('#play-rate').addEventListener('input', (e) => { player.rate = +e.target.value / 100; $('#play-rate-out').textContent = `×${player.rate}`; });

  // technical + workspace
  ['qd1', 'qd2', 'qd3'].forEach((id) => $('#' + id).addEventListener('input', updateVelocity));
  $('#chk-ellipsoid').addEventListener('change', updateVelocity);
  $('#btn-iter').addEventListener('click', runIter);
  $('#btn-ws').addEventListener('click', showWorkspace);
  $('#btn-ws-hide').addEventListener('click', () => scene.setWorkspace(null));
  $('#btn-slice').addEventListener('click', runSlice);
  $('#slice-canvas').addEventListener('click', (e) => {
    if (!sliceData) return; const r = e.target.getBoundingClientRect(), d = sliceData, half = d.u.at(-1);
    const u = ((e.clientX - r.left) / r.width) * 2 * half - half, v = half - ((e.clientY - r.top) / r.height) * 2 * half;
    const p = [0, 0, 0]; p['xyz'.indexOf(d.axis)] = d.value; p['xyz'.indexOf(d.u_axis)] = u; p['xyz'.indexOf(d.v_axis)] = v;
    setTarget(p); switchTab('cartesian'); runIK();
  });

  const params = new URLSearchParams(location.search);
  clearSession();
  setMode(params.get('mode') || 'basic');
  selectJoint(-1);
  setQ(S.q);
  window.__sim = { S, scene, setQ, api, chainFrames, positionOf, animate, runProgram, player, editor, setMode, switchTab, setTarget, openChallenge };
  document.body.dataset.ready = '1';
}
boot().catch((e) => { document.body.insertAdjacentHTML('afterbegin', `<pre style="color:#b00;padding:1em">Error al iniciar: ${esc(e.stack || e)}</pre>`); console.error(e); });
