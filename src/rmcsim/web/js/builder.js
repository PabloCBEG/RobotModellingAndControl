// Robot builder UI. All maths/validation live on the server (/api/robot/*); this file edits the
// robot description (plain JSON), asks the server to analyse it, and shows what comes back.
import { post, get } from './api.js';
import { RobotView } from './robot3d.js';
import { CodeEditor } from './editor.js';
import { PlotSet } from './plots.js';

const $ = (s, r = document) => r.querySelector(s);
const esc = (t) => String(t ?? '').replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const fmt = (v, d = 4) => (v === null || v === undefined || Number.isNaN(v) ? '—' : Number(v).toFixed(d).replace(/\.?0+$/, '') || '0');
const deg = (r) => (r * 180 / Math.PI).toFixed(1) + '°';
const JTYPES = { R: 'Revoluta', P: 'Prismática', H: 'Helicoidal', F: 'Fija' };
const COMPOSITES = { C: 'Cilíndrica (R+P)', S: 'Esférica (3R)', PL: 'Plana (P+P+R)' };
const LS_CUR = 'rmc.robot.current', LS_LIB = 'rmc.robot.library';
const TABS = [['library', 'Biblioteca'], ['builder', 'Constructor'], ['kin', 'Cinemática'], ['motion', 'Movimiento'], ['prog', 'Programación'], ['dyn', 'Dinámica'], ['work', 'Espacio de trabajo'], ['status', 'Análisis']];

const S = { robot: null, q: [], a: null, valid: false, issues: [], sel: { kind: 'link', id: 'base' }, undo: [], redo: [], tab: 'builder', busy: false, again: false, cloud: null, ik: null, wsInfo: null, cmp: null, dynx: null, playing: false, play: null, prog: null, rec: null, mv: { kind: 'joint', speed: 0.5, duration: '', dynamics: false } };
const view = new RobotView($('#canvas-host'));

// ---------------------------------------------------------------------------------- helpers
function toast(msg, kind = '') {
  const t = $('#toast'); t.textContent = msg; t.className = 'show ' + kind;
  clearTimeout(toast._t); toast._t = setTimeout(() => (t.className = ''), 3200);
}
const movingCount = (r) => r.joints.filter((j) => j.type !== 'F').length;
const joint = (id) => S.robot.joints.find((j) => j.id === id);
const linkOf = (id) => S.robot.links.find((l) => l.id === id);
const clone = (o) => JSON.parse(JSON.stringify(o));
function getPath(o, path) { return path.split('.').reduce((a, k) => (a == null ? a : a[k]), o); }
function setPath(o, path, v) {
  const ks = path.split('.'); const last = ks.pop();
  const t = ks.reduce((a, k) => a[k], o); t[last] = v;
}

// ---------------------------------------------------------------------------------- state flow
function persist() { try { localStorage.setItem(LS_CUR, JSON.stringify(S.robot)); } catch { /* storage may be unavailable */ } }

/** Replace the robot (structural change): history, analysis, full rebuild. */
async function setRobot(robot, { record = true, resetQ = false } = {}) {
  if (record && S.robot) { S.undo.push(JSON.stringify(S.robot)); if (S.undo.length > 60) S.undo.shift(); S.redo = []; }
  S.robot = robot;
  if (resetQ || S.q.length !== movingCount(robot)) S.q = [];
  persist();
  await refresh(true);
}

async function refresh(structural) {
  const wantDyn = S.tab === 'dyn' || S.tab === 'status';
  const a = await post('/api/robot/analyze', { robot: S.robot, q: S.q.length ? S.q : null, dynamics: wantDyn });
  S.issues = a.issues || [];
  S.valid = !!a.valid;
  if (a.valid) {
    S.a = a; S.q = a.q.slice();
    if (structural) { view.setModel(a); view.frameRobot(Math.max(0.5, reachOf(a))); } else view.setPose(a);
  }
  if (!a.valid && !S.a) S.a = null;
  renderAll(structural);
}
const reachOf = (a) => Math.max(...a.links.map((l) => Math.hypot(l.T[3], l.T[7], l.T[11])), 0.5);

/** Pose-only update (sliders): throttled, latest wins. */
async function refreshPose() {
  if (S.busy) { S.again = true; return; }
  S.busy = true;
  try { await refresh(false); } finally { S.busy = false; }
  if (S.again) { S.again = false; refreshPose(); }
}

async function edit(op, args) {
  const r = await post('/api/robot/edit', { robot: S.robot, op, args });
  if (!r.ok) { toast(r.message, 'bad'); return null; }
  await setRobot(r.robot);
  return r.robot;
}

// ---------------------------------------------------------------------------------- panels
function renderAll(structural) {
  $('#robot-name').textContent = S.robot ? S.robot.name : '';
  const bad = S.issues.filter((i) => i.level === 'error');
  const banner = $('#issues-banner');
  banner.hidden = bad.length === 0;
  banner.innerHTML = bad.length ? `<b>No se puede analizar ni simular este robot:</b><ul>${bad.map((i) => `<li>${esc(i.message)}</li>`).join('')}</ul>` : '';
  if (S.valid && S.a) {
    $('#hud-p').textContent = S.a.tip.position.map((v) => fmt(v, 3)).join(', ');
    $('#hud-q').textContent = S.a.q.map((v, i) => fmt(v, 3)).join(', ') || '—';
    const fl = $('#hud-flags'); fl.innerHTML = '';
    if (S.a.singularity.singular) fl.innerHTML += '<span class="flag" style="background:#8e44ad">singular</span>';
    if (S.a.violations.length) fl.innerHTML += '<span class="flag" style="background:#c0392b">fuera de límites</span>';
  }
  const t = S.tab;
  if (structural || t === 'builder') renderBuilder();
  if (t === 'kin') renderKin(structural);
  if (t === 'motion' && (structural || !$('#mv-form'))) renderMotion();
  if (t === 'prog') renderProgIfNeeded(structural);
  if (t === 'dyn') renderDyn();
  if (t === 'status') renderStatus();
  if (t === 'library') renderLibrary();
  if (t === 'work') renderWork();
}
function panel(name) { return $(`.panel[data-tab="${name}"]`); }

function showTab(name) {
  S.tab = name;
  document.querySelectorAll('#tabs button').forEach((b) => b.classList.toggle('on', b.dataset.tab === name));
  document.querySelectorAll('.panel').forEach((p) => p.classList.toggle('on', p.dataset.tab === name));
  refresh(false);
}

// ---- Constructor ---------------------------------------------------------------------------------
function orderedSegments() {
  // base-to-tip order when the structure is valid, otherwise the raw list (so the user can fix it)
  if (S.valid && S.a) return S.a.joints.map((j) => joint(j.id)).filter(Boolean);
  return S.robot.joints;
}
function renderBuilder() {
  const el = panel('builder');
  const segs = orderedSegments();
  const badRefs = new Set(S.issues.filter((i) => i.level === 'error' && i.ref).map((i) => i.ref));
  const linkIds = S.robot.links.map((l) => l.id);
  const item = (kind, id, label, sub, extra = '') => `<li data-kind="${kind}" data-id="${esc(id)}" class="${S.sel.kind === kind && S.sel.id === id ? 'sel' : ''} ${badRefs.has(id) ? 'bad' : ''}">${label}<span class="grow"><b>${esc(id)}</b> <span class="muted small">${sub}</span></span>${extra}</li>`;
  const root = S.robot.links.find((l) => l.kind === 'base') || S.robot.links[0];
  let list = root ? item('link', root.id, '<span class="tchip">▣</span>', 'base') : '';
  segs.forEach((j, k) => {
    list += item('joint', j.id, `<span class="tchip ${j.type}">${j.type}</span>`, `→ ${esc(j.child)}${j.group ? ' · ' + esc(j.group) : ''}`,
      `<button data-op="up" title="Subir (hacia la base)" ${k === 0 ? 'disabled' : ''}>↑</button><button data-op="down" title="Bajar (hacia la punta)" ${k === segs.length - 1 ? 'disabled' : ''}>↓</button><button data-op="dup" title="Duplicar">⧉</button><button data-op="del" title="Eliminar">✕</button>`);
  });
  const issues = S.issues.map((i) => `<div class="issue ${i.level}">${esc(i.message)}</div>`).join('');
  el.innerHTML = `
    <h2>Cadena cinemática</h2>
    <ul class="chain" id="chain">${list}</ul>
    <div class="addbar">
      <select id="add-type">${Object.entries(JTYPES).map(([k, v]) => `<option value="${k}">${k} · ${v}</option>`).join('')}${Object.entries(COMPOSITES).map(([k, v]) => `<option value="${k}">${k} · ${v}</option>`).join('')}</select>
      <label class="small">tras <select id="add-after"><option value="">la punta</option>${linkIds.map((l) => `<option>${esc(l)}</option>`).join('')}</select></label>
      <button id="btn-add" class="primary">+ Añadir</button>
    </div>
    ${issues || '<div class="issue info">Estructura válida: cadena serial conectada, sin ciclos.</div>'}
    <div id="props"></div>
    <details><summary>Apariencia (no cambia el modelo matemático)</summary>
      <div class="grid2"><label>Cuerpo</label><input type="color" id="col-body" value="${(S.robot.appearance.commercial || {}).body || '#c9d3dd'}">
      <label>Acento</label><input type="color" id="col-accent" value="${(S.robot.appearance.commercial || {}).accent || '#e8742a'}"></div>
    </details>
    <details><summary>JSON del robot (avanzado)</summary>
      <textarea class="json" id="json-text" spellcheck="false">${esc(JSON.stringify(S.robot, null, 2))}</textarea>
      <div class="row"><button id="btn-json-apply">Aplicar JSON</button><span class="muted small">Si el JSON deja componentes desconectados o ciclos, se avisa y no se analiza.</span></div>
    </details>`;
  renderProps();
}

const numField = (path, val, { unknown = false, step = 'any' } = {}) =>
  `<input type="number" step="${step}" data-path="${path}" data-null="${unknown ? 1 : 0}" value="${val ?? ''}" ${unknown && val == null ? 'class="unknown" placeholder="desconocido"' : ''}>`;
const vec = (path, v, n = 3) => `<span class="nums">${Array.from({ length: n }, (_, i) => numField(`${path}.${i}`, v ? v[i] : '', { unknown: false })).join('')}</span>`;

function renderProps() {
  const host = $('#props'); if (!host) return;
  const sel = S.sel;
  if (sel.kind === 'joint' && joint(sel.id)) {
    const ji = S.robot.joints.findIndex((j) => j.id === sel.id), j = S.robot.joints[ji], p = `joints.${ji}`;
    host.innerHTML = `<h3>Articulación · ${esc(j.id)}</h3><div class="grid2">
      <label>Identificador</label><input type="text" data-rename="joint" value="${esc(j.id)}">
      <label>Tipo</label><select data-path="${p}.type" data-str="1">${Object.entries(JTYPES).map(([k, v]) => `<option value="${k}" ${k === j.type ? 'selected' : ''}>${k} · ${v}</option>`).join('')}</select>
      <label>Origen xyz (m)</label>${vec(p + '.origin.xyz', j.origin.xyz)}
      <label>Origen rpy (rad)</label>${vec(p + '.origin.rpy', j.origin.rpy)}
      <label>Eje (en su sistema)</label>${vec(p + '.axis', j.axis)}
      ${j.type === 'H' ? `<label>Paso (m/rad)</label>${numField(p + '.pitch', j.pitch, { unknown: true })}` : ''}
      ${j.type !== 'F' ? `<label>Límite inf. (${j.type === 'P' ? 'm' : 'rad'})</label>${numField(p + '.lower', j.lower, { unknown: true })}
      <label>Límite sup.</label>${numField(p + '.upper', j.upper, { unknown: true })}
      <label>Pos. de referencia</label>${numField(p + '.home', j.home)}
      <label>Vel. máx.</label>${numField(p + '.vmax', j.vmax, { unknown: true })}
      <label>Acel. máx.</label>${numField(p + '.amax', j.amax, { unknown: true })}` : ''}
      <label>Padre → hijo</label><span class="small">${esc(j.parent)} → ${esc(j.child)}</span></div>
      ${j.type !== 'F' ? `<details><summary>Actuador (se guarda; aún no se usa en dinámica)</summary><div class="grid2">
        ${['gear_ratio', 'rotor_inertia', 'viscous_friction', 'coulomb_friction', 'effort_max'].map((k) => `<label>${k}</label>${numField(`${p}.actuator.${k}`, j.actuator[k], { unknown: true })}`).join('')}</div></details>` : ''}
      <p class="small muted">Campo vacío = desconocido (no se rellena con valores inventados).</p>`;
  } else if (linkOf(sel.id)) {
    const li = S.robot.links.findIndex((l) => l.id === sel.id), l = S.robot.links[li], p = `links.${li}`;
    const vis = l.visual;
    const prims = (vis || []).map((v, k) => {
      const dims = v.shape === 'box' ? ['x', 'y', 'z'] : v.shape === 'cylinder' ? ['longitud', 'radio', 'r. interior'] : ['radio'];
      return `<div class="prim" data-prim="${k}"><div class="row"><select data-path="${p}.visual.${k}.shape" data-str="1" data-shape="1">${['box', 'cylinder', 'sphere'].map((s) => `<option ${s === v.shape ? 'selected' : ''}>${s}</option>`).join('')}</select>
        <button data-pdel="${k}">✕</button></div>
        <div class="grid2">${dims.map((d, i) => `<label>${d}</label>${numField(`${p}.visual.${k}.size.${i}`, v.size[i])}`).join('')}
        <label>pos xyz</label>${vec(`${p}.visual.${k}.origin.xyz`, v.origin.xyz)}<label>rpy</label>${vec(`${p}.visual.${k}.origin.rpy`, v.origin.rpy)}</div></div>`;
    }).join('');
    const i = l.inertial;
    host.innerHTML = `<h3>Enlace · ${esc(l.id)}</h3><div class="grid2">
      <label>Identificador</label><input type="text" data-rename="link" value="${esc(l.id)}">
      <label>Clase</label><select data-path="${p}.kind" data-str="1">${['base', 'link', 'tool'].map((k) => `<option ${k === l.kind ? 'selected' : ''}>${k}</option>`).join('')}</select>
      <label>Color (opcional)</label><input type="color" data-path="${p}.color" data-str="1" value="${l.color || '#c9d3dd'}"></div>
      <h3>Geometría de visualización</h3>
      <p class="small muted">${vis === null ? 'Automática: una varilla hasta la siguiente articulación.' : 'Primitivas propias. No modifican la cinemática ni la dinámica.'}</p>
      ${prims}
      <div class="row"><button id="btn-prim">+ Primitiva</button>${vis !== null ? '<button id="btn-autovis">Visual automática</button>' : ''}</div>
      <h3>Parámetros físicos <span class="badge ${i.defined ? (i.source === 'estimated' ? 'estimado' : 'calculado') : 'no_disponible'}">${i.defined ? (i.source === 'estimated' ? 'estimado' : 'definido') : 'sin definir'}</span></h3>
      <div class="grid2"><label>Masa (kg)</label>${numField(p + '.inertial.mass', i.mass, { unknown: true })}
      <label>CoM xyz (m)</label><span class="nums">${[0, 1, 2].map((k) => numField(`${p}.inertial.com.${k}`, i.com ? i.com[k] : null, { unknown: true })).join('')}</span>
      <label>Inercia (kg·m²)</label><span class="nums">${['ixx', 'iyy', 'izz'].map((n, k) => numField(`${p}.inertial.inertia.${k}`, i.inertia ? i.inertia[k] : null, { unknown: true })).join('')}</span>
      <label></label><span class="nums">${['ixy', 'ixz', 'iyz'].map((n, k) => numField(`${p}.inertial.inertia.${k + 3}`, i.inertia ? i.inertia[k + 3] : null, { unknown: true })).join('')}</span>
      <label>Densidad (kg/m³)</label>${numField(p + '.inertial.density', i.density, { unknown: true })}
      <label>Material</label><input type="text" data-path="${p}.inertial.material" data-str="1" value="${esc(i.material || '')}"></div>
      <div class="row"><button id="btn-estimate" ${vis ? '' : 'disabled'} title="Estima masa, CoM e inercia a partir de la geometría y la densidad">Estimar desde geometría</button><button id="btn-clear-iner">Borrar datos</button></div>
      ${i.assumptions && i.assumptions.length ? `<ul class="small muted">${i.assumptions.map((x) => `<li>${esc(x)}</li>`).join('')}</ul>` : ''}`;
  } else host.innerHTML = '';
}

function commitField(inp) {
  const path = inp.dataset.path; let v;
  if (inp.dataset.str) v = inp.value;
  else if (inp.value === '') v = inp.dataset.null === '1' ? null : 0;
  else { v = Number(inp.value); if (!Number.isFinite(v)) { toast('Valor no numérico', 'bad'); return; } }
  const next = clone(S.robot);
  // a vector with unknown entries (com/inertia) needs all 3/6 numbers; fill the rest with 0 only when the user starts typing
  if (/\.inertial\.(com|inertia)\.\d$/.test(path) && v !== null) {
    const base = path.replace(/\.\d$/, ''); const n = base.endsWith('com') ? 3 : 6;
    if (getPath(next, base) == null) setPath(next, base, new Array(n).fill(0));
  }
  if (/\.visual\.\d+\.shape$/.test(path)) { // keep sizes consistent with the new shape
    const base = path.replace(/\.shape$/, '');
    setPath(next, path, v);
    setPath(next, base + '.size', v === 'box' ? [0.1, 0.1, 0.1] : v === 'cylinder' ? [0.3, 0.05] : [0.06]);
    return setRobot(next);
  }
  setPath(next, path, v);
  setRobot(next);
}

// ---- Cinemática -------------------------------------------------------------------------------------
const matHtml = (T, n = 4) => `<table class="mat">${Array.from({ length: n }, (_, r) => `<tr>${Array.from({ length: 4 }, (_, c) => `<td>${T[r * 4 + c].toFixed(4)}</td>`).join('')}</tr>`).join('')}</table>`;
function sliderRange(j) {
  const unit = j.type === 'P' ? 'm' : 'rad';
  if (j.lower != null && j.upper != null) return { lo: j.lower, hi: j.upper, defined: true, unit };
  return j.type === 'P' ? { lo: -1, hi: 1, defined: false, unit } : { lo: -Math.PI, hi: Math.PI, defined: false, unit };
}
function renderKin(structural) {
  const el = panel('kin');
  if (!S.valid || !S.a) { el.innerHTML = '<h2>Cinemática</h2><div class="issue error">El robot no es válido; corrige la estructura en el Constructor.</div>'; return; }
  const a = S.a, movers = a.joints.filter((j) => j.index !== null);
  if (!structural && el.querySelector('.sliderrow')) { // keep slider DOM while dragging
    movers.forEach((j) => { const o = el.querySelector(`output[data-q="${j.index}"]`); if (o) o.textContent = qText(j); });
    updateKinReadouts(); return;
  }
  const sl = movers.map((j) => {
    const r = sliderRange(j);
    return `<div class="sliderrow ${a.violations.some((v) => v.joint === j.id) ? 'over' : ''}"><label><span class="tchip ${j.type}" style="display:inline-block;width:1.4em;text-align:center;color:#fff;border-radius:4px;background:${j.type === 'P' ? 'var(--p)' : 'var(--r)'}">${j.type}</span> ${esc(j.id)}</label>
      <input type="range" data-q="${j.index}" min="${r.lo}" max="${r.hi}" step="0.001" value="${S.q[j.index]}"><output data-q="${j.index}">${qText(j)}</output>
      <span class="muted small" style="grid-column:2/4">${r.defined ? 'límites definidos' : 'rango del deslizador (no es un límite)'}: [${fmt(r.lo, 3)}, ${fmt(r.hi, 3)}] ${r.unit}</span></div>`;
  }).join('');
  el.innerHTML = `<h2>Cinemática <span class="badge calculado">calculado</span></h2>
    ${sl || '<p class="muted">Sin articulaciones móviles.</p>'}
    <div class="row"><button id="btn-home">⌂ Referencia</button><button id="btn-rand">Aleatoria</button></div>
    <div id="kin-out"></div>
    <h3>Cinemática inversa (numérica)</h3>
    <div class="row"><span class="nums"><input type="number" step="any" id="ik-x" value="${fmt(a.tip.position[0], 3)}"><input type="number" step="any" id="ik-y" value="${fmt(a.tip.position[1], 3)}"><input type="number" step="any" id="ik-z" value="${fmt(a.tip.position[2], 3)}"></span><button id="btn-ik" class="primary">Resolver</button></div>
    <div id="ik-out">${S.ik ? ikHtml(S.ik) : ''}</div>`;
  updateKinReadouts();
}
const qText = (j) => `${fmt(S.q[j.index], 4)} ${j.type === 'P' ? 'm' : 'rad'}${j.type === 'P' ? '' : ' (' + deg(S.q[j.index]) + ')'}`;
function updateKinReadouts() {
  const a = S.a, out = $('#kin-out'); if (!out) return;
  const names = ['Mundo→' + a.links[a.links.length - 1].id];
  const frameSel = out.dataset.frame || String(a.links.length - 1);
  const T = a.links[Number(frameSel)] ? a.links[Number(frameSel)].T : a.tip.T;
  const sing = a.singularity, J = a.jacobian;
  const jr = ['vx', 'vy', 'vz', 'ωx', 'ωy', 'ωz'];
  const jt = `<table class="kv"><tr><th></th>${a.joints.filter((j) => j.index !== null).map((j) => `<th style="text-align:right">${esc(j.id)}</th>`).join('')}</tr>${jr.map((n, r) => `<tr><th>${n}</th>${Array.from({ length: J.cols }, (_, c) => `<td>${J.data[r * J.cols + c].toFixed(3)}</td>`).join('')}</tr>`).join('')}</table>`;
  out.innerHTML = `<h3>Directa</h3>
    <div class="row"><label class="small">Sistema <select id="frame-sel">${a.links.map((l, k) => `<option value="${k}" ${String(k) === frameSel ? 'selected' : ''}>${esc(l.id)}</option>`).join('')}</select></label></div>
    ${matHtml(T)}
    <table class="kv"><tr><td>Punta (m)</td><td>${a.tip.position.map((v) => v.toFixed(4)).join(', ')}</td></tr>
    <tr><td>Euler ZXZ (φ,θ,ψ) rad</td><td>${a.tip.euler_zxz.map((v) => v.toFixed(3)).join(', ')}${a.tip.gimbal_lock ? ' ⚠ bloqueo' : ''}</td></tr></table>
    <h3>Jacobiano (6×${J.cols}, mundo)</h3>${jt}
    <p>${sing.singular ? '<span class="badge" style="background:#8e44ad">singular</span>' : '<span class="badge reachable">regular</span>'}
    <span class="small">rango ${sing.rank} · σ = ${sing.sigma.map((v) => v.toFixed(3)).join(', ')} · cond ${sing.condition ? sing.condition.toFixed(1) : '∞'} · manipulabilidad ${fmt(sing.manipulability, 4)}</span></p>
    ${sing.lost_direction ? `<p class="small">Dirección sin movimiento cartesiano: (${sing.lost_direction.map((v) => v.toFixed(3)).join(', ')})</p>` : ''}
    ${a.violations.length ? `<p class="issue error">Fuera de límites: ${a.violations.map((v) => esc(v.joint)).join(', ')}</p>` : ''}
    <p class="small muted">Convención: ${esc(a.conventions.jacobian)}</p>`;
}
function ikHtml(r) {
  if (!r.ok) return `<div class="issue error">${esc(r.message)}</div>`;
  const rows = [...r.solutions.map((s) => ['ok', s]), ...(r.outside_limits || []).map((s) => ['out', s])];
  return `<p><span class="badge ${r.status === 'reachable' ? 'reachable' : r.status === 'limits' ? 'limits' : 'no_convergence'}">${esc(r.status)}</span> <span class="small muted">${esc(r.note)}</span></p>
    <table class="sol">${rows.map(([k, s], i) => `<tr class="${k === 'out' ? 'bad' : i === 0 ? 'best' : ''}"><td>${s.q.map((v) => v.toFixed(3)).join(', ')}</td><td>${s.position_error.toExponential(1)}</td><td><button data-goto="${esc(JSON.stringify(s.q))}">Ir</button></td></tr>`).join('')}</table>`;
}

// ---- Dinámica -----------------------------------------------------------------------------------
function renderDyn() {
  const el = panel('dyn');
  if (!S.valid || !S.a) { el.innerHTML = '<h2>Dinámica</h2><div class="issue error">Robot no válido.</div>'; return; }
  const av = S.a.availability;
  const d = S.a.dynamics;
  el.innerHTML = `<h2>Dinámica <span class="badge ${av.status}">${av.status.replace('_', ' ')}</span></h2>
    ${av.dynamics ? '' : `<div class="issue warning"><b>No disponible:</b> faltan datos. ${av.missing.map((m) => esc(m)).join('; ')}.<br>Define masa, CoM e inercia en cada enlace móvil (Constructor), o estímalos desde la geometría.</div>`}
    ${av.estimated ? '<div class="issue warning">Resultado <b>estimado</b>: usa masas/inercias estimadas, no medidas.</div>' : ''}
    <h3>Hipótesis</h3><ul class="small">${av.hypotheses.map((h) => `<li>${esc(h)}</li>`).join('')}</ul>
    <p class="small muted">No se usan todavía: ${av.unused_data.map(esc).join('; ')}.</p>
    ${d ? `<h3>Gravedad en esta configuración</h3><table class="kv">${d.gravity_torque.map((t, i) => `<tr><td>τg ${esc(S.a.joints.filter((j) => j.index !== null)[i].id)}</td><td>${t.toFixed(3)} ${S.a.joints.filter((j) => j.index !== null)[i].type === 'P' ? 'N' : 'N·m'}</td></tr>`).join('')}<tr><td>Energía potencial</td><td>${d.potential_energy.toFixed(3)} J</td></tr></table>
      <h3>Matriz de masa M(q)</h3><table class="mat">${Array.from({ length: S.a.dof }, (_, r) => `<tr>${Array.from({ length: S.a.dof }, (_, c) => `<td>${d.mass_matrix[r * S.a.dof + c].toFixed(4)}</td>`).join('')}</tr>`).join('')}</table>
      <h3>Dinámica inversa</h3>
      <div class="row"><label class="small">q̇ <input type="text" id="dyn-qd" value="${esc(S.dynx ? S.dynx.qd : Array(S.a.dof).fill(0).join(', '))}" style="width:12em"></label><label class="small">q̈ <input type="text" id="dyn-qdd" value="${esc(S.dynx ? S.dynx.qdd : Array(S.a.dof).fill(0).join(', '))}" style="width:12em"></label><button id="btn-dyn">Calcular τ</button></div>
      <div id="dyn-out">${S.dynx && S.dynx.tau ? `τ = ${S.dynx.tau.map((t) => t.toFixed(3)).join(', ')}  <span class="muted small">(M q̈ + C q̇ + g)</span>` : ''}</div>` : ''}`;
}

// ---- Espacio de trabajo ------------------------------------------------------------------------------
function renderWork() {
  const el = panel('work'); const w = S.wsInfo;
  el.innerHTML = `<h2>Espacio de trabajo</h2><p class="small muted">Muestreo Monte-Carlo de la posición de la punta dentro de los límites <b>definidos</b>. Un prismático sin límites no se puede muestrear.</p>
    <div class="row"><select id="ws-n"><option>4000</option><option selected>8000</option><option>20000</option></select><button id="btn-ws" class="primary">Calcular</button><button id="btn-ws-clear">Ocultar</button></div>
    ${w ? (w.ok ? `<table class="kv"><tr><td>Puntos</td><td>${w.n}</td></tr><tr><td>Mín (m)</td><td>${w.bbox_min.map((v) => v.toFixed(3)).join(', ')}</td></tr><tr><td>Máx (m)</td><td>${w.bbox_max.map((v) => v.toFixed(3)).join(', ')}</td></tr><tr><td>Radio máx.</td><td>${w.max_radius.toFixed(3)} m</td></tr></table>
      <p class="small">${esc(w.kind)}${w.assumed_sampling.length ? `<br><span class="issue warning">Sin límites definidos en ${w.assumed_sampling.map(esc).join(', ')}: se muestreó ±π (decisión de muestreo, no un límite).</span>` : ''}</p>` : `<div class="issue error">${esc(w.message)}</div>`) : ''}`;
}

// ---- Análisis / estado ----------------------------------------------------------------------------------
function renderStatus() {
  const el = panel('status');
  if (!S.valid || !S.a) { el.innerHTML = '<h2>Análisis</h2><div class="issue error">Robot no válido: ningún análisis está disponible.</div>'; return; }
  const st = S.a.status, av = S.a.availability;
  const row = (n, s, txt) => `<tr><td>${n}</td><td><span class="badge ${s}">${s.replace('_', ' ')}</span></td><td class="small">${txt}</td></tr>`;
  el.innerHTML = `<h2>Nivel de fidelidad</h2>
    <table class="kv cmp">${row('A · Geométrico', st.geometric, 'forma, posiciones y orientaciones (modelo del servidor)')}
    ${row('B · Cinemático', st.kinematic, `FK, Jacobiano, singularidades, IK numérica, ${S.a.dof} GDL (${esc(S.a.type)})`)}
    ${row('C · Dinámico', st.dynamic, av.dynamics ? 'RNEA genérico; ' + (av.estimated ? 'con datos estimados' : 'con datos definidos') : 'faltan: ' + esc(av.missing.join('; ')))}</table>
    <p class="small muted"><b>calculado</b>: sale del modelo con los datos definidos. <b>estimado</b>: usa datos estimados. <b>no disponible</b>: faltan datos; no se muestra ningún número.</p>
    <h3>Avisos</h3>${S.issues.map((i) => `<div class="issue ${i.level}">${esc(i.message)}</div>`).join('') || '<p class="muted">Sin avisos.</p>'}
    <h3>Programación y retos</h3><p class="small">El editor con ejecución paso a paso y los 10 retos siguen disponibles para el RRP en <a href="index.html">el simulador</a>. Una API de programación independiente del robot está pendiente (ver docs/ROBOT_BUILDER.md).</p>
    <div class="row"><button id="btn-png">Descargar imagen PNG</button></div>`;
}

// ---- Biblioteca ---------------------------------------------------------------------------------------
function loadLib() { try { return JSON.parse(localStorage.getItem(LS_LIB) || '{}'); } catch { return {}; } }
function saveLib(l) { localStorage.setItem(LS_LIB, JSON.stringify(l)); }
let TEMPLATES = [];
function renderLibrary() {
  const lib = loadLib(), names = Object.keys(lib);
  const typed = $('#save-name') ? $('#save-name').value : null; // keep what the user is typing across re-renders
  panel('library').innerHTML = `<h2>Biblioteca de robots</h2>
    <h3>Plantillas (generadas con las mismas estructuras)</h3>
    <div class="tplgrid">${TEMPLATES.map((t) => `<button data-tpl="${t.key}">${esc(t.name)}</button>`).join('')}</div>
    <p class="small muted">El RRP usa los datos del repositorio (límites provisionales). El resto son ejemplos didácticos: dimensiones de ejemplo, no un robot real.</p>
    <h3>Mis configuraciones (este navegador)</h3>
    <div class="row"><input type="text" id="save-name" value="${esc(typed ?? S.robot.name)}" style="flex:1"><button id="btn-save" class="primary">Guardar</button></div>
    ${names.map((n) => `<div class="libitem"><input type="checkbox" data-cmp="${esc(n)}" ${S.cmp && S.cmp.includes(n) ? 'checked' : ''}><span class="grow">${esc(n)}</span><button data-lload="${esc(n)}">Abrir</button><button data-ldup="${esc(n)}">Duplicar</button><button data-ldel="${esc(n)}">✕</button></div>`).join('') || '<p class="muted small">Aún no hay configuraciones guardadas.</p>'}
    <div class="row"><button id="btn-compare">Comparar marcadas + actual</button></div><div id="cmp-out"></div>
    <h3>Importar / exportar</h3>
    <div class="row"><input type="file" id="file-in" accept=".json,.urdf,.xml"></div>
    <div class="row"><button id="btn-exp-json">Exportar JSON (rmc.robot v1)</button><button id="btn-exp-urdf">Exportar URDF (parcial)</button></div>
    <p class="small muted">URDF: solo enlaces con primitivas, articulaciones R/P/F y límites definidos; lo no representable se avisa, no se omite en silencio.</p>`;
}

function download(name, text, type = 'application/json') {
  const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([text], { type })); a.download = name; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 2000);
}

// ---------------------------------------------------------------------------------- events
document.addEventListener('change', (e) => {
  const t = e.target;
  if (t.dataset && t.dataset.path) return commitField(t);
  if (t.dataset && t.dataset.rename) {
    const next = clone(S.robot), old = S.sel.id, nid = t.value.trim();
    if (!nid) return;
    if ([...next.links, ...next.joints].some((x) => x.id === nid)) { toast('Ese identificador ya existe', 'bad'); renderProps(); return; }
    if (t.dataset.rename === 'joint') next.joints.find((j) => j.id === old).id = nid;
    else { next.links.find((l) => l.id === old).id = nid; next.joints.forEach((j) => { if (j.parent === old) j.parent = nid; if (j.child === old) j.child = nid; }); }
    S.sel.id = nid; return setRobot(next);
  }
  if (t.id === 'frame-sel') { $('#kin-out').dataset.frame = t.value; updateKinReadouts(); }
  if (t.id === 'col-body' || t.id === 'col-accent') {
    const next = clone(S.robot); next.appearance = next.appearance || {}; next.appearance.commercial = { ...(next.appearance.commercial || {}), [t.id === 'col-body' ? 'body' : 'accent']: t.value };
    setRobot(next);
  }
  if (t.id === 'file-in' && t.files[0]) importFile(t.files[0]);
});
document.addEventListener('input', (e) => {
  const t = e.target;
  if (t.matches && t.matches('input[type=range][data-q]')) {
    if (S.playing) return toast('Detén la reproducción antes de mover el robot a mano.', 'bad');
    S.q[Number(t.dataset.q)] = Number(t.value); refreshPose();
  }
});
document.addEventListener('click', async (e) => {
  const b = e.target.closest('button, li[data-kind]'); if (!b) return;
  const d = b.dataset;
  try {
    if (b.matches('button[data-op]')) {
      const id = b.closest('li').dataset.id;
      if (d.op === 'del') { if (S.sel.id === id) S.sel = { kind: 'link', id: 'base' }; return void (await edit('remove_joint', { id })); }
      if (d.op === 'dup') return void (await edit('duplicate_joint', { id }));
      return void (await edit('move_joint', { id, direction: d.op === 'up' ? -1 : 1 }));
    }
    if (b.matches('li[data-kind]')) { S.sel = { kind: d.kind, id: d.id }; renderBuilder(); return; }
    if (b.id === 'btn-add') {
      const type = $('#add-type').value, after = $('#add-after').value || null;
      const before = new Set(S.robot.joints.map((j) => j.id));
      const r = COMPOSITES[type] ? await edit('add_composite', { kind: type, after }) : await edit('add_joint', { type, after, lower: null, upper: null });
      if (r) { const nj = r.joints.find((j) => !before.has(j.id)); if (nj) S.sel = { kind: 'joint', id: nj.id }; renderBuilder(); }
      return;
    }
    if (b.id === 'btn-prim' || b.id === 'btn-autovis' || b.id === 'btn-clear-iner' || b.id === 'btn-estimate' || d.pdel !== undefined) return linkAction(b);
    if (b.id === 'btn-json-apply') return applyJson($('#json-text').value);
    if (b.id === 'btn-undo') return undo(-1);
    if (b.id === 'btn-redo') return undo(1);
    if (b.id === 'btn-view') return view.frameRobot(S.a ? reachOf(S.a) : 1);
    if (b.id === 'btn-home') { S.q = []; return void (await refresh(true)); }
    if (b.id === 'btn-rand') { S.q = S.a.joints.filter((j) => j.index !== null).map((j) => { const r = sliderRange(j); return r.lo + Math.random() * (r.hi - r.lo); }); return void (await refresh(true)); }
    if (b.id === 'btn-ik') {
      const p = ['x', 'y', 'z'].map((k) => Number($('#ik-' + k).value));
      S.ik = await post('/api/robot/ik', { robot: S.robot, p, q_ref: S.q }); $('#ik-out').innerHTML = ikHtml(S.ik); return;
    }
    if (d.goto) { S.q = JSON.parse(d.goto); return void (await refresh(true)); }
    if (b.id === 'btn-dyn') {
      const parse = (s) => s.split(/[,\s]+/).filter(Boolean).map(Number);
      const qd = parse($('#dyn-qd').value), qdd = parse($('#dyn-qdd').value);
      const r = await post('/api/robot/dynamics', { robot: S.robot, q: S.q, qd, qdd });
      S.dynx = { qd: qd.join(', '), qdd: qdd.join(', '), tau: r.available ? r.tau : null }; renderDyn(); return;
    }
    if (b.id === 'btn-ws') {
      S.wsInfo = await post('/api/robot/workspace', { robot: S.robot, n: Number($('#ws-n').value) });
      view.showCloud(S.wsInfo.ok ? S.wsInfo.points : null); if (S.wsInfo.ok) S.wsInfo.points = null; renderWork(); return;
    }
    if (b.id === 'btn-ws-clear') return view.showCloud(null);
    if (b.id === 'btn-png') { download('robot.png', '', 'image/png'); const a = document.createElement('a'); a.href = view.snapshot(); a.download = 'robot.png'; a.click(); return; }
    if (d.tpl) { const r = await post('/api/robot/template', { key: d.tpl }); S.sel = { kind: 'link', id: 'base' }; await setRobot(r.robot, { resetQ: true }); showTab('builder'); return; }
    if (b.id === 'btn-save') { const lib = loadLib(), n = $('#save-name').value.trim() || S.robot.name; const r = clone(S.robot); r.name = n; lib[n] = r; saveLib(lib); toast('Guardado: ' + n, 'ok'); return renderLibrary(); }
    if (d.lload) { await setRobot(clone(loadLib()[d.lload]), { resetQ: true }); return showTab('builder'); }
    if (d.ldup) { const lib = loadLib(); let n = d.ldup + ' (copia)'; while (lib[n]) n += '+'; lib[n] = { ...clone(lib[d.ldup]), name: n }; saveLib(lib); return renderLibrary(); }
    if (d.ldel) { const lib = loadLib(); delete lib[d.ldel]; saveLib(lib); return renderLibrary(); }
    if (b.id === 'btn-compare') {
      const names = [...document.querySelectorAll('input[data-cmp]:checked')].map((i) => i.dataset.cmp); S.cmp = names; const lib = loadLib();
      const r = await post('/api/robot/compare', { robots: [S.robot, ...names.map((n) => lib[n])] });
      $('#cmp-out').innerHTML = `<table class="kv cmp"><tr><th>Robot</th><th>GDL</th><th>Tipo</th><th>Alcance</th><th>Masa</th><th>Dinámica</th></tr>${r.rows.map((x) => `<tr><td>${esc(x.name)}</td><td>${x.valid ? x.dof : '✕'}</td><td>${esc(x.type || '')}</td><td>${x.max_radius ? x.max_radius.toFixed(2) + ' m' : esc(x.workspace || '—')}</td><td>${x.mass_total ? x.mass_total.toFixed(1) + ' kg' : '—'}</td><td>${esc(x.dynamics || '—')}</td></tr>`).join('')}</table>`; return;
    }
    if (b.id === 'btn-exp-json' || b.id === 'btn-exp-urdf') {
      const r = await post('/api/robot/export', { robot: S.robot, format: b.id.endsWith('json') ? 'json' : 'urdf' });
      if (!r.ok) return toast(r.message, 'bad');
      download(r.filename, r.text, 'text/plain'); toast(r.warnings.length ? `Exportado con ${r.warnings.length} aviso(s): ${r.warnings[0]}` : 'Exportado', r.warnings.length ? '' : 'ok'); return;
    }
  } catch (err) { toast(String(err.message || err), 'bad'); }
});

async function linkAction(b) {
  const next = clone(S.robot), li = next.links.findIndex((l) => l.id === S.sel.id), l = next.links[li];
  if (b.id === 'btn-prim') { l.visual = (l.visual || []).concat([{ shape: 'cylinder', size: [0.3, 0.04], origin: { xyz: [0, 0, 0.15], rpy: [0, 0, 0] } }]); return setRobot(next); }
  if (b.id === 'btn-autovis') { l.visual = null; return setRobot(next); }
  if (b.dataset.pdel !== undefined) { l.visual.splice(Number(b.dataset.pdel), 1); return setRobot(next); }
  if (b.id === 'btn-clear-iner') { l.inertial = { mass: null, com: null, inertia: null, density: l.inertial.density, material: null, source: 'user', assumptions: [] }; return setRobot(next); }
  if (b.id === 'btn-estimate') {
    const density = l.inertial.density; if (!density) { toast('Define primero la densidad (kg/m³) del enlace', 'bad'); return; }
    const r = await post('/api/robot/estimate', { robot: S.robot, link: l.id, density, material: l.inertial.material });
    if (!r.ok) return toast(r.message, 'bad');
    l.inertial = r.inertial; toast('Estimación guardada como "estimado"', 'ok'); return setRobot(next);
  }
}

async function applyJson(text) {
  const r = await post('/api/robot/import', { format: 'json', text });
  if (!r.ok) return toast(r.message, 'bad');
  await setRobot(r.robot, { resetQ: true });
  toast(r.issues.some((i) => i.level === 'error') ? 'JSON cargado con errores estructurales (ver el aviso)' : 'JSON aplicado', r.issues.some((i) => i.level === 'error') ? 'bad' : 'ok');
}
async function importFile(file) {
  const text = await file.text();
  const format = /\.(urdf|xml)$/i.test(file.name) ? 'urdf' : 'json';
  const r = await post('/api/robot/import', { format, text });
  if (!r.ok) return toast(r.message, 'bad');
  await setRobot(r.robot, { resetQ: true });
  toast(r.warnings.length ? `Importado con ${r.warnings.length} aviso(s): ${r.warnings[0]}` : 'Importado', r.warnings.length ? '' : 'ok'); showTab('builder');
}
async function undo(dir) {
  const from = dir < 0 ? S.undo : S.redo, to = dir < 0 ? S.redo : S.undo;
  if (!from.length) return;
  to.push(JSON.stringify(S.robot));
  await setRobot(JSON.parse(from.pop()), { record: false });
}

$('#style-switch').addEventListener('click', (e) => {
  const b = e.target.closest('button'); if (!b) return;
  document.querySelectorAll('#style-switch button').forEach((x) => x.classList.toggle('on', x === b));
  view.setStyle(b.dataset.style);
  $('#style-palette').hidden = b.dataset.style !== 'industrial';
  try { localStorage.setItem('rmc.style', JSON.stringify({ style: b.dataset.style, pal: $('#style-palette').value })); } catch { /* private mode */ }
});
$('#style-palette').addEventListener('change', (e) => {
  view.setPalette(e.target.value);
  try { localStorage.setItem('rmc.style', JSON.stringify({ style: 'industrial', pal: e.target.value })); } catch { /* private mode */ }
});
try { // restore the last chosen look (visual preference only)
  const sv = JSON.parse(localStorage.getItem('rmc.style') || 'null');
  if (sv && sv.style === 'industrial') {
    $('#style-palette').value = sv.pal || 'kuka'; $('#style-palette').hidden = false;
    view.palette = $('#style-palette').value;
    document.querySelectorAll('#style-switch button').forEach((x) => x.classList.toggle('on', x.dataset.style === 'industrial'));
    view.setStyle('industrial');
  }
} catch { /* ignore */ }
$('#chk-frames').addEventListener('change', (e) => view.setOption('frames', e.target.checked));
$('#chk-axes').addEventListener('change', (e) => view.setOption('axes', e.target.checked));
$('#chk-labels').addEventListener('change', (e) => view.setOption('labels', e.target.checked));

// ---------------------------------------------------------------------------------- boot
(async function boot() {
  $('#tabs').innerHTML = TABS.map(([k, n]) => `<button data-tab="${k}">${n}</button>`).join('');
  $('#tabs').addEventListener('click', (e) => { const b = e.target.closest('button'); if (b) showTab(b.dataset.tab); });
  TEMPLATES = await get('/api/robot/templates');
  let robot = null;
  try { const s = localStorage.getItem(LS_CUR); if (s) robot = JSON.parse(s); } catch { /* ignore corrupt storage */ }
  if (!robot) robot = (await post('/api/robot/template', { key: 'rrp' })).robot;
  S.robot = robot;
  window.__builder = { S, view, setRobot, showTab, refresh, runProgram, runMotion, playTimeline };
  document.querySelectorAll('.panel').forEach((p) => p.classList.toggle('on', p.dataset.tab === S.tab));
  document.querySelector(`#tabs button[data-tab="${S.tab}"]`).classList.add('on');
  await refresh(true);
  renderLibrary();
})();

// ---- Movimiento y programación ----------------------------------------------------------------------
const STATUS_TEXT = { limits: 'fuera de límites', no_convergence: 'sin convergencia', singular: 'singularidad', request: 'petición no válida', python: 'error de Python', syntax: 'error de sintaxis', limit: 'límite de recursos' };
const hudQ = (q, p) => { $('#hud-q').textContent = q.map((v) => fmt(v, 3)).join(', '); if (p) $('#hud-p').textContent = p.map((v) => fmt(v, 3)).join(', '); };
const jointNames = () => (S.a ? S.a.joints.filter((j) => j.index !== null).map((j) => j.id) : []);

/** Play one server timeline (frames are precomputed by rmc.robot; nothing is computed here). */
function playTimeline(tl, { t0 = 0, rate = () => 1 } = {}) {
  return new Promise((resolve) => {
    const n = tl.t.length, T = tl.duration;
    const show = (i) => { view.setFlatPose(tl.frames[i], tl.pre[i]); S.q = tl.q[i].slice(); hudQ(tl.q[i], tl.p[i]); };
    if (n <= 1 || T <= 0) { resolve('done'); return; }
    S.playing = true;
    let t = 0, last = null, idx = 0, raf = 0;
    const finish = (why) => { cancelAnimationFrame(raf); S.play = null; resolve(why); };
    S.play = { cancel: () => finish('cancelled'), paused: false };
    const frame = (now) => {
      if (last == null) last = now;
      const dt = Math.min((now - last) / 1000, 0.1); last = now;
      if (!S.play.paused) t += dt * rate();
      if (t >= T) { show(n - 1); S.plots.forEach((p) => p.cursor(t0 + T)); finish('done'); return; }
      while (idx < n - 2 && tl.t[idx + 1] <= t) idx++;
      show(idx); S.plots.forEach((p) => p.cursor(t0 + t));
      raf = requestAnimationFrame(frame);
    };
    show(0); raf = requestAnimationFrame(frame);
  });
}

function buildRec(motions) {
  const rec = { t: [], q: [], qd: [], p: [], tau: [], names: jointNames(), tauNote: null };
  let allTau = motions.length > 0;
  motions.forEach((m) => {
    const off = m.t_start || 0;
    m.t.forEach((tt, i) => { rec.t.push(off + tt); rec.q.push(m.q[i]); rec.qd.push(m.qd[i]); rec.p.push(m.p[i]); if (m.tau) rec.tau.push(m.tau[i]); });
    if (!m.tau && m.t.length > 1) allTau = false;
    if (m.meta && m.meta.tau_status === 'no_disponible') rec.tauNote = 'no disponible: faltan datos físicos (' + (m.meta.tau_missing || []).slice(0, 2).join('; ') + '…)';
  });
  if (!allTau || !rec.tau.length) { rec.tau = null; rec.tauNote = rec.tauNote || 'modo cinemático: activa «Calcular esfuerzos» o usa arm.set_mode("dynamic")'; }
  return rec;
}

function renderMotion() {
  const el = panel('motion'); if (!S.valid || !S.a) { el.innerHTML = '<h2>Movimiento</h2><div class="issue error">Robot no válido.</div>'; return; }
  const a = S.a, n = a.dof, m = S.mv;
  const hasPlots = !!$('#plots-motion');
  const target = m.kind === 'joint'
    ? `<div class="grid2"><label>q objetivo</label><span class="nums" style="flex-wrap:wrap">${Array.from({ length: n }, (_, i) => `<input type="number" step="any" id="mv-t${i}" value="${fmt(S.q[i], 3)}" title="${esc(jointNames()[i])}">`).join('')}</span></div>`
    : `<div class="grid2"><label>Punto xyz (m)</label><span class="nums">${a.tip.position.map((v, i) => `<input type="number" step="any" id="mv-t${i}" value="${fmt(v + (i === 0 ? 0.05 : 0), 3)}">`).join('')}</span></div>`;
  const head = `<h2>Movimiento <span class="badge calculado">calculado</span></h2><div id="mv-form">
    <div class="row"><select id="mv-kind"><option value="joint" ${m.kind === 'joint' ? 'selected' : ''}>Articular (a q objetivo)</option><option value="to" ${m.kind === 'to' ? 'selected' : ''}>A un punto (IK, interpolación articular)</option><option value="linear" ${m.kind === 'linear' ? 'selected' : ''}>Recta cartesiana</option></select></div>
    ${target}
    <div class="row"><label class="small">Velocidad <input type="range" id="mv-speed" min="5" max="100" value="${Math.round(m.speed * 100)}"> <output id="mv-speed-out">${Math.round(m.speed * 100)} %</output></label>
    <label class="small">Duración (s) <input type="number" id="mv-dur" step="0.1" min="0.1" placeholder="auto" value="${m.duration}" style="width:5em"></label></div>
    <div class="row"><label class="chk" title="Dinámica inversa de la trayectoria; solo con datos físicos completos"><input type="checkbox" id="mv-dyn" ${m.dynamics ? 'checked' : ''}> Calcular esfuerzos</label>
    <button id="mv-run" class="primary">▶ Ejecutar</button><button id="mv-stop" ${S.playing ? '' : 'disabled'}>■ Detener</button><button id="mv-home">⌂ Referencia</button></div>
    <div id="mv-info" class="card small">${S.mvInfo || 'Elige un movimiento. Los planes inválidos se rechazan (nunca se recortan).'}</div></div>`;
  if (hasPlots) { $('#mv-form').outerHTML = head.slice(head.indexOf('<div id="mv-form">')).replace(/<\/div>$/, '</div>'); const h2 = el.querySelector('h2'); if (h2) h2.outerHTML = head.slice(0, head.indexOf('<div id="mv-form">')); return; }
  el.innerHTML = head + '<div id="plots-motion"></div>';
  S.plotsMotion = new PlotSet($('#plots-motion'));
  S.plots = [S.plotsMotion, ...(S.plotsProg ? [S.plotsProg] : [])];
  S.plotsMotion.set(S.rec);
}

function metaHtml(meta) {
  const w = (meta.warnings || []).map((x) => `<div class="issue warning">${esc(x)}</div>`).join('');
  return `Duración <b>${fmt(meta.duration, 2)} s</b> · ${meta.empty ? '· movimiento vacío (ya estás en el objetivo)' : `pico q̇ ${(meta.peak_qd || []).map((v) => v.toFixed(2)).join(', ')}`}${meta.speed_note ? `<div class="issue info">${esc(meta.speed_note)}</div>` : ''}${meta.tau_status ? ` · esfuerzos: <span class="badge ${meta.tau_status}">${meta.tau_status.replace('_', ' ')}</span>` : ''}${w}`;
}

async function runMotion() {
  if (S.playing) return;
  const n = S.a.dof, vals = Array.from({ length: S.mv.kind === 'joint' ? n : 3 }, (_, i) => Number($('#mv-t' + i).value));
  const dur = $('#mv-dur').value;
  S.mv = { kind: $('#mv-kind').value, speed: Number($('#mv-speed').value) / 100, duration: dur, dynamics: $('#mv-dyn').checked };
  const r = await post('/api/robot/move', { robot: S.robot, q0: S.q, kind: S.mv.kind, target: vals, speed: S.mv.speed, duration: dur === '' ? null : Number(dur), dynamics: S.mv.dynamics });
  if (!r.ok) {
    S.mvInfo = `<span class="badge limits">${esc(STATUS_TEXT[r.category] || r.category)}</span> ${esc(r.message)}`;
    $('#mv-info').innerHTML = S.mvInfo; toast(r.message, 'bad'); return;
  }
  const tl = r.timeline; S.mvInfo = metaHtml(tl.meta); $('#mv-info').innerHTML = S.mvInfo;
  S.rec = buildRec([{ ...tl, t_start: 0 }]); S.plots.forEach((p) => p.set(S.rec));
  $('#mv-stop').disabled = false;
  const why = await playTimeline(tl);
  $('#mv-stop').disabled = true; S.playing = false;
  if (why === 'done') S.q = tl.q.at(-1).slice();
  await refresh(false);
}

// -- programs
let editor = null;
function renderProgIfNeeded() {
  const el = panel('prog');
  if (!el.dataset.built) {
    el.dataset.built = '1';
    el.innerHTML = `<h2>Programación <small class="muted">Python + <code>arm</code>, <code>kin</code>, <code>dyn</code>, <code>np</code></small></h2>
      <p class="small muted">La misma API para cualquier robot: <code>arm.dof</code>, <code>arm.limits</code>, <code>arm.move_j/move_to/move_l</code>, <code>arm.ik</code>, <code>arm.check</code>, <code>arm.well_conditioned()</code>…</p>
      <div class="row"><select id="px-select"></select><button id="px-load">Cargar ejemplo</button></div>
      <div id="px-editor"></div>
      <div class="row"><button id="px-run" class="primary">▶ Ejecutar</button><button id="px-pause" disabled>⏸ Pausa</button><button id="px-step">⏭ Paso</button><button id="px-stop" disabled>■ Detener</button>
        <label class="chk"><input type="checkbox" id="px-stepmode"> Paso a paso</label></div>
      <div class="row"><label class="small">Reproducción <input type="range" id="px-rate" min="25" max="400" value="100"> <output id="px-rate-out">×1</output></label></div>
      <div id="px-status" class="card small">Escribe un programa o carga un ejemplo.</div>
      <div class="split"><div><h3>Variables</h3><table class="kv" id="px-vars"></table></div><div><h3>Salida</h3><pre id="console"></pre></div></div>
      <div id="plots-prog"></div>`;
    editor = new CodeEditor($('#px-editor'));
    S.plotsProg = new PlotSet($('#plots-prog'));
    S.plots = [S.plotsProg, ...(S.plotsMotion && $('#plots-motion') ? [S.plotsMotion] : [])];
    S.plotsProg.set(S.rec);
    get('/api/robot/examples').then((ex) => {
      S.examples = ex; $('#px-select').innerHTML = ex.map((e, i) => `<option value="${i}">${esc(e.title)}</option>`).join('');
      if (ex.length) editor.value = ex[0].code;
    });
  }
}
const conLog = (text, cls = '') => { const c = $('#console'); const d = document.createElement('div'); if (cls) d.className = cls; d.textContent = text; c.appendChild(d); c.scrollTop = c.scrollHeight; };
const pStatus = (html) => { $('#px-status').innerHTML = html; };
const pVars = (vars) => { $('#px-vars').innerHTML = Object.entries(vars || {}).map(([k, v]) => `<tr><th>${esc(k)}</th><td>${esc(JSON.stringify(v))}</td></tr>`).join('') || '<tr><td class="muted">—</td></tr>'; };
const pButtons = (running) => { $('#px-run').disabled = running; $('#px-stop').disabled = !running; $('#px-pause').disabled = !running; editor.readOnly = running; };

async function runProgram({ stepFirst = false } = {}) {
  if (S.prog && S.prog.running) return;
  if (S.playing) return toast('Hay un movimiento en curso.', 'bad');
  if (!S.valid) return toast('El robot no es válido: corrige la estructura.', 'bad');
  const P = S.prog = { running: true, abort: false, halt: $('#px-stepmode').checked || stepFirst, release: null };
  $('#console').innerHTML = ''; editor.setErrorLine(null); editor.setActiveLine(null); pVars({}); view.clearMarks();
  pButtons(true); pStatus('Calculando el programa…');
  let res;
  try { res = await post('/api/robot/program', { robot: S.robot, code: editor.value, q0: S.q }); } catch (e) { conLog('Error del servidor: ' + e.message, 'err'); P.running = false; pButtons(false); return; }
  if (res.ok === false) { conLog(res.message, 'err'); P.running = false; pButtons(false); return; }
  const motions = res.events.filter((e) => e.type === 'motion');
  S.rec = buildRec(motions); S.plots.forEach((p) => p.set(S.rec));
  const release = () => new Promise((r) => { P.release = r; });
  const btn = $('#px-pause');
  for (const ev of res.events) {
    if (P.abort) break;
    if (ev.type === 'line') {
      editor.setActiveLine(ev.line); pVars(ev.vars);
      if (P.halt) { pStatus(`Pausado antes de la línea ${ev.line}. Pulsa ⏭ Paso o ▶ Reanudar.`); btn.textContent = '▶ Reanudar'; await release(); btn.textContent = '⏸ Pausa'; if (P.abort) break; }
      pStatus(`Ejecutando línea <b>${ev.line}</b>`);
    } else if (ev.type === 'motion') {
      pStatus(`Línea <b>${ev.line}</b>: <code>${esc(ev.label)}</code> · ${fmt(ev.duration, 2)} s${ev.meta.warnings && ev.meta.warnings.length ? ' ⚠ ' + esc(ev.meta.warnings.join(' ')) : ''}`);
      const why = await playTimeline(ev, { t0: ev.t_start, rate: () => Number($('#px-rate').value) / 100 });
      if (why === 'cancelled') break;
      S.q = ev.q.at(-1).slice();
    } else if (ev.type === 'print') conLog(ev.text);
    else if (ev.type === 'mark') { view.addMark(ev.p, ev.label); conLog(`marca «${ev.label}» en (${ev.p.map((v) => fmt(v)).join(', ')})`, 'ok'); }
    else if (ev.type === 'error') {
      editor.setErrorLine(ev.line); conLog(`Línea ${ev.line} · ${STATUS_TEXT[ev.category] || ev.category}: ${ev.message}`, 'err');
      (ev.violations || []).forEach((v) => conLog(`  restricción incumplida: ${v.joint} = ${fmt(v.value, 4)} fuera de [${fmt(v.lower, 3)}, ${fmt(v.upper, 3)}]`, 'err'));
      toast(`Línea ${ev.line}: ${ev.message}`, 'bad');
    } else if (ev.type === 'end') pVars(ev.vars);
  }
  const aborted = P.abort;
  P.running = false; S.playing = false; pButtons(false); btn.textContent = '⏸ Pausa';
  if (!aborted) { S.q = res.final_q.slice(); editor.setActiveLine(null); pStatus(res.ok ? `Programa terminado · ${fmt(res.total_time, 1)} s simulados · ${res.n_motions} movimientos` : '<span class="badge limits">El programa terminó con un error (ver salida)</span>'); }
  else pStatus('Programa detenido.');
  await refresh(false);
}
function pauseResume() {
  const P = S.prog; if (!P || !P.running) return;
  const btn = $('#px-pause');
  if (!P.halt) { P.halt = true; if (S.play) S.play.paused = true; btn.textContent = '▶ Reanudar'; pStatus('Pausado…'); }
  else { P.halt = $('#px-stepmode').checked; if (S.play) S.play.paused = false; btn.textContent = '⏸ Pausa'; P.release && P.release(); }
}
function stepOnce() { const P = S.prog; if (!P || !P.running) return runProgram({ stepFirst: true }); if (S.play) S.play.paused = false; P.halt = true; P.release && P.release(); }
function stopProgram() { const P = S.prog; if (!P || !P.running) return; P.abort = true; if (S.play) S.play.cancel(); P.release && P.release(); }

document.addEventListener('click', async (e) => {
  const b = e.target.closest('button'); if (!b) return;
  try {
    if (b.id === 'mv-run') return void (await runMotion());
    if (b.id === 'mv-stop') { if (S.play) S.play.cancel(); return; }
    if (b.id === 'mv-home') { if (S.playing) return; S.q = []; return void (await refresh(true)); }
    if (b.id === 'px-run') return void (await runProgram());
    if (b.id === 'px-pause') return pauseResume();
    if (b.id === 'px-step') return void (await stepOnce());
    if (b.id === 'px-stop') return stopProgram();
    if (b.id === 'px-load') { const ex = S.examples[Number($('#px-select').value)]; if (ex) { editor.value = ex.code; } return; }
  } catch (err) { toast(String(err.message || err), 'bad'); }
});
document.addEventListener('change', (e) => {
  if (e.target.id === 'mv-kind') { S.mv.kind = e.target.value; renderMotion(); }
});
document.addEventListener('input', (e) => {
  if (e.target.id === 'mv-speed') $('#mv-speed-out').textContent = e.target.value + ' %';
  if (e.target.id === 'px-rate') $('#px-rate-out').textContent = '×' + (Number(e.target.value) / 100);
});
S.plots = [];
window.addEventListener('resize', () => (S.plots || []).forEach((p) => p.all.forEach((x) => x.draw())));
