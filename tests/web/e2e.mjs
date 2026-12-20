// Browser end-to-end checks for the rmcsim front end (run by tests/test_rmcsim_web.py).
// Usage: node e2e.mjs <base-url> [screenshot-dir]
import { createRequire } from 'node:module';
const require = createRequire(import.meta.url);
const { chromium } = require('playwright');

const base = process.argv[2], shots = process.argv[3];
const results = [];
const check = (name, ok, extra = '') => { results.push({ name, ok: !!ok, extra: String(extra) }); };

for (const ev of ['unhandledRejection', 'uncaughtException']) process.on(ev, (e) => { console.log(JSON.stringify({fatal: String(e).slice(0,600), results, errors})); process.exit(2); });
const browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] });
const page = await browser.newPage({ viewport: { width: 1400, height: 850 } });
const errors = [];
page.on('pageerror', (e) => errors.push(e.stack || e.message));
page.on('console', (m) => { if (m.type() === 'error') errors.push(m.text()); });
await page.goto(base + '/?mode=engineering');
await page.waitForSelector('body[data-ready="1"]', { timeout: 30000 });

// 1. JS hierarchy vs Python: world matrices of the three.js groups equal rmc's frames for random q.
const cmp = await page.evaluate(async () => {
  const s = window.__sim; let worst = 0, worstJs = 0;
  const rng = (a, b) => a + Math.random() * (b - a);
  for (let k = 0; k < 40; k++) {
    const q = [rng(-3, 3), rng(-3, 3), rng(-0.9, 1.0)];
    s.setQ(q, { fk: false });
    const rep = await s.api.fk(q);
    s.scene.scene.updateMatrixWorld(true);
    for (let i = 0; i < 4; i++) {
      const w = s.scene.arm.G[i].matrixWorld.elements; // column-major
      for (let r = 0; r < 4; r++) for (let c = 0; c < 4; c++) worst = Math.max(worst, Math.abs(w[c * 4 + r] - rep.frames[i][r * 4 + c]));
    }
    const js = s.chainFrames(s.S.model, q);
    for (let i = 0; i < 4; i++) for (let e = 0; e < 16; e++) worstJs = Math.max(worstJs, Math.abs(js[i][e] - rep.frames[i][e]));
  }
  return { worst, worstJs };
});
check('three.js group hierarchy == rmc frames', cmp.worst < 1e-5, cmp.worst);   // float32 matrices
check('JS DH evaluator == rmc frames', cmp.worstJs < 1e-9, cmp.worstJs);

// 2. Slider moves the hierarchy and updates the HUD
await page.evaluate(() => window.__sim.setQ([0, 0, 0]));
await page.fill('.jcard[data-j="0"] .num', '0.5');
await page.dispatchEvent('.jcard[data-j="0"] .num', 'change');
await page.waitForFunction(() => Math.abs(window.__sim.S.q[0] - 0.5) < 1e-6, null, { timeout: 15000 });
check('numeric entry animates to the value', true);
await page.fill('.jcard[data-j="2"] .num', '5');
await page.dispatchEvent('.jcard[data-j="2"] .num', 'change');
await page.waitForTimeout(300);
check('out-of-limit entry is rejected, arm stays', await page.evaluate(() => window.__sim.S.q[2] === 0 && document.querySelector('.jcard[data-j="2"]').classList.contains('bad')));

// 3. Inverse kinematics from the UI
await page.click('#tabs [data-tab="cartesian"]');
await page.fill('#tx', '-1.15'); await page.fill('#ty', '-1.15'); await page.fill('#tz', '2.15');
await page.click('#btn-ik');
await page.waitForSelector('#ik-table table.sol');
check('IK lists 4 solutions, reachable', (await page.$$('#ik-table table.sol tr')).length === 5 && (await page.textContent('#ik-status')).includes('Alcanzable'));
await page.fill('#tx', '0'); await page.fill('#ty', '-0.2'); await page.fill('#tz', '1.0');
await page.click('#btn-ik');
await page.waitForFunction(() => document.querySelector('#ik-status').textContent.includes('Fuera del espacio'));
check('unreachable target reported', true);

// 4. Run a program, verify the final state equals the server-side result and the line is highlighted
await page.evaluate(() => { window.__sim.setQ([0, 0, 0]); document.querySelector('#play-rate').value = 400; document.querySelector('#play-rate').dispatchEvent(new Event('input')); });
await page.click('#tabs [data-tab="program"]');
await page.selectOption('#example-select', '02_secuencia'); await page.click('#btn-example');
await page.click('#btn-run');
await page.waitForFunction(() => document.querySelector('#prog-status').textContent.includes('Programa terminado'), null, { timeout: 60000 });
const fin = await page.evaluate(async () => { const s = window.__sim; const rep = await s.api.fk(s.S.q); return { p: rep.position, q: s.S.q, marks: s.S.marks.length, trace: s.S.trace.length }; });
check('program finished at HOME with marks and trace', Math.abs(fin.q[0]) < 1e-3 && fin.marks === 2 && fin.trace > 20, JSON.stringify(fin.q));

// 5. Step-by-step debugging: halts on lines and highlights them
await page.evaluate(() => { window.__sim.editor.value = 'a = 1\nb = a + 1\narm.move_j([0.3, 0, 0])\nc = b'; });
await page.check('#chk-stepmode');
await page.click('#btn-run');
await page.waitForFunction(() => document.querySelector('#prog-status').textContent.includes('Pausado antes de la línea 1'));
check('stepper halts before line 1', await page.evaluate(() => !document.querySelector('.ce-band.active').hidden));
await page.click('#btn-step'); await page.waitForFunction(() => document.querySelector('#prog-status').textContent.includes('línea 2'));
await page.click('#btn-step'); await page.waitForFunction(() => document.querySelector('#prog-status').textContent.includes('línea 3'));
const vars2 = await page.textContent('#vars-table');
check('variables shown while stepping', vars2.includes('a') && vars2.includes('b'));
await page.click('#btn-step');
await page.waitForFunction(() => document.querySelector('#prog-status').textContent.includes('línea 4') || document.querySelector('#prog-status').textContent.includes('Pausado antes de la línea 4'), null, { timeout: 20000 });
await page.uncheck('#chk-stepmode'); await page.click('#btn-pause');
await page.waitForFunction(() => document.querySelector('#prog-status').textContent.includes('terminado'), null, { timeout: 20000 });
check('stepped program completed', true);

// 6. Program error is shown with line and category
await page.evaluate(() => { window.__sim.editor.value = 'arm.move_j([0,0,0.1])\narm.move_to([0.0,-0.2,1.0])'; });
await page.click('#btn-run');
await page.waitForFunction(() => document.querySelector('#console').textContent.includes('Línea 2'), null, { timeout: 30000 });
check('error line + category in console', (await page.textContent('#console')).includes('Fuera del espacio'));
check('error line highlighted', await page.evaluate(() => !document.querySelector('.ce-band.error').hidden));

// 7. Orthographic switch, limits, workspace, challenge flow
await page.click('#cam-switch [data-cam="ortho"]');
check('orthographic camera active', await page.evaluate(() => window.__sim.scene.isOrtho));
await page.click('#tabs [data-tab="workspace"]');
await page.click('#btn-ws'); await page.waitForFunction(() => window.__sim.scene.wsObjs?.length === 2, null, { timeout: 30000 });
await page.click('#btn-slice'); await page.waitForFunction(() => document.querySelector('#slice-legend').textContent.includes('Plano'), null, { timeout: 30000 });
check('workspace cloud and slice drawn', true);
await page.click('#tabs [data-tab="challenges"]');
await page.click('#challenge-list [data-id="2"]');
await page.click('#btn-chal-reset');           // forget the travel recorded so far
await page.evaluate(() => window.__sim.setQ([0.1, 0.1, 0.0]));
await page.click('#btn-check');
await page.waitForFunction(() => document.querySelector('#chal-fb').textContent.length > 0);
check('challenge 2 fails with little travel', (await page.textContent('#chal-fb')).startsWith('✘'));
await page.evaluate(() => { const s = window.__sim; s.setQ([-0.8, -0.8, -0.5]); s.setQ([0.8, 0.8, 0.5]); });
await page.click('#btn-check');
await page.waitForFunction(() => document.querySelector('#chal-fb').textContent.startsWith('✔'), null, { timeout: 10000 });
check('challenge 2 solved after moving every joint', true);

if (shots) {
  await page.evaluate(() => { const s = window.__sim; s.setQ([0.6, -0.5, 0.3]); s.setMode('engineering'); });
  await page.click('#cam-switch [data-cam="persp"]');
  await page.click('#tabs [data-tab="tech"]');
  await page.waitForTimeout(600);
  await page.screenshot({ path: `${shots}/engineering.png` });
}
// Industrial skin: a visual layer only — frames, q, tcp and picking behaviour must not change
{
  const snap = () => page.evaluate(() => { const sc = window.__sim.scene; return { G: sc.arm.G.map((g) => g.matrixWorld.toArray()), q: sc.q.slice(), tcp: sc.tcp() }; });
  await page.evaluate(() => window.__sim.setQ([0.4, -0.7, 0.2]));
  const a0 = await snap();
  await page.click('#skin-switch button[data-skin=industrial]'); await page.waitForTimeout(500);
  const a1 = await snap();
  const mx = Math.max(...a0.G.flatMap((m, i) => m.map((v, j) => Math.abs(v - a1.G[i][j]))));
  check('industrial skin: every frame matrix is unchanged', mx === 0, mx);
  check('industrial skin: q and tcp unchanged', JSON.stringify(a0.q) === JSON.stringify(a1.q) && JSON.stringify(a0.tcp) === JSON.stringify(a1.tcp));
  const vis = await page.evaluate(() => { const m = window.__sim.scene.arm.meshes; return { orig: m.filter((x) => !x.industrial && x.mesh.visible).length, ind: m.filter((x) => x.industrial && x.mesh.visible).length, indTotal: m.filter((x) => x.industrial).length }; });
  check('industrial skin: original meshes hidden, industrial ones shown', vis.orig === 0 && vis.ind > 100 && vis.ind === vis.indTotal, JSON.stringify(vis));
  await page.evaluate(() => window.__sim.setQ([-0.3, 0.5, -0.1])); await page.waitForTimeout(200);
  const a2 = await snap();
  await page.click('#skin-switch button[data-skin=original]'); await page.waitForTimeout(400);
  const a3 = await snap();
  const mx2 = Math.max(...a2.G.flatMap((m, i) => m.map((v, j) => Math.abs(v - a3.G[i][j]))));
  check('industrial skin: moving then switching back keeps the pose', mx2 === 0);
  check('original skin restored (no industrial leftovers)', await page.evaluate(() => { const m = window.__sim.scene.arm.meshes; return m.every((x) => !x.industrial && x.mesh.visible); }));
  for (const pal of ['white', 'fanuc', 'kuka']) {
    await page.click('#skin-switch button[data-skin=industrial]');
    await page.selectOption('#skin-palette', pal); await page.waitForTimeout(250);
  }
  if (shots) await page.screenshot({ path: `${shots}/industrial.png` });
  await page.click('#skin-switch button[data-skin=original]'); await page.waitForTimeout(200);
  await page.evaluate(() => window.__sim.setQ([0, 0, 0]));
}
check('no console errors', errors.length === 0, errors.join(' | '));
console.log(JSON.stringify(results));
await browser.close();
