// Browser end-to-end checks of the robot builder (run by tests/test_rmcsim_web.py).
// Usage: node builder_e2e.mjs <base-url> [screenshot-dir]
import { createRequire } from 'node:module';
import fs from 'node:fs';
const require = createRequire(import.meta.url);
const { chromium } = require('playwright');

const base = process.argv[2], shots = process.argv[3];
const results = [];
const errors = [];
const check = (name, ok, extra = '') => { results.push({ name, ok: !!ok, extra: String(extra) }); };
for (const ev of ['unhandledRejection', 'uncaughtException']) process.on(ev, (e) => { console.log(JSON.stringify({ fatal: String(e).slice(0, 600), results, errors })); process.exit(2); });

const browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] });
const ctx = await browser.newContext({ viewport: { width: 1400, height: 850 }, acceptDownloads: true });
const page = await ctx.newPage();
page.on('pageerror', (e) => errors.push(e.stack || e.message));
page.on('console', (m) => { if (m.type() === 'error') errors.push(m.text()); });
const settle = () => page.waitForTimeout(350);
const B = (fn, arg) => page.evaluate(fn, arg);

await page.goto(base + '/builder.html');
await page.waitForFunction(() => window.__builder && window.__builder.S.a, null, { timeout: 30000 });
check('builder loads the RRP reference by default', await B(() => window.__builder.S.a.type === 'RRP' && window.__builder.S.a.dof === 3));

// 1. the drawn frames ARE the server's frames (and the viewer computes nothing)
const worstFrames = () => B(async () => {
  const { S, view } = window.__builder; let worst = 0;
  const rng = (a, b) => a + Math.random() * (b - a);
  for (let k = 0; k < 15; k++) {
    S.q = S.a.joints.filter((j) => j.index !== null).map((j) => rng(-1.2, 1.2) * (j.type === 'P' ? 0.5 : 1));
    await window.__builder.refresh(false);
    const server = await (await fetch('/api/robot/analyze', { method: 'POST', body: JSON.stringify({ robot: S.robot, q: S.q }) })).json();
    const w = view.worldMatrices();
    server.links.forEach((l, i) => { for (let r = 0; r < 4; r++) for (let c = 0; c < 4; c++) worst = Math.max(worst, Math.abs(w[i][c * 4 + r] - l.T[r * 4 + c])); });
  }
  return worst;
});
check('three.js link frames == /api/robot/analyze frames', (await worstFrames()) < 1e-5);

// 2. switching appearance keeps every transform and only flips which representation is visible
const before = await B(() => window.__builder.view.worldMatrices());
const visBefore = await B(() => { let c = 0, k = 0; window.__builder.view.robotRoot.traverse((o) => { if (o.userData.style === 'commercial' && o.visible) c++; if (o.userData.style === 'classic' && o.visible) k++; }); return [c, k]; });
await page.click('#style-switch button[data-style=classic]'); await settle();
if (shots) await page.screenshot({ path: shots + '/builder_classic.png' });
const after = await B(() => window.__builder.view.worldMatrices());
const visAfter = await B(() => { let c = 0, k = 0; window.__builder.view.robotRoot.traverse((o) => { if (o.userData.style === 'commercial' && o.visible) c++; if (o.userData.style === 'classic' && o.visible) k++; }); return [c, k]; });
check('appearance switch leaves all transforms untouched', JSON.stringify(before) === JSON.stringify(after));
check('appearance switch swaps the visible representation', visBefore[0] > 0 && visBefore[1] === 0 && visAfter[0] === 0 && visAfter[1] > 0, JSON.stringify([visBefore, visAfter]));
await page.click('#style-switch button[data-style=commercial]'); await settle();
if (shots) await page.screenshot({ path: shots + '/builder_commercial.png' });

// 3. every template loads, is valid and drawable
await page.click('#tabs button[data-tab=library]');
const keys = await B(() => [...document.querySelectorAll('button[data-tpl]')].map((b) => b.dataset.tpl));
let tplOk = true, tplInfo = [];
for (const key of keys) {
  await page.click(`button[data-tpl="${key}"]`); await settle();
  const st = await B(() => ({ valid: window.__builder.S.valid, type: window.__builder.S.a && window.__builder.S.a.type, links: window.__builder.view.linkGroups.length, meshes: (() => { let n = 0; window.__builder.view.robotRoot.traverse((o) => { if (o.isMesh) n++; }); return n; })() }));
  tplInfo.push([key, st.type]); if (!st.valid || st.meshes === 0 && key !== 'empty') tplOk = false;
  await page.click('#tabs button[data-tab=library]');
}
check('all templates load valid and render geometry', tplOk, JSON.stringify(tplInfo));

// 4. build a robot from scratch through the UI
await page.click('button[data-tpl="empty"]'); await settle();
await page.click('#tabs button[data-tab=builder]');
for (const t of ['R', 'R', 'P']) { await page.selectOption('#add-type', t); await page.click('#btn-add'); await settle(); }
const built = await B(() => ({ type: window.__builder.S.a.type, dof: window.__builder.S.a.dof, valid: window.__builder.S.valid, items: document.querySelectorAll('#chain li').length }));
check('building R,R,P from scratch gives a valid 3-DOF chain', built.type === 'RRP' && built.dof === 3 && built.valid && built.items === 4, JSON.stringify(built));

// edit the new joints' geometry through the property form and see it in the model
await page.click('#chain li[data-id="r1"]'); await settle();
await page.fill('input[data-path="joints.0.origin.xyz.2"]', '0.5'); await page.dispatchEvent('input[data-path="joints.0.origin.xyz.2"]', 'change'); await settle();
await page.click('#chain li[data-id="r2"]'); await settle();
await page.fill('input[data-path="joints.1.origin.xyz.0"]', '0.6'); await page.dispatchEvent('input[data-path="joints.1.origin.xyz.0"]', 'change'); await settle();
const home = await B(() => window.__builder.S.a.tip.position);
check('property edits change the server-side model', Math.abs(home[2] - 0.5) < 1e-9 && Math.abs(home[0] - 0.6) < 1e-9, JSON.stringify(home));

// 5. sliders drive the same server numbers
await page.click('#tabs button[data-tab=kin]'); await settle();
await page.evaluate(() => { const r = document.querySelector('input[type=range][data-q="0"]'); r.value = '0.8'; r.dispatchEvent(new Event('input', { bubbles: true })); });
await page.waitForTimeout(600);
const tip = await B(async () => { const { S } = window.__builder; const a = await (await fetch('/api/robot/analyze', { method: 'POST', body: JSON.stringify({ robot: S.robot, q: S.q }) })).json(); return { ui: S.a.tip.position, srv: a.tip.position, q: S.q }; });
check('slider q1=0.8 rad rotates the tip about z (x = 0.6·cos q1)', Math.abs(tip.q[0] - 0.8) < 2e-3 && Math.abs(tip.ui[0] - 0.6 * Math.cos(tip.q[0])) < 1e-9 && tip.ui.every((v, i) => Math.abs(v - tip.srv[i]) < 1e-12), JSON.stringify(tip));
check('kinematics panel shows matrix, Jacobian and singularity status', (await B(() => document.querySelectorAll('#kin-out table.mat').length >= 1 && /Jacobiano/.test(document.querySelector('#kin-out').textContent) && /regular|singular/.test(document.querySelector('#kin-out').textContent))));
// IK through the UI
await page.fill('#ik-x', '0.4'); await page.fill('#ik-y', '0.3'); await page.fill('#ik-z', '0.9');
await page.click('#btn-ik'); await page.waitForSelector('#ik-out .badge', { timeout: 20000 });
check('IK panel reports a verdict with solutions', await B(() => /reachable|limits|no_convergence/.test(document.querySelector('#ik-out').textContent)));

// 6. invalid structures: orphan link entered through the JSON editor
await page.click('#tabs button[data-tab=builder]'); await settle();
const bad = await B(() => { const r = JSON.parse(JSON.stringify(window.__builder.S.robot)); r.links.push({ id: 'orphan', kind: 'link', visual: null, inertial: {} }); return JSON.stringify(r); });
await page.evaluate((t) => { document.querySelector('#json-text').value = t; }, bad);
await page.evaluate(() => document.querySelectorAll('details').forEach((d) => { d.open = true; }));
await page.click('#btn-json-apply'); await settle();
const inv = await B(() => ({ valid: window.__builder.S.valid, banner: !document.querySelector('#issues-banner').hidden && document.querySelector('#issues-banner').textContent }));
check('disconnected component is explained and blocks analysis', inv.valid === false && /desconectados/.test(inv.banner), inv.banner);
await page.click('#btn-undo'); await settle();
check('undo restores the valid robot', await B(() => window.__builder.S.valid === true));

// 7. dynamics availability is honest
await page.click('#tabs button[data-tab=library]'); await page.click('button[data-tpl="scara"]'); await settle();
await page.click('#tabs button[data-tab=dyn]'); await settle();
check('SCARA template: dynamics "no disponible" with the missing data listed', await B(() => /no disponible/.test(document.querySelector('.panel[data-tab=dyn]').textContent) && /masa de/.test(document.querySelector('.panel[data-tab=dyn]').textContent) && !document.querySelector('#btn-dyn')));
await page.click('#tabs button[data-tab=library]'); await page.click('button[data-tpl="rrp"]'); await settle();
await page.click('#tabs button[data-tab=dyn]'); await settle();
const dynTxt = await B(() => document.querySelector('.panel[data-tab=dyn]').textContent);
check('RRP: dynamics "calculado" with gravity torques and M(q)', /calculado/.test(dynTxt) && /τg q1/.test(dynTxt) && /Matriz de masa/.test(dynTxt));

// 8. workspace cloud
await page.click('#tabs button[data-tab=work]'); await page.click('#btn-ws'); await page.waitForSelector('.panel[data-tab=work] table.kv', { timeout: 20000 });
check('workspace cloud is drawn', await B(() => window.__builder.view.cloud.children.length === 1 && window.__builder.view.cloud.children[0].geometry.attributes.position.count > 1000));

// 9. library persistence + export/import
await page.click('#tabs button[data-tab=library]');
await page.fill('#save-name', 'mi-rrp'); await page.click('#btn-save'); await settle();
await page.reload(); await page.waitForFunction(() => window.__builder && window.__builder.S.a);
await page.click('#tabs button[data-tab=library]'); await settle();
await page.waitForSelector('.libitem', { timeout: 5000 }).catch(() => {});
check('saved configuration survives a reload', await B(() => /mi-rrp/.test(document.querySelector('.panel[data-tab=library]').textContent)), await B(() => (localStorage.getItem('rmc.robot.library') ? 'storage ok ' : 'storage empty ') + document.querySelector('.panel[data-tab=library]').textContent.slice(-300)));
const [dl] = await Promise.all([page.waitForEvent('download'), page.click('#btn-exp-json')]);
const exported = fs.readFileSync(await dl.path(), 'utf8');
const parsed = JSON.parse(exported);
check('JSON export is a versioned rmc.robot file', parsed.schema === 'rmc.robot' && parsed.version === 1 && parsed.links.length === 5);
await page.click('button[data-tpl="cartesian"]'); await settle(); await page.click('#tabs button[data-tab=library]');
await page.setInputFiles('#file-in', { name: 'r.json', mimeType: 'application/json', buffer: Buffer.from(exported) }); await settle(); await settle();
check('importing the exported file restores the robot', await B(() => window.__builder.S.a.type === 'RRP'));
await page.click('#tabs button[data-tab=library]'); await settle();
const [dl2] = await Promise.all([page.waitForEvent('download'), page.click('#btn-exp-urdf')]);
check('URDF export produces <robot>', fs.readFileSync(await dl2.path(), 'utf8').includes('<robot'));

// 10. interactive latency (server round trip per slider event)
await page.click('#tabs button[data-tab=kin]'); await settle();
const ms = await B(async () => { const t0 = performance.now(); for (let i = 0; i < 25; i++) { window.__builder.S.q[0] = i * 0.05; await window.__builder.refresh(false); } return (performance.now() - t0) / 25; });
check('pose update round trip < 150 ms', ms < 150, ms.toFixed(1) + ' ms');

// 11. generic motion + programming with synchronized plots
await page.click('#tabs button[data-tab=library]'); await page.click('button[data-tpl="scara"]'); await settle();
await page.click('#tabs button[data-tab=motion]'); await settle();
await page.fill('#mv-t0', '0.5'); await page.fill('#mv-t1', '0.4');
await B(() => window.__builder.runMotion()); await settle();
check('motion: plots are drawn for q, qd, p', await B(() => document.querySelectorAll('#plots-motion canvas').length >= 3));
check('motion: after playback the viewer sits on the planned end pose', await B(() => Math.abs(window.__builder.S.q[0] - 0.5) < 1e-3));
await page.fill('#mv-t0', '9');
await B(() => window.__builder.runMotion()); await settle();
check('motion: out-of-limits plan is rejected with a message', await B(() => /fuera|límite|limit/i.test(document.querySelector('#mv-info').textContent)), await B(() => document.querySelector('#mv-info').textContent));
await page.click('#tabs button[data-tab=prog]'); await settle(); await page.waitForTimeout(500);
await B(() => window.__builder.runProgram()); await page.waitForTimeout(2500);
check('program: generic example runs on SCARA', await B(() => /terminado/i.test(document.querySelector('#px-status').textContent)), await B(() => document.querySelector('#px-status').textContent));
check('program: console shows output and plots exist', await B(() => document.querySelector('#console').textContent.length > 0 && document.querySelectorAll('#plots-prog canvas').length >= 3));

// 12. industrial appearance: purely visual, per template
{
  const worlds = () => B(() => window.__builder.view.linkGroups.map((g) => { g.updateWorldMatrix(true, false); return g.matrixWorld.toArray(); }));
  await page.click('#tabs button[data-tab=library]');
  let worst = 0, visibleOk = true;
  for (const tpl of ['rrp', 'scara', 'cylindrical', 'articulated6', 'cartesian']) {
    await page.click(`button[data-tpl="${tpl}"]`); await settle();
    const w0 = await worlds();
    await page.click('#style-switch button[data-style=industrial]'); await settle();
    const w1 = await worlds();
    worst = Math.max(worst, ...w0.flatMap((m, i) => m.map((v, j) => Math.abs(v - w1[i][j]))));
    visibleOk = visibleOk && await B(() => { let ind = 0, other = 0; window.__builder.view.robotRoot.traverse((o) => { if (o.userData.style === 'industrial' && o.visible) ind++; if ((o.userData.style === 'commercial' || o.userData.style === 'classic') && o.visible) other++; }); return ind > 0 && other === 0; });
    await page.click('#style-switch button[data-style=commercial]'); await settle();
    await page.click('#tabs button[data-tab=library]');
  }
  check('industrial appearance: link frames identical for 5 templates', worst === 0, worst);
  check('industrial appearance: only industrial parts visible while selected', visibleOk);
  await page.click('#style-switch button[data-style=industrial]'); await settle();
  for (const pal of ['white', 'fanuc', 'kuka']) { await page.selectOption('#style-palette', pal); await settle(); }
  check('industrial palette switch rebuilds without errors', await B(() => window.__builder.view.palette === 'kuka'));
  check('palette selector appears only for the industrial look', await B(() => !document.querySelector('#style-palette').hidden));
  await page.click('#style-switch button[data-style=commercial]'); await settle();
  check('palette selector hidden for other looks', await B(() => document.querySelector('#style-palette').hidden));
}

check('no console / page errors', errors.length === 0, errors.slice(0, 3).join(' | '));
console.log(JSON.stringify(results));
await browser.close();
