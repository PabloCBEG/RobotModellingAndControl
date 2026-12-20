// "Industrial" skin: a purely visual layer (painted housings, joint drums, bolts, seams, service panels)
// in the style of commercial industrial robots. It hangs from the SAME frame groups the functional
// model already uses and never computes kinematics: switching skins cannot change a transform.
//
// Everything is built in the local frame of the owner (link frame or joint frame) from the same
// geometry the original skin uses (segment ends, radii, joint axes, travel), so the shapes stay
// faithful to the functional robot and only the finish changes.
import * as THREE from 'three';

const V = (a) => new THREE.Vector3(...a);
const clamp = (x, lo, hi) => Math.min(hi, Math.max(lo, x));

export const PALETTES = {
  kuka: { name: 'Naranja KUKA', shell: 0xe8610a, joint: 0x2b2f34, cap: 0xe8610a },
  white: { name: 'Blanco técnico', shell: 0xe4e8ec, joint: 0xaab2ba, cap: 0xee6a14 },
  fanuc: { name: 'Amarillo / negro', shell: 0xf2c200, joint: 0x25282c, cap: 0xf2c200 },
};
export const DEFAULT_PALETTE = 'kuka';

/** Soft studio lighting (same idea as the commercial look) as an environment map. */
export function studioEnvironment(renderer) {
  const env = new THREE.Scene();
  env.add(new THREE.Mesh(new THREE.BoxGeometry(14, 14, 14), new THREE.MeshBasicMaterial({ color: 0x9aa7b4, side: THREE.BackSide })));
  const panel = (x, y, z, w, h, color, rx, ry) => {
    const p = new THREE.Mesh(new THREE.PlaneGeometry(w, h), new THREE.MeshBasicMaterial({ color, side: THREE.DoubleSide }));
    p.position.set(x, y, z); p.rotation.set(rx, ry, 0); env.add(p);
  };
  panel(0, 0, 6.8, 9, 9, 0xffffff, 0, 0);
  panel(6.5, -2, 3, 5, 3, 0xfff4e0, 0, Math.PI / 2);
  panel(-6.5, 3, 2, 5, 3, 0xdfeaff, 0, Math.PI / 2);
  panel(0, 6.5, 2, 8, 2, 0xffffff, Math.PI / 2, 0);
  const pm = new THREE.PMREMGenerator(renderer);
  const tex = pm.fromScene(env, 0.03).texture;
  pm.dispose();
  return tex;
}

const paint = (color, o = {}) => new THREE.MeshPhysicalMaterial({ color, metalness: 0.2, roughness: 0.36, clearcoat: 1, clearcoatRoughness: 0.12, ...o });

/** A fresh set of materials (one set per selectable part so selection highlight stays local). */
export function makeMaterials(key = DEFAULT_PALETTE) {
  const p = PALETTES[key] || PALETTES[DEFAULT_PALETTE];
  return {
    shell: paint(p.shell),
    panel: paint(new THREE.Color(p.shell).multiplyScalar(0.86)),
    joint: paint(p.joint, { metalness: 0.4, roughness: 0.46, clearcoat: 0.5 }),
    cap: paint(p.cap),
    trim: paint(0x1f2328, { metalness: 0.5, roughness: 0.5, clearcoat: 0.2 }),
    steel: new THREE.MeshStandardMaterial({ color: 0xc4cad1, metalness: 1, roughness: 0.3 }),
    chrome: new THREE.MeshStandardMaterial({ color: 0xe3e7eb, metalness: 1, roughness: 0.12 }),
    rubber: new THREE.MeshStandardMaterial({ color: 0x15171a, metalness: 0, roughness: 0.85 }),
  };
}

// ---- helpers -----------------------------------------------------------------------------------
/** Quaternion sending local +Y to ``axis`` and local +X to the projection of ``hint`` (a stable "front"). */
function basisY(axis, hint = new THREE.Vector3(0, 0, 1)) {
  const y = axis.clone().normalize();
  let x = hint.clone().sub(y.clone().multiplyScalar(hint.dot(y)));
  if (x.lengthSq() < 1e-6) {
    x = Math.abs(y.x) < 0.9 ? new THREE.Vector3(1, 0, 0) : new THREE.Vector3(0, 0, 1);
    x.sub(y.clone().multiplyScalar(x.dot(y)));
  }
  x.normalize();
  const z = new THREE.Vector3().crossVectors(x, y);
  return new THREE.Quaternion().setFromRotationMatrix(new THREE.Matrix4().makeBasis(x, y, z));
}

const lathe = (pts, mat, seg = 56) => new THREE.Mesh(new THREE.LatheGeometry(pts.map(([r, y]) => new THREE.Vector2(r, y)), seg), mat);
const cyl = (r, h, mat, seg = 40) => new THREE.Mesh(new THREE.CylinderGeometry(r, r, h, seg), mat);

/** Filleted cylinder (axis = local Y). */
function roundedCyl(r, h, f, mat) {
  f = Math.min(f, r * 0.5, h * 0.45);
  const pts = [[0, -h / 2], [r - f, -h / 2]];
  for (let i = 1; i <= 4; i++) { const a = (i / 4) * Math.PI / 2; pts.push([r - f + f * Math.sin(a), -h / 2 + f - f * Math.cos(a)]); }
  for (let i = 1; i <= 4; i++) { const a = (i / 4) * Math.PI / 2; pts.push([r - f + f * Math.cos(a), h / 2 - f + f * Math.sin(a)]); }
  pts.push([r - f, h / 2], [0, h / 2]);
  return lathe(pts, mat);
}

/** Hex-head screws on a circle (axis Y), plain geometry: cheap and reads as hardware. */
function boltRing(parent, radius, n, y, dir, s, mat, phase = 0) {
  const geo = new THREE.CylinderGeometry(0.0075 * s, 0.0075 * s, 0.006 * s, 6);
  for (let i = 0; i < n; i++) {
    const a = phase + (i / n) * Math.PI * 2;
    const b = new THREE.Mesh(geo, mat);
    b.position.set(Math.cos(a) * radius, y + dir * 0.003 * s, Math.sin(a) * radius);
    parent.add(b);
  }
}

function seam(r, tube, mat) { // thin dark ring in the XZ plane (panel split line)
  const t = new THREE.Mesh(new THREE.TorusGeometry(r, tube, 8, 64), mat);
  t.rotation.x = Math.PI / 2;
  return t;
}

// ---- parts ---------------------------------------------------------------------------------------
/**
 * Painted arm housing between two points: two-piece barrel shell, dark end collars, a split line,
 * a service panel with screws, cooling slots. Optional steel flanges at the ends.
 */
export function housing(a, b, r, M, { flangeStart = false, flangeEnd = false, tool = 0, hint } = {}) {
  const A = V(a), B = V(b), d = B.clone().sub(A), L = d.length();
  const g = new THREE.Group();
  if (L < 1e-4) return g;
  const s = clamp(r / 0.1, 0.35, 1.6);
  g.position.copy(A.clone().add(B).multiplyScalar(0.5));
  g.quaternion.copy(basisY(d, hint));
  const c = L > 0.2 ? Math.min(0.05 * s, L * 0.14) : 0;        // collar length
  const y0 = -L / 2 + c, y1 = L / 2 - c, span = y1 - y0;
  const rEnd = r * 0.94, bulge = r * 0.055;
  const radiusAt = (t) => rEnd + bulge * Math.sin(Math.PI * clamp(t, 0, 1));
  const prof = [[0, y0], [rEnd * 0.96, y0]];
  const N = 16;
  for (let i = 0; i <= N; i++) { const t = i / N; prof.push([radiusAt(t), y0 + span * t]); }
  prof.push([rEnd * 0.96, y1], [0, y1]);
  g.add(lathe(prof, M.shell));
  if (c > 0) {
    for (const sgn of [-1, 1]) {
      const col = roundedCyl(r * 0.975, c, 0.006 * s, M.joint);
      col.position.y = sgn * (L / 2 - c / 2);
      g.add(col);
      const ring = seam(r * 0.975, 0.0028 * s, M.trim); ring.position.y = sgn * (L / 2 - c);
      g.add(ring);
    }
  }
  // split line: the shell is two covers screwed together
  if (span > 0.3) {
    const tS = 0.42, ys = y0 + span * tS;
    const ring = seam(radiusAt(tS) + 0.0008, 0.0035 * s, M.trim); ring.position.y = ys; g.add(ring);
    boltRing(g, radiusAt(tS) + 0.0005, 10, ys, 0, s * 0.8, M.steel); // tiny fasteners along the seam
  }
  // service panel (+X) with four screws, cooling slots (-X)
  if (span > 0.22) {
    const plen = Math.min(span * 0.36, 0.3 * s + 0.04), pw = r * 0.62, th = 0.008 * s;
    const yc = y0 + span * 0.72;
    const rr = radiusAt(0.72);
    const px = Math.sqrt(Math.max(rr * rr - (pw / 2) ** 2, 1e-6)) - 0.002 * s + th / 2; // corners sit on the curved shell
    const pan = new THREE.Mesh(new THREE.BoxGeometry(th, plen, pw), M.panel);
    pan.position.set(px, yc, 0); g.add(pan);
    const hd = new THREE.CylinderGeometry(0.0065 * s, 0.0065 * s, 0.005 * s, 6);
    for (const dy of [-1, 1]) for (const dz of [-1, 1]) {
      const sc = new THREE.Mesh(hd, M.steel);
      sc.rotation.z = -Math.PI / 2;
      sc.position.set(px + th / 2 + 0.0015 * s, yc + dy * (plen / 2 - 0.02 * s), dz * (pw / 2 - 0.02 * s));
      g.add(sc);
    }
    const slot = new THREE.BoxGeometry(0.0035 * s, plen * 0.34, 0.006 * s);
    for (let i = -2; i <= 2; i++) {
      const sl = new THREE.Mesh(slot, M.trim);
      const zz = i * 0.014 * s;
      sl.position.set(-Math.sqrt(Math.max(radiusAt(0.3) ** 2 - zz * zz, 1e-6)) + 0.0004, y0 + span * 0.3, zz); g.add(sl);
    }
  }
  const flange = (sign, big) => {
    const f = new THREE.Group();
    const R = big ? r * 1.7 : r * 0.82, T = (big ? 0.03 : 0.02) * s;
    const disc = roundedCyl(R, T, 0.004 * s, M.steel); f.add(disc);
    if (big) {
      boltRing(f, R * 0.82, 10, T / 2, 1, s, M.trim);
    } else {
      const face = roundedCyl(R * 0.62, 0.004 * s, 0.001, M.trim); face.position.y = sign * (T / 2); f.add(face);
      boltRing(f, R * 0.74, 6, T / 2 * sign, sign, s * 0.9, M.trim);
      const pin = cyl(0.006 * s, 0.012 * s, M.chrome, 16); pin.position.set(R * 0.28, sign * (T / 2 + 0.004 * s), 0); f.add(pin);
    }
    f.position.y = sign * (L / 2 + (big ? -T / 2 : T / 2));
    if (sign < 0 && big) f.rotation.x = 0;
    g.add(f);
  };
  if (flangeStart) flange(-1, true);
  const toolSign = tool || (flangeEnd ? 1 : 0);
  if (toolSign) flange(toolSign, false);
  return g;
}

/** Rotary joint unit: main drum, painted caps with a bolt circle and cover plate, seams, side motor. */
export function jointDrum(center, axis, r, w, M, { hint, motor = true } = {}) {
  const g = new THREE.Group();
  const s = clamp(r / 0.1, 0.35, 1.6);
  const R = r * 1.2;
  g.position.copy(V(center));
  g.quaternion.copy(basisY(V(axis), hint));
  g.add(roundedCyl(R, w, 0.012 * s, M.joint));
  for (const sgn of [-1, 1]) {
    const y = sgn * (w / 2);
    const cap = roundedCyl(R * 0.84, 0.014 * s, 0.004 * s, M.cap); cap.position.y = y + sgn * 0.003 * s; g.add(cap);
    const boss = roundedCyl(R * 0.42, 0.012 * s, 0.003 * s, M.trim); boss.position.y = y + sgn * (0.013 * s); g.add(boss);
    const hub = roundedCyl(R * 0.17, 0.006 * s, 0.002 * s, M.steel); hub.position.y = y + sgn * (0.02 * s); g.add(hub);
    boltRing(g, R * 0.67, 12, y + sgn * 0.01 * s, sgn, s, M.steel, sgn > 0 ? 0 : Math.PI / 12);
    const sm = seam(R * 0.995, 0.0028 * s, M.trim); sm.position.y = y - sgn * 0.008 * s; g.add(sm);
  }
  const mid = seam(R * 1.0, 0.0022 * s, M.trim); g.add(mid);
  if (motor) { // gear motor + connector, on the +Z side
    const m = roundedCyl(R * 0.36, R * 0.95, 0.008 * s, M.trim);
    m.rotation.x = Math.PI / 2; m.position.set(0, 0, R * 0.98); g.add(m);
    const mc = roundedCyl(R * 0.3, 0.02 * s, 0.004 * s, M.joint);
    mc.rotation.x = Math.PI / 2; mc.position.set(0, 0, R * 1.5); g.add(mc);
    const con = new THREE.Mesh(new THREE.BoxGeometry(0.03 * s, 0.04 * s, 0.03 * s), M.rubber);
    con.position.set(0, R * 0.34, R * 1.1); g.add(con);
  }
  return g;
}

/** Linear axis: painted sleeve with caps and bolts, chrome rod with rubber bellows over the travel. */
export function slideUnit(center, axis, lo, hi, r, M, { hint } = {}) {
  const g = new THREE.Group();
  const s = clamp(r / 0.1, 0.35, 1.6);
  g.position.copy(V(center));
  g.quaternion.copy(basisY(V(axis), hint));
  const sl = 0.17 * s + 0.02;
  g.add(roundedCyl(r * 0.88, sl, 0.01 * s, M.shell));
  for (const sgn of [-1, 1]) {
    const cap = roundedCyl(r * 0.92, 0.028 * s, 0.005 * s, M.joint); cap.position.y = sgn * (sl / 2 - 0.014 * s); g.add(cap);
    boltRing(g, r * 0.72, 8, sgn * sl / 2 + (sgn > 0 ? 0 : 0), sgn, s * 0.9, M.steel);
  }
  g.add(seam(r * 0.885, 0.0025 * s, M.trim));
  const rr = r * 0.34, a = Math.min(lo, -0.05), b2 = Math.max(hi, 0.05);
  const rod = cyl(rr, b2 - a, M.chrome, 32); rod.position.y = (a + b2) / 2; g.add(rod);
  const bell = (y0, y1) => { // rubber boot: inner sleeve + closely spaced folds
    const len = Math.abs(y1 - y0); if (len < 0.03) return;
    const boot = cyl(rr * 1.42, len, M.rubber, 28); boot.position.y = (y0 + y1) / 2; g.add(boot);
    const n = Math.min(40, Math.max(4, Math.round(len / (0.011 * s))));
    const geo = new THREE.TorusGeometry(rr * 1.5, 0.0058 * s, 8, 28);
    for (let i = 0; i <= n; i++) { const t = new THREE.Mesh(geo, M.rubber); t.rotation.x = Math.PI / 2; t.position.y = y0 + (y1 - y0) * (i / n); g.add(t); }
  };
  bell(-sl / 2, a + 0.02); bell(sl / 2, b2 - 0.02);
  const end = (y, sgn) => { const e = roundedCyl(rr * 1.9, 0.025 * s, 0.004 * s, M.steel); e.position.y = y + sgn * 0.0125 * s; g.add(e); boltRing(g, rr * 1.35, 6, y + sgn * 0.025 * s, sgn, s * 0.8, M.trim); };
  end(a, -1); end(b2, 1);
  return g;
}

/** Floor plate with chamfer and four anchor bolts. */
export function basePlate(sx, sy, sz, M) {
  const g = new THREE.Group();
  g.add(new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), M.joint));
  const top = new THREE.Mesh(new THREE.BoxGeometry(sx * 0.985, sy * 0.985, 0.004), M.trim); top.position.z = sz / 2 + 0.001; g.add(top);
  const hd = new THREE.CylinderGeometry(0.018, 0.018, 0.012, 6), wa = new THREE.CylinderGeometry(0.03, 0.03, 0.004, 32);
  for (const x of [-1, 1]) for (const y of [-1, 1]) {
    const px = x * (sx / 2 - 0.07), py = y * (sy / 2 - 0.07);
    const w = new THREE.Mesh(wa, M.steel); w.rotation.x = Math.PI / 2; w.position.set(px, py, sz / 2 + 0.005); g.add(w);
    const h = new THREE.Mesh(hd, M.steel); h.rotation.x = Math.PI / 2; h.position.set(px, py, sz / 2 + 0.013); g.add(h);
  }
  return g;
}

/** Chrome slide rail with end caps (used where the original draws a plain guide cylinder). */
export function rail(center, axis, length, r, M) {
  const g = new THREE.Group();
  g.position.copy(V(center)); g.quaternion.copy(basisY(V(axis)));
  const rod = cyl(r * 0.6, length, M.chrome, 32); g.add(rod);
  for (const sgn of [-1, 1]) { const cp = roundedCyl(r * 1.1, 0.02, 0.004, M.trim); cp.position.y = sgn * length / 2; g.add(cp); }
  return g;
}

export function ball(r, M) { return new THREE.Mesh(new THREE.SphereGeometry(r, 32, 20), M.shell); }
export function plainBox(size, M) { const g = new THREE.Group(); g.add(new THREE.Mesh(new THREE.BoxGeometry(...size), M.shell)); return g; }

/** Mark every mesh of a built part as shadow caster/receiver. */
export function enableShadows(root) {
  root.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
}
