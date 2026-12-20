// 3D view: real kinematic hierarchy (Object3D groups driven by DH transforms).
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { jointTransform } from './kin.js';
import * as IND from './industrial.js';

const m4 = (a) => new THREE.Matrix4().set(...a); // row-major input
const Y = new THREE.Vector3(0, 1, 0);
const LINK_COLORS = [0x5a7d9a, 0x4f9d8f, 0x8e6bbf];
const ACT_COLOR = 0xc0392b;
const JOINT_COLORS = ['#e67e22', '#e67e22', '#27ae60']; // revolute orange, prismatic green

function cylinderBetween(a, b, r, material, open = false) {
  const A = new THREE.Vector3(...a), B = new THREE.Vector3(...b);
  const dir = B.clone().sub(A);
  const mesh = new THREE.Mesh(new THREE.CylinderGeometry(r, r, dir.length(), 40, 1, open), material);
  mesh.position.copy(A.clone().add(B).multiplyScalar(0.5));
  mesh.quaternion.setFromUnitVectors(Y, dir.normalize());
  return mesh;
}

export function textSprite(text, color = '#222', scale = 0.28) {
  const c = document.createElement('canvas');
  c.width = 256; c.height = 96;
  const g = c.getContext('2d');
  g.font = 'bold 54px system-ui, sans-serif';
  g.textAlign = 'center'; g.textBaseline = 'middle';
  g.lineWidth = 8; g.strokeStyle = 'rgba(255,255,255,.92)'; g.strokeText(text, 128, 48);
  g.fillStyle = color; g.fillText(text, 128, 48);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true }));
  s.scale.set(scale, scale * 0.375, 1);
  s.renderOrder = 10;
  return s;
}

/** Builds the arm hierarchy: root(B) -> G0 -> G1 -> G2 -> G3, one group per DH frame. */
export function buildArm(model, { ghost = false } = {}) {
  const root = new THREE.Group();
  const G = [];
  const g0 = new THREE.Group();
  g0.matrixAutoUpdate = false;
  g0.matrix.copy(m4(model.base));
  root.add(g0); G.push(g0);
  model.joints.forEach(() => {
    const g = new THREE.Group();
    g.matrixAutoUpdate = false;
    G[G.length - 1].add(g); G.push(g);
  });
  let meshes = []; // {mesh, joint[, industrial]}
  const mat = (color, extra = {}) => ghost
    ? new THREE.MeshBasicMaterial({ color: 0x1abc9c, transparent: true, opacity: 0.28, depthWrite: false })
    : new THREE.MeshStandardMaterial({ color, metalness: 0.25, roughness: 0.55, ...extra });
  const add = (parent, mesh, joint) => { parent.add(mesh); meshes.push({ mesh, joint }); mesh.userData.joint = joint; };

  if (!ghost) {
    const col = model.column;
    add(root, cylinderBetween([0, 0, 0], [0, 0, col.height], col.radius, mat(0x7f8c8d)), -1);
    const [sx, sy, sz] = model.base_plate.size;
    const plate = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), mat(0x95a5a6, { transparent: true, opacity: 0.55 }));
    plate.position.set(0, 0, -sz / 2);
    add(root, plate, -1);
  }
  model.links.forEach((link, i) => {
    link.segments.forEach((s) => add(G[link.frame], cylinderBetween(s.a, s.b, s.r_outer, mat(LINK_COLORS[i])), link.frame - 1));
  });
  if (!ghost) {
    model.actuators.forEach((ac) => {
      const half = ac.length / 2;
      const a = ac.center.map((c, k) => c - ac.axis[k] * half);
      const b = ac.center.map((c, k) => c + ac.axis[k] * half);
      const m = ac.guide ? mat(0x34495e, { transparent: true, opacity: 0.85 }) : mat(ACT_COLOR);
      const joint = Number(ac.drives.slice(1)) - 1;
      add(G[ac.frame], cylinderBetween(a, b, ac.radius, m), joint);
    });
  }
  const tcp = new THREE.Mesh(new THREE.SphereGeometry(ghost ? 0.035 : 0.045, 20, 12),
    new THREE.MeshBasicMaterial({ color: ghost ? 0x1abc9c : 0xf1c40f, depthTest: false }));
  tcp.renderOrder = 5;
  G[3].add(tcp);

  const setQ = (q) => {
    model.joints.forEach((j, i) => { G[i + 1].matrix.copy(m4(jointTransform(j, q[i]))); });
    root.updateMatrixWorld(true);
  };
  const setSelected = (idx) => {
    if (ghost) return;
    meshes.forEach(({ mesh, joint }) => {
      if (mesh.material.emissive) mesh.material.emissive.setHex(joint === idx && idx >= 0 ? 0x444400 : 0x000000);
    });
  };
  const tcpWorld = () => new THREE.Vector3().setFromMatrixPosition(G[3].matrixWorld);

  // ---- optional "Industrial" skin: a visual layer hung from the same frame groups ----------------------
  let holders = [];
  const clearSkin = () => { holders.forEach((h) => h.parent && h.parent.remove(h)); holders = []; meshes = meshes.filter((m) => !m.industrial); };
  const setSkin = (skin, palette = IND.DEFAULT_PALETTE) => {
    if (ghost) return;
    clearSkin();
    const industrial = skin === 'industrial';
    meshes.forEach((m) => { m.mesh.visible = !industrial; });
    if (industrial) buildIndustrialLayer(model, root, G, palette, (parent, part, joint) => {
      const h = new THREE.Group(); h.add(part); parent.add(h); holders.push(h);
      IND.enableShadows(h);
      part.traverse((o) => { if (o.isMesh) { o.userData.joint = joint; meshes.push({ mesh: o, joint, industrial: true }); } });
    });
  };
  return { root, G, get meshes() { return meshes; }, setQ, setSelected, tcpWorld, setSkin };
}


/** Industrial finish for the RRP simulator, built from the same model data as the original skin. */
function buildIndustrialLayer(model, root, G, palette, attach) {
  const mats = {}; // one material set per selectable joint, so the selection highlight stays local
  const M = (j) => (mats[j] ??= IND.makeMaterials(palette));
  // fixed base: floor plate + pedestal
  const [sx, sy, sz] = model.base_plate.size;
  const plate = IND.basePlate(sx, sy, sz, M(-1)); plate.position.set(0, 0, -sz / 2);
  attach(root, plate, -1);
  const col = model.column, pr = Math.max(col.radius * 1.8, 0.09);
  attach(root, IND.housing([0, 0, 0], [0, 0, col.height], pr, M(-1), { flangeStart: true, hint: new THREE.Vector3(1, 0, 0) }), -1);
  // links: painted housings; the last segment of the last link ends in a tool flange
  const last = model.links.length - 1;
  model.links.forEach((link, i) => {
    link.segments.forEach((sg, k) => {
      const isTool = i === last && k === link.segments.length - 1;
      attach(G[link.frame], IND.housing(sg.a, sg.b, sg.r_outer, M(link.frame - 1), { flangeEnd: isTool }), link.frame - 1);
    });
  });
  // drives: rotary drums for revolute joints, sleeve/rail for the prismatic one
  model.actuators.forEach((ac) => {
    const joint = Number(ac.drives.slice(1)) - 1, jt = model.joints[joint];
    const m = M(joint);
    if (ac.guide) {
      attach(G[ac.frame], IND.rail(ac.center, ac.axis, ac.length, ac.radius, m), joint);
    } else if (jt && jt.type === 'P') {
      attach(G[ac.frame], IND.slideUnit(ac.center, ac.axis, -ac.length * 0.5, ac.length * 0.5, ac.radius, m), joint);
    } else {
      attach(G[ac.frame], IND.jointDrum(ac.center, ac.axis, ac.radius, ac.length * 1.35, m), joint);
    }
  });
}

export class ArmScene {
  constructor(container, model) {
    this.container = container; this.model = model;
    this.dirty = true;
    this.onPick = null;
    this.renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.setClearColor(0xf4f6f8);
    container.appendChild(this.renderer.domElement);
    this.scene = new THREE.Scene();
    this.hemi = new THREE.HemisphereLight(0xffffff, 0x8899aa, 1.0); this.scene.add(this.hemi);
    this.sun = new THREE.DirectionalLight(0xffffff, 1.4); this.sun.position.set(3, -2, 6); this.scene.add(this.sun);
    this.renderer.shadowMap.enabled = true; this.renderer.shadowMap.type = THREE.PCFShadowMap;
    this.skin = 'original'; this.palette = IND.DEFAULT_PALETTE;

    this.persp = new THREE.PerspectiveCamera(45, 1, 0.05, 100);
    this.ortho = new THREE.OrthographicCamera(-3, 3, 3, -3, -50, 100);
    for (const c of [this.persp, this.ortho]) c.up.set(0, 0, 1);
    this.camera = this.persp;
    this.target0 = new THREE.Vector3(-0.5, -0.5, 1.0);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = false;
    this.controls.addEventListener('change', () => this.requestRender());
    this.resetView();

    const grid = new THREE.GridHelper(6, 12, 0x99a3ad, 0xcfd6dc);
    grid.rotation.x = Math.PI / 2; grid.position.set(-0.5, -0.5, 0.001);
    this.scene.add(grid);

    this.floor = new THREE.Mesh(new THREE.PlaneGeometry(14, 14), new THREE.ShadowMaterial({ opacity: 0.22 }));
    this.floor.position.set(-0.5, -0.5, 0); this.floor.receiveShadow = true; this.floor.visible = false;
    this.scene.add(this.floor);
    this.arm = buildArm(model);
    this.scene.add(this.arm.root);
    this.ghost = buildArm(model, { ghost: true });
    this.ghost.root.visible = false;
    this.scene.add(this.ghost.root);

    this._buildOverlays();
    this._buildLimits();
    this._buildTrace();
    this.markers = new THREE.Group(); this.scene.add(this.markers);
    this.marks = new THREE.Group(); this.scene.add(this.marks);
    this.extras = new THREE.Group(); this.scene.add(this.extras);
    this.q = model.config.joints.map((j) => j.home);
    this.setQ(this.q);

    this.ro = new ResizeObserver(() => this.resize());
    this.ro.observe(container);
    this.resize();
    this._pointer();
    const loop = () => { if (this.dirty) { this.dirty = false; this.renderer.render(this.scene, this.camera); } requestAnimationFrame(loop); };
    loop();
  }

  requestRender() { this.dirty = true; }

  // ---- state -------------------------------------------------------------
  setQ(q) {
    this.q = q.slice();
    this.arm.setQ(q);
    this._updateLimitMarkers();
    this.requestRender();
  }
  setGhost(q) {
    if (!q) { this.ghost.root.visible = false; } else { this.ghost.setQ(q); this.ghost.root.visible = true; }
    this.requestRender();
  }
  /** Visual skin only: 'original' | 'industrial'. Never touches transforms, limits or motion. */
  setSkin(skin, palette = this.palette) {
    this.skin = skin; this.palette = palette;
    const ind = skin === 'industrial';
    this.arm.setSkin(skin, palette);
    if (ind && !this.envTexture) this.envTexture = IND.studioEnvironment(this.renderer);
    this.scene.environment = ind ? this.envTexture : null;
    this.scene.background = ind ? new THREE.Color(0xdfe6ec) : null;
    this.renderer.setClearColor(0xf4f6f8);
    this.renderer.toneMapping = ind ? THREE.ACESFilmicToneMapping : THREE.NoToneMapping;
    this.hemi.intensity = ind ? 0.5 : 1.0;
    this.sun.intensity = ind ? 1.8 : 1.4;
    this.sun.castShadow = ind;
    if (ind) {
      this.sun.position.set(2.5, -4.5, 6); this.sun.target.position.set(-0.5, -0.5, 1); this.scene.add(this.sun.target);
      this.sun.shadow.mapSize.set(2048, 2048); this.sun.shadow.bias = -0.0004;
      Object.assign(this.sun.shadow.camera, { left: -4, right: 4, top: 4, bottom: -4, near: 0.5, far: 25 });
      this.sun.shadow.camera.updateProjectionMatrix();
    }
    this.floor.visible = ind;
    this.setSelected(this.selected);
    this.requestRender();
  }
  tcp() { return this.arm.tcpWorld().toArray(); }
  setSelected(idx) { this.selected = idx; this.arm.setSelected(idx); this.requestRender(); }

  // ---- overlays: frames, joint axes, limits ---------------------------------
  _buildOverlays() {
    this.frameObjs = [];
    const names = ['B', '0', '1', '2', '3'];
    const mk = (parent, i) => {
      const grp = new THREE.Group();
      const ax = new THREE.AxesHelper(i === 4 ? 0.4 : 0.3);
      ax.material.depthTest = false; ax.renderOrder = 4;
      grp.add(ax);
      const lab = textSprite(names[i], '#111'); lab.position.set(0.06, 0.06, 0.06);
      grp.add(lab);
      parent.add(grp);
      this.frameObjs.push(grp);
    };
    mk(this.arm.root, 0);
    this.arm.G.forEach((g, i) => mk(g, i + 1));
    this.axisObjs = [];
    this.model.joints.forEach((j, i) => {
      const g = this.arm.G[j.axis_frame];
      const geo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, 0, -0.7), new THREE.Vector3(0, 0, 0.7)]);
      const line = new THREE.Line(geo, new THREE.LineDashedMaterial({ color: new THREE.Color(JOINT_COLORS[i]), dashSize: 0.06, gapSize: 0.04, depthTest: false }));
      line.computeLineDistances(); line.renderOrder = 3;
      const lab = textSprite(j.name + (j.type === 'R' ? ' (giro)' : ' (desliz.)'), JOINT_COLORS[i]);
      lab.position.set(0, 0, 0.78);
      const grp = new THREE.Group(); grp.add(line, lab); g.add(grp);
      // the joint axis passes through the frame origin; for q2 the figure draws the motor at distance L1
      this.axisObjs.push(grp);
    });
    this.setFramesVisible(false);
    this.setAxesVisible(false);
  }
  setFramesVisible(v) { this.frameObjs.forEach((o) => (o.visible = v)); this.requestRender(); }
  setAxesVisible(v) { this.axisObjs.forEach((o) => (o.visible = v)); this.requestRender(); }

  _buildLimits() {
    this.limitMarkers = [];
    this.limitRoots = [];
    const cfg = this.model.config;
    this.model.joints.forEach((j, i) => {
      const spec = cfg.joints[i];
      const parent = this.arm.G[j.axis_frame];
      const grp = new THREE.Group();
      if (j.type === 'R') {
        const span = Math.min(spec.upper - spec.lower, 2 * Math.PI);
        const r0 = 0.24 + 0.05 * i, r1 = r0 + 0.05;
        const ring = new THREE.Mesh(new THREE.RingGeometry(r0, r1, 72, 1, j.theta + spec.lower, span),
          new THREE.MeshBasicMaterial({ color: JOINT_COLORS[i], transparent: true, opacity: 0.45, side: THREE.DoubleSide, depthWrite: false }));
        grp.add(ring);
        for (const ang of [spec.lower, spec.upper]) {
          if (span >= 2 * Math.PI - 1e-9) break;
          const tick = new THREE.Mesh(new THREE.BoxGeometry(r1 - r0 + 0.1, 0.012, 0.012), new THREE.MeshBasicMaterial({ color: 0xc0392b }));
          tick.position.set(Math.cos(j.theta + ang) * (r0 + r1) / 2, Math.sin(j.theta + ang) * (r0 + r1) / 2, 0);
          tick.rotation.z = j.theta + ang; grp.add(tick);
        }
        const needle = new THREE.Mesh(new THREE.BoxGeometry(r1 + 0.05, 0.02, 0.02), new THREE.MeshBasicMaterial({ color: 0x111111, depthTest: false }));
        needle.renderOrder = 6; needle.position.x = (r1 + 0.05) / 2;
        const pivot = new THREE.Group(); pivot.add(needle); grp.add(pivot);
        this.limitMarkers.push({ type: 'R', pivot, theta: j.theta });
      } else {
        const lo = j.d + spec.lower, hi = j.d + spec.upper;
        const line = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.018, hi - lo, 12),
          new THREE.MeshBasicMaterial({ color: JOINT_COLORS[i], transparent: true, opacity: 0.55, depthWrite: false }));
        line.rotation.x = Math.PI / 2; line.position.z = (lo + hi) / 2;
        grp.add(line);
        for (const z of [lo, hi]) {
          const cap = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.16, 0.02), new THREE.MeshBasicMaterial({ color: 0xc0392b }));
          cap.position.z = z; grp.add(cap);
        }
        const dot = new THREE.Mesh(new THREE.SphereGeometry(0.05, 16, 10), new THREE.MeshBasicMaterial({ color: 0x111111, depthTest: false }));
        dot.renderOrder = 6; grp.add(dot);
        this.limitMarkers.push({ type: 'P', dot, d0: j.d });
      }
      parent.add(grp); this.limitRoots.push(grp);
    });
    this.setLimitsVisible(this._limitsVisible ?? false);
  }
  setLimitsVisible(v) { this._limitsVisible = v; this.limitRoots?.forEach((o) => o && (o.visible = v)); this.requestRender(); }
  updateModelConfig(config) {
    this.limitRoots?.forEach((o) => o?.parent?.remove(o));
    this.model.config = config;
    this._buildLimits(); this._updateLimitMarkers();
  }
  _updateLimitMarkers() {
    if (!this.limitMarkers || !this.q) return;
    this.limitMarkers.forEach((m, i) => {
      if (m.type === 'R') m.pivot.rotation.z = m.theta + this.q[i];
      else m.dot.position.z = m.d0 + this.q[i];
    });
  }

  // ---- trace, markers ---------------------------------------------------------
  _buildTrace() {
    this.MAXPTS = 40000;
    this.tracePts = new Float32Array(this.MAXPTS * 3);
    this.traceN = 0;
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(this.tracePts, 3));
    geo.setDrawRange(0, 0);
    this.traceLine = new THREE.Line(geo, new THREE.LineBasicMaterial({ color: 0xe74c3c }));
    this.traceLine.frustumCulled = false;
    // dots on top of the 1-px line so the trace stays visible when zoomed out
    this.tracePoints = new THREE.Points(geo, new THREE.PointsMaterial({ color: 0xe74c3c, size: 3, sizeAttenuation: false }));
    this.tracePoints.frustumCulled = false;
    this.scene.add(this.traceLine, this.tracePoints);
  }
  addTrace(p) {
    if (this.traceN >= this.MAXPTS) return;
    this.tracePts.set(p, this.traceN * 3); this.traceN++;
    this.traceLine.geometry.setDrawRange(0, this.traceN);
    this.traceLine.geometry.attributes.position.needsUpdate = true;
    this.requestRender();
  }
  clearTrace() { this.traceN = 0; this.traceLine.geometry.setDrawRange(0, 0); this.requestRender(); }
  setTraceVisible(v) { this.traceLine.visible = v; this.tracePoints.visible = v; this.requestRender(); }

  /** Replace a named set of point markers: [{p, label, color}] */
  setMarkerSet(name, list, { group = this.markers } = {}) {
    this._sets ??= {};
    (this._sets[name] || []).forEach((o) => o.parent?.remove(o));
    this._sets[name] = list.map(({ p, label, color = '#8e44ad', ring = false }) => {
      const g = new THREE.Group();
      const geo = ring ? new THREE.TorusGeometry(0.07, 0.008, 8, 28) : new THREE.SphereGeometry(0.045, 16, 10);
      const m = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ color, depthTest: false, transparent: true, opacity: 0.9 }));
      m.renderOrder = 7; g.add(m);
      if (label) { const s = textSprite(label, color, 0.34); s.position.set(0, 0, 0.14); g.add(s); }
      g.position.set(...p); group.add(g); return g;
    });
    this.requestRender();
  }
  addMark(p, label) { this.setMarkerSet('mark:' + label + ':' + this.marks.children.length, [{ p, label, color: '#16a085' }], { group: this.marks }); }
  clearMarks() {
    for (const k of Object.keys(this._sets ?? {})) if (k.startsWith('mark:')) { this._sets[k].forEach((o) => o.parent?.remove(o)); delete this._sets[k]; }
    this.requestRender();
  }
  setGuideCircle(center, radius) {
    this._guide?.parent?.remove(this._guide);
    this._guide = null;
    if (center) {
      const pts = [];
      for (let k = 0; k <= 96; k++) { const a = (2 * Math.PI * k) / 96; pts.push(new THREE.Vector3(center[0] + radius * Math.cos(a), center[1] + radius * Math.sin(a), center[2])); }
      this._guide = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineDashedMaterial({ color: 0x8e44ad, dashSize: 0.05, gapSize: 0.03 }));
      this._guide.computeLineDistances();
      this.scene.add(this._guide);
    }
    this.requestRender();
  }

  // ---- workspace, ellipsoid, velocity arrow -----------------------------------------
  setWorkspace(ws) {
    this.wsObjs?.forEach((o) => o.parent?.remove(o));
    this.wsObjs = [];
    if (ws) {
      const n = ws.points.length, pos = new Float32Array(n * 3), col = new Float32Array(n * 3);
      const base = new THREE.Vector3(...ws.joint1_axis_point);
      const c = new THREE.Color();
      ws.points.forEach((p, i) => {
        pos.set(p, i * 3);
        if (ws.near_singular[i]) c.set(0xe74c3c);
        else c.setHSL(0.6 - 0.35 * Math.min(1, new THREE.Vector3(...p).distanceTo(base) / ws.max_reach), 0.7, 0.5);
        col.set([c.r, c.g, c.b], i * 3);
      });
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
      geo.setAttribute('color', new THREE.BufferAttribute(col, 3));
      const pts = new THREE.Points(geo, new THREE.PointsMaterial({ size: 0.024, vertexColors: true, transparent: true, opacity: 0.65, depthWrite: false }));
      // forbidden core: cylinder of radius A around the joint-1 axis (parallel to x_B through (0,0,L0))
      const cyl = new THREE.Mesh(new THREE.CylinderGeometry(ws.inner_cylinder_radius, ws.inner_cylinder_radius, 5, 48, 1, true),
        new THREE.MeshBasicMaterial({ color: 0xe74c3c, transparent: true, opacity: 0.12, side: THREE.DoubleSide, depthWrite: false }));
      cyl.rotation.z = Math.PI / 2; cyl.position.set(-0.5, 0, ws.joint1_axis_point[2]);
      this.scene.add(pts, cyl); this.wsObjs.push(pts, cyl);
    }
    this.requestRender();
  }
  setEllipsoid(p, U, sv, scale = 0.25) {
    this.ell?.parent?.remove(this.ell); this.ell = null;
    if (p) {
      const cols = [0, 1, 2].map((k) => new THREE.Vector3(U[k], U[3 + k], U[6 + k]).multiplyScalar(Math.max(sv[k], 1e-3) * scale));
      const m = new THREE.Mesh(new THREE.SphereGeometry(1, 28, 18), new THREE.MeshBasicMaterial({ color: 0x3498db, transparent: true, opacity: 0.35, depthWrite: false }));
      m.matrixAutoUpdate = false;
      m.matrix.makeBasis(cols[0], cols[1], cols[2]).setPosition(...p);
      this.scene.add(m); this.ell = m;
    }
    this.requestRender();
  }
  setVelocityArrow(p, v = [0, 0, 0], scale = 1.0) {
    this.vArrow?.parent?.remove(this.vArrow); this.vArrow = null;
    const len = Math.hypot(...v);
    if (p && len > 1e-6) {
      this.vArrow = new THREE.ArrowHelper(new THREE.Vector3(...v).normalize(), new THREE.Vector3(...p), len * scale, 0xd35400, 0.08, 0.05);
      this.scene.add(this.vArrow);
    }
    this.requestRender();
  }

  // ---- camera -----------------------------------------------------------------
  resize() {
    const w = this.container.clientWidth || 800, h = this.container.clientHeight || 600;
    this.renderer.setSize(w, h, false);
    this.renderer.domElement.style.width = '100%'; this.renderer.domElement.style.height = '100%';
    this.persp.aspect = w / h; this.persp.updateProjectionMatrix();
    this._fitOrtho();
    this.requestRender();
  }
  _fitOrtho() {
    const w = this.container.clientWidth || 800, h = this.container.clientHeight || 600;
    const half = 2.4;
    this.ortho.left = (-half * w) / h; this.ortho.right = (half * w) / h; this.ortho.top = half; this.ortho.bottom = -half;
    this.ortho.updateProjectionMatrix();
  }
  setOrthographic(on) {
    const from = this.camera, to = on ? this.ortho : this.persp;
    to.position.copy(from.position); to.quaternion.copy(from.quaternion);
    this.camera = to; this.controls.object = to;
    this.controls.update(); this._fitOrtho(); this.requestRender();
  }
  get isOrtho() { return this.camera === this.ortho; }
  resetView() { this.setView('iso'); }
  setView(name) {
    const D = 5.4, t = this.target0.clone();
    const dirs = { iso: [0.75, 0.55, 0.55], front: [0, 1, 0.05], side: [1, 0, 0.05], top: [0.0001, -0.0001, 1], back: [0, -1, 0.05] };
    const d = new THREE.Vector3(...(dirs[name] || dirs.iso)).normalize().multiplyScalar(D);
    for (const c of [this.persp, this.ortho]) { c.position.copy(t).add(d); c.zoom = 1; c.updateProjectionMatrix(); }
    this.controls.target.copy(t); this.controls.update(); this.requestRender();
  }

  // ---- picking ----------------------------------------------------------------
  _pointer() {
    const el = this.renderer.domElement; let down = null;
    el.addEventListener('pointerdown', (e) => { down = [e.clientX, e.clientY]; });
    el.addEventListener('pointerup', (e) => {
      if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4) return;
      const r = el.getBoundingClientRect();
      const ndc = new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
      const ray = new THREE.Raycaster(); ray.setFromCamera(ndc, this.camera);
      const hits = ray.intersectObjects(this.arm.meshes.filter((m) => m.mesh.visible).map((m) => m.mesh), false);
      const idx = hits.length ? hits[0].object.userData.joint : -1;
      this.onPick?.(idx);
    });
  }
  screenshot() { this.renderer.render(this.scene, this.camera); return this.renderer.domElement.toDataURL('image/png'); }
}
