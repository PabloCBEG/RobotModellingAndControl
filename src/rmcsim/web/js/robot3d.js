// 3D viewer for the generic robot builder.
// It draws what the server computed (/api/robot/analyze): world matrices of every link and
// joint frame. It never computes kinematics. Two interchangeable appearances ("classic" and
// "commercial") hang from the SAME frame groups, so switching never touches a transform.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { textSprite } from './scene3d.js';
import * as IND from './industrial.js';

const m4 = (a) => new THREE.Matrix4().set(...a); // row-major, as sent by the server
const Y = new THREE.Vector3(0, 1, 0);
const Z = new THREE.Vector3(0, 0, 1);
const JC = { R: '#e67e22', H: '#d35400', P: '#27ae60', F: '#7f8c8d' };

function cylinderBetween(a, b, r, mat) {
  const A = new THREE.Vector3(...a), B = new THREE.Vector3(...b);
  const d = B.clone().sub(A);
  const m = new THREE.Mesh(new THREE.CylinderGeometry(r, r, Math.max(d.length(), 1e-6), 40), mat);
  m.position.copy(A.clone().add(B).multiplyScalar(0.5));
  m.quaternion.setFromUnitVectors(Y, d.length() > 1e-9 ? d.normalize() : Y);
  return m;
}

const studioEnvironment = IND.studioEnvironment;

export class RobotView {
  constructor(container) {
    this.container = container;
    this.style = 'commercial';
    this.palette = IND.DEFAULT_PALETTE;
    this.opts = { frames: false, axes: true, labels: false };
    this.dirty = true;
    this.renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    container.appendChild(this.renderer.domElement);
    this.scene = new THREE.Scene();
    this.envTexture = studioEnvironment(this.renderer);
    this.hemi = new THREE.HemisphereLight(0xffffff, 0x8899aa, 0.9);
    this.sun = new THREE.DirectionalLight(0xffffff, 1.6);
    this.sun.position.set(3, -2.5, 5);
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(2048, 2048);
    Object.assign(this.sun.shadow.camera, { left: -3, right: 3, top: 3, bottom: -3, near: 0.5, far: 20 });
    this.sun.shadow.bias = -0.0004;
    this.scene.add(this.hemi, this.sun);
    this.camera = new THREE.PerspectiveCamera(45, 1, 0.02, 100);
    this.camera.up.set(0, 0, 1);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.addEventListener('change', () => this.requestRender());
    this.grid = new THREE.GridHelper(4, 16, 0x99a3ad, 0xcfd6dc);
    this.grid.rotation.x = Math.PI / 2; this.grid.position.z = 0.001;
    this.floor = new THREE.Mesh(new THREE.PlaneGeometry(12, 12), new THREE.ShadowMaterial({ opacity: 0.22 }));
    this.floor.receiveShadow = true;
    this.scene.add(this.grid, this.floor);
    this.robotRoot = new THREE.Group();
    this.cloud = new THREE.Group();
    this.marks = new THREE.Group();
    this.scene.add(this.robotRoot, this.cloud, this.marks);
    this.ro = new ResizeObserver(() => this.resize());
    this.ro.observe(container);
    this.setStyle(this.style);
    this.resetView();
    this.resize();
    const loop = () => { if (this.dirty) { this.dirty = false; this.renderer.render(this.scene, this.camera); } requestAnimationFrame(loop); };
    loop();
  }

  requestRender() { this.dirty = true; }
  resetView() {
    this.camera.position.set(1.8, -2.2, 1.6);
    this.controls.target.set(0, 0, 0.5);
    this.controls.update(); this.requestRender();
  }
  frameRobot(radius) {
    const r = Math.max(radius, 0.4);
    this.camera.position.set(r * 1.5, -r * 1.9, r * 1.2 + 0.3);
    this.controls.target.set(0, 0, r * 0.35);
    this.grid.scale.setScalar(Math.max(r / 1.5, 0.5));
    this.controls.update(); this.requestRender();
  }
  resize() {
    const w = this.container.clientWidth || 1, h = this.container.clientHeight || 1;
    this.renderer.setSize(w, h, false);
    this.renderer.domElement.style.width = '100%'; this.renderer.domElement.style.height = '100%';
    this.camera.aspect = w / h; this.camera.updateProjectionMatrix(); this.requestRender();
  }

  // ---- appearance ---------------------------------------------------------------------
  setStyle(style) {
    this.style = style;
    const rich = style === 'commercial' || style === 'industrial'; // physically based looks
    this.scene.environment = rich ? this.envTexture : null;
    this.scene.background = new THREE.Color(rich ? 0xdfe6ec : 0xf4f6f8);
    this.hemi.intensity = rich ? 0.5 : 1.1;
    this.sun.intensity = rich ? 1.8 : 1.0;
    this.sun.castShadow = rich;
    this.floor.visible = rich;
    this.renderer.toneMapping = rich ? THREE.ACESFilmicToneMapping : THREE.NoToneMapping;
    this.renderer.shadowMap.needsUpdate = true;
    this._applyVisibility();
    this.requestRender();
  }
  /** Industrial colour scheme ('kuka' | 'white' | 'fanuc'); rebuilds only the visual layer. */
  setPalette(key) {
    this.palette = key;
    if (this.lastA) this.setModel(this.lastA);
  }
  setOption(key, value) { this.opts[key] = value; this._applyVisibility(); this.requestRender(); }
  _applyVisibility() {
    this.robotRoot.traverse((o) => {
      if (o.userData.style) o.visible = o.userData.style === this.style;
      if (o.userData.overlay === 'frames') o.visible = this.opts.frames;
      if (o.userData.overlay === 'axes') o.visible = this.opts.axes;
      if (o.userData.overlay === 'labels') o.visible = this.opts.labels;
    });
  }

  // ---- model -----------------------------------------------------------------------------
  /** Rebuild all geometry from an analysis (structure/visual change). */
  setModel(a) {
    this.lastA = a;
    this.robotRoot.clear();
    this.linkGroups = []; this.jointGroups = []; this.limitObjs = [];
    this.appearance = a.appearance || {};
    const body = new THREE.Color((this.appearance.commercial || {}).body || '#c9d3dd');
    const accent = new THREE.Color((this.appearance.commercial || {}).accent || '#e8742a');
    const classicCol = (k) => new THREE.Color().setHSL((k * 0.17 + 0.58) % 1, 0.4, 0.55);
    const pbr = (c, extra = {}) => new THREE.MeshPhysicalMaterial({ color: c, metalness: 0.55, roughness: 0.32, clearcoat: 0.6, clearcoatRoughness: 0.25, ...extra });
    const flat = (c, extra = {}) => new THREE.MeshStandardMaterial({ color: c, metalness: 0.1, roughness: 0.8, ...extra });
    const both = (group, make) => { // make(commercial:boolean) -> Object3D
      const c = make(true), k = make(false);
      c.userData.style = 'commercial'; k.userData.style = 'classic';
      c.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
      group.add(c, k);
    };

    const ind = (group, part) => { part.userData.style = 'industrial'; IND.enableShadows(part); group.add(part); };
    const linkR = {}; // radius of each link's housing, used to size the joint units
    const vis = a.links.map((l) => l.visual === null ? !!(l.auto_to && Math.hypot(...l.auto_to) > 1e-6) : l.visual.length > 0);
    const lastVisual = vis.lastIndexOf(true);
    a.links.forEach((lk, k) => {
      const g = new THREE.Group();
      g.matrixAutoUpdate = false; g.matrix.copy(m4(lk.T)); g.userData.link = lk.id;
      this.robotRoot.add(g); this.linkGroups.push(g);
      const lcol = lk.color ? new THREE.Color(lk.color) : null;
      const prims = lk.visual;
      if (prims === null) { // auto "skeleton" link: from this frame to the next joint's origin
        if (lk.auto_to && Math.hypot(...lk.auto_to) > 1e-6) {
          both(g, (commercial) => {
            const grp = new THREE.Group();
            const r = commercial ? 0.05 : 0.025;
            grp.add(cylinderBetween([0, 0, 0], lk.auto_to, r, commercial ? pbr(lcol || body) : flat(lcol || classicCol(k))));
            if (commercial) { const s = new THREE.Mesh(new THREE.SphereGeometry(r, 24, 16), pbr(lcol || body)); s.position.set(...lk.auto_to); grp.add(s); }
            return grp;
          });
        }
      } else {
        prims.forEach((v) => both(g, (commercial) => {
          let geo;
          if (v.shape === 'box') geo = new THREE.BoxGeometry(...v.size);
          else if (v.shape === 'sphere') geo = new THREE.SphereGeometry(v.size[0], 32, 20);
          else {
            const [len, ro, ri] = v.size;
            geo = new THREE.CylinderGeometry(ro, ro, len, 48);
            geo.rotateX(Math.PI / 2); // primitives follow URDF: cylinder axis = local z
            void ri; // hollow cylinders are drawn with their outer radius; the inner one only matters for mass
          }
          const col = v.color ? new THREE.Color(v.color) : (lcol || (k === 0 ? new THREE.Color(0x9aa5b1) : body));
          const mesh = new THREE.Mesh(geo, commercial ? pbr(col) : flat(v.color ? col : (k === 0 ? 0x9aa5b1 : classicCol(k))));
          const holder = new THREE.Group();
          holder.matrixAutoUpdate = false; holder.matrix.copy(m4(v.matrix));
          holder.add(mesh);
          if (!commercial) holder.add(new THREE.LineSegments(new THREE.EdgesGeometry(geo, 30), new THREE.LineBasicMaterial({ color: 0x33414f })));
          else if (v.shape === 'cylinder') {
            const rim = new THREE.Mesh(new THREE.TorusGeometry(v.size[1], Math.min(0.006, v.size[1] * 0.12), 8, 48), pbr(0x2c3742, { metalness: 0.9 }));
            rim.position.z = v.size[0] / 2; const rim2 = rim.clone(); rim2.position.z = -v.size[0] / 2; holder.add(rim, rim2);
          }
          return holder;
        }));
      }
      { // ---- industrial variant of this link (visual layer only)
        const M = IND.makeMaterials(this.palette), part = new THREE.Group(); let rad = 0.05;
        const tip = (k === lastVisual);
        if (prims === null) {
          if (lk.auto_to && Math.hypot(...lk.auto_to) > 1e-6) part.add(IND.housing([0, 0, 0], lk.auto_to, 0.05, M, { tool: tip ? 1 : 0 }));
        } else {
          prims.forEach((v, idx) => {
            const holder = new THREE.Group(); holder.matrixAutoUpdate = false; holder.matrix.copy(m4(v.matrix));
            if (v.shape === 'cylinder') {
              const [len, ro] = v.size, r = (k === 0 && ro < 0.08) ? ro * 1.8 : ro; rad = Math.max(rad, r);
              const base = new THREE.Vector3(0, 0, 0), top = new THREE.Vector3(0, 0, len / 2).applyMatrix4(holder.matrix), bot = new THREE.Vector3(0, 0, -len / 2).applyMatrix4(holder.matrix);
              const farSign = top.distanceTo(base) >= bot.distanceTo(base) ? 1 : -1; // free end = the one far from the link frame
              holder.add(IND.housing([0, 0, -len / 2], [0, 0, len / 2], r, M, { flangeStart: k === 0, tool: tip && idx === prims.length - 1 && k !== 0 ? farSign : 0, hint: new THREE.Vector3(1, 0, 0) }));
            } else if (v.shape === 'box') holder.add(k === 0 ? IND.basePlate(...v.size, M) : IND.plainBox(v.size, M));
            else holder.add(IND.ball(v.size[0], M));
            part.add(holder);
          });
        }
        linkR[lk.id] = rad;
        ind(g, part);
      }
      // frame triad + label (overlays; the server's matrix, not computed here)
      const ax = new THREE.AxesHelper(k === a.links.length - 1 ? 0.25 : 0.16);
      ax.material.depthTest = false; ax.renderOrder = 4; ax.userData.overlay = 'frames';
      const lab = textSprite(lk.id, '#111', 0.3); lab.position.set(0.04, 0.04, 0.06); lab.userData.overlay = 'labels';
      g.add(ax, lab);
    });
    // tool-centre point
    const tcp = new THREE.Mesh(new THREE.SphereGeometry(0.03, 16, 12), new THREE.MeshBasicMaterial({ color: 0xf1c40f, depthTest: false }));
    tcp.renderOrder = 6; this.linkGroups[this.linkGroups.length - 1].add(tcp);

    // joint decorations live at the joint frame BEFORE the motion (parent side)
    a.joints.forEach((j) => {
      const g = new THREE.Group();
      g.matrixAutoUpdate = false; g.matrix.copy(m4(j.pre)); g.userData.joint = j.id;
      this.robotRoot.add(g); this.jointGroups.push(g);
      const col = JC[j.type] || '#7f8c8d';
      // axis_local comes from the model, so the hub lies exactly on the joint axis
      const local = new THREE.Vector3(...(j.axis_local || [0, 0, 1])).normalize();
      const q = new THREE.Quaternion().setFromUnitVectors(Z, local);
      { // industrial joint unit (visual layer only; axis and travel come from the model)
        const M = IND.makeMaterials(this.palette), r = Math.max(linkR[j.parent] || 0.05, linkR[j.child] || 0.05, 0.05);
        const hint = new THREE.Vector3(1, 0, 0);
        if (j.type === 'P') ind(g, IND.slideUnit([0, 0, 0], j.axis_local || [0, 0, 1], j.lower ?? -0.25, j.upper ?? 0.25, r, M, { hint }));
        else if (j.type !== 'F') ind(g, IND.jointDrum([0, 0, 0], j.axis_local || [0, 0, 1], r, r * 1.6, M, { hint }));
      }
      if (j.type === 'F') {
        both(g, (commercial) => { const m = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, 0.05), commercial ? pbr(0x55606b) : flat(col)); return m; });
      } else {
        both(g, (commercial) => {
          const grp = new THREE.Group(); grp.quaternion.copy(q);
          if (j.type === 'P') {
            const lo = j.lower ?? -0.25, hi = j.upper ?? 0.25;
            grp.add(cylinderBetween([0, 0, Math.min(lo, 0)], [0, 0, Math.max(hi, 0.05)], commercial ? 0.012 : 0.008,
              commercial ? pbr(0x2c3742, { metalness: 0.9 }) : flat(col)));
            const blk = new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.1, 0.06), commercial ? pbr(accent) : flat(col)); grp.add(blk);
          } else {
            const hub = new THREE.Mesh(new THREE.CylinderGeometry(commercial ? 0.075 : 0.06, commercial ? 0.075 : 0.06, commercial ? 0.14 : 0.1, 40), commercial ? pbr(accent) : flat(col));
            hub.rotation.x = Math.PI / 2; grp.add(hub);
            if (commercial) { const cap = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.045, 0.15, 32), pbr(0x2c3742, { metalness: 0.9 })); cap.rotation.x = Math.PI / 2; grp.add(cap); }
          }
          return grp;
        });
        const line = new THREE.Line(
          new THREE.BufferGeometry().setFromPoints([local.clone().multiplyScalar(-0.45), local.clone().multiplyScalar(0.45)]),
          new THREE.LineDashedMaterial({ color: new THREE.Color(col), dashSize: 0.05, gapSize: 0.03, depthTest: false }));
        line.computeLineDistances(); line.renderOrder = 3; line.userData.overlay = 'axes';
        const lab = textSprite(j.id, col, 0.26); lab.position.copy(local.clone().multiplyScalar(0.5)); lab.userData.overlay = 'axes';
        g.add(line, lab);
      }
    });
    this._applyVisibility();
    this.setPose(a);
  }

  /** Move frames to the poses the server computed. */
  setPose(a) {
    a.links.forEach((lk, k) => { this.linkGroups[k].matrix.copy(m4(lk.T)); });
    a.joints.forEach((j, i) => { this.jointGroups[i].matrix.copy(m4(j.pre)); });
    this.robotRoot.updateMatrixWorld(true);
    this.requestRender();
  }

  /** Pose from flat row-major arrays (links×16, joints×16) as sampled by the server. */
  setFlatPose(frames, pre) {
    this.linkGroups.forEach((g, k) => { g.matrix.set(...frames.slice(k * 16, k * 16 + 16)); });
    this.jointGroups.forEach((g, i) => { g.matrix.set(...pre.slice(i * 16, i * 16 + 16)); });
    this.robotRoot.updateMatrixWorld(true);
    this.requestRender();
  }

  addMark(p, label) {
    const m = new THREE.Mesh(new THREE.SphereGeometry(0.018, 14, 10), new THREE.MeshBasicMaterial({ color: 0x8e44ad, depthTest: false }));
    m.position.set(...p); m.renderOrder = 7;
    const t = textSprite(label || '', '#6c3483', 0.22); t.position.set(p[0], p[1], p[2] + 0.05);
    this.marks.add(m, t); this.requestRender();
  }
  clearMarks() { this.marks.clear(); this.requestRender(); }

  /** World positions [[x,y,z],...] of link frames (for tests). */
  worldMatrices() { return this.linkGroups.map((g) => g.matrixWorld.toArray()); }

  showCloud(points) {
    this.cloud.clear();
    if (!points || !points.length) { this.requestRender(); return; }
    const pos = new Float32Array(points.length * 3);
    points.forEach((p, i) => pos.set(p, i * 3));
    const geo = new THREE.BufferGeometry(); geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    this.cloud.add(new THREE.Points(geo, new THREE.PointsMaterial({ color: 0x2d6cdf, size: 0.012, transparent: true, opacity: 0.55, depthWrite: false })));
    this.requestRender();
  }
  snapshot() { this.renderer.render(this.scene, this.camera); return this.renderer.domElement.toDataURL('image/png'); }
}
