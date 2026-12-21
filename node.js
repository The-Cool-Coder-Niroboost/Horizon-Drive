// Shows a readable message on screen if anything goes wrong (instead of a silent black page)
function showError(msg) {
  const errmsg = document.getElementById('errmsg');
  const err = document.getElementById('err');
  if (errmsg) errmsg.textContent = msg;
  if (err) err.style.display = 'flex';
}
window.addEventListener('error', e => { if (!window.__ok) showError('Error: ' + (e.message || 'unknown')); });
window.addEventListener('unhandledrejection', e => showError('Error: ' + (e.reason && e.reason.message || e.reason)));
setTimeout(() => { if (!window.__ok) showError('The 3D libraries (Three.js / cannon-es) did not load. Check your internet connection and reload.'); }, 8000);

import * as THREE from 'three';
import * as CANNON from 'cannon-es';
window.__ok = true;

const $ = id => document.getElementById(id);
const CFG = { CHUNK: 120, SEGS: 36, RD: 2, ROAD: 12 };

/* ---------- deterministic noise ---------- */
const hash = (x, z) => { const n = Math.sin(x * 127.1 + z * 311.7) * 43758.5453123; return n - Math.floor(n); };
function noise(x, z) {
  const xi = Math.floor(x), zi = Math.floor(z), xf = x - xi, zf = z - zi;
  const u = xf * xf * (3 - 2 * xf), v = zf * zf * (3 - 2 * zf);
  const a = hash(xi, zi), b = hash(xi + 1, zi), c = hash(xi, zi + 1), d = hash(xi + 1, zi + 1);
  return a + (b - a) * u + (c - a) * v + (a - b - c + d) * u * v;
}
function fbm(x, z) {
  let v = 0, a = .5, f = 1;
  for (let i = 0; i < 3; i++) { v += a * noise(x * f, z * f); f *= 2.05; a *= .5; }
  return v;
}
function ridged(x, z) {
  return 1 - Math.abs(noise(x, z) * 2 - 1);
}

/* ---------- world: road + terrain ---------- */
const W = {
  rx: z => Math.sin(z * .004) * 80 + Math.sin(z * .0105 + 1.4) * 24 + Math.cos(z * .0018) * 55 - 55,
  ry: z => (Math.sin(z * .003) * 12 + Math.cos(z * .0072) * 3.8) * Math.min(1, Math.abs(z) / 140),
  dir(z) { return new THREE.Vector3(W.rx(z - 1) - W.rx(z), W.ry(z - 1) - W.ry(z), -1).normalize(); },
  h(x, z) {
    const rX = W.rx(z), rY = W.ry(z), d = Math.abs(x - rX);
    const base = fbm(x * .0055 + 31.4, z * .0055 - 17.2);
    const ridge = ridged(x * .011 - 9.2, z * .011 + 4.7) ** 2;
    const basin = Math.sin(x * .0028 + z * .0022) * 6;
    const distBoost = Math.max(0, d - 24);
    const nat = rY + (base - .44) * 26 + basin + Math.min(54, (distBoost * .22) * (base * 1.4 + ridge * 1.1));
    const flat = CFG.ROAD / 2 + 5, blend = 20;
    if (d <= flat) return rY;
    if (d < flat + blend) {
      const t = (d - flat) / blend, s = t * t * (3 - 2 * t);
      return rY + (nat - rY) * s;
    }
    return nat;
  }
};

/* ---------- chunks (terrain mesh + exact trimesh collider + complex trees + guardrails) ---------- */
class Chunks {
  constructor(scene, world) {
    this.scene = scene; this.world = world; this.map = new Map(); this.obstacles = [];
    this.groundMat = new CANNON.Material('ground');
    this.terrainMat = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: .9, flatShading: true });
    this.roadMat = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: .85 });
    this.trunkMat = new THREE.MeshStandardMaterial({ color: 0x5c4033, roughness: .92 });
    this.leafA = new THREE.MeshStandardMaterial({ color: 0x1b4332, roughness: .88, flatShading: true });
    this.leafB = new THREE.MeshStandardMaterial({ color: 0x2d6a4f, roughness: .88, flatShading: true });
    this.crownA = new THREE.MeshStandardMaterial({ color: 0x2d6a4f, roughness: .85, flatShading: true });
    this.crownB = new THREE.MeshStandardMaterial({ color: 0x40916c, roughness: .85, flatShading: true });
    this.crownWarm = new THREE.MeshStandardMaterial({ color: 0x52796f, roughness: .85, flatShading: true });
    this.bushMat = new THREE.MeshStandardMaterial({ color: 0x386641, roughness: .92, flatShading: true });
    this.rockMat = new THREE.MeshStandardMaterial({ color: 0x64748b, roughness: .9, flatShading: true });
    this.railMat = new THREE.MeshStandardMaterial({ color: 0xcbd5e1, metalness: .65, roughness: .35 });
    this.postMat = new THREE.MeshStandardMaterial({ color: 0x475569, metalness: .4, roughness: .6 });

    // Shared geometries so chunk disposal stays fast and leak-free
    this.trunkGeo = new THREE.CylinderGeometry(.18, .44, 3.0, 7);
    this.branchGeo = new THREE.CylinderGeometry(.06, .12, 1.5, 5);
    this.pineTierGeo = new THREE.ConeGeometry(2.1, 2.6, 7);
    this.crownGeo = new THREE.IcosahedronGeometry(1.55, 1);
    this.bushGeo = new THREE.DodecahedronGeometry(.85, 0);
    this.rockGeo = new THREE.DodecahedronGeometry(1.3, 1);
    this.postGeo = new THREE.BoxGeometry(.16, .92, .16);
    this.railGeo = new THREE.BoxGeometry(.12, .24, 5.2);
  }

  update(p, budget = 2) {
    const S = CFG.CHUNK, cx = Math.floor(p.x / S), cz = Math.floor(p.z / S), need = new Set(), missing = [];
    for (let dz = -CFG.RD; dz <= CFG.RD; dz++) for (let dx = -CFG.RD; dx <= CFG.RD; dx++) {
      const k = `${cx + dx},${cz + dz}`; need.add(k);
      if (!this.map.has(k)) missing.push({ k, x: cx + dx, z: cz + dz, d: dx * dx + dz * dz });
    }
    missing.sort((a, b) => a.d - b.d);
    for (let i = 0; i < Math.min(budget, missing.length); i++) this.create(missing[i].x, missing[i].z, missing[i].k);
    for (const [k, c] of this.map) if (!need.has(k)) this.destroy(k, c);
    return { cx, cz };
  }

  makeTree(seed, kind, sc) {
    const g = new THREE.Group();
    const trunk = new THREE.Mesh(this.trunkGeo, this.trunkMat);
    trunk.position.y = 1.5;
    trunk.castShadow = true;
    g.add(trunk);

    if (kind === 'pine') {
      const tiers = [
        { y: 2.8, r: 1.15, h: 1.1 },
        { y: 4.1, r: .92, h: 1.05 },
        { y: 5.3, r: .64, h: .95 },
        { y: 6.2, r: .38, h: .85 }
      ];
      tiers.forEach((t, idx) => {
        const m = new THREE.Mesh(this.pineTierGeo, idx % 2 ? this.leafB : this.leafA);
        m.position.y = t.y;
        m.scale.set(t.r, t.h, t.r);
        m.rotation.y = seed * 6.28 + idx * .7;
        m.castShadow = true;
        g.add(m);
      });
    } else {
      const mat = seed > .65 ? this.crownWarm : (seed > .35 ? this.crownB : this.crownA);
      const offsets = [
        [0, 3.55, 0, 1.18],
        [-.98, 3.05, .36, .8],
        [.92, 3.18, -.32, .84],
        [.12, 4.4, -.22, .74],
        [-.35, 3.65, -.75, .68]
      ];
      offsets.forEach(([x, y, z, r]) => {
        const c = new THREE.Mesh(this.crownGeo, mat);
        c.position.set(x, y, z);
        c.scale.set(r, r * .82, r);
        c.castShadow = true;
        g.add(c);
      });
      const br1 = new THREE.Mesh(this.branchGeo, this.trunkMat);
      br1.position.set(.38, 2.55, 0); br1.rotation.z = -.55; g.add(br1);
      const br2 = new THREE.Mesh(this.branchGeo, this.trunkMat);
      br2.position.set(-.34, 2.4, .22); br2.rotation.z = .5; br2.rotation.x = .3; g.add(br2);
    }

    g.scale.setScalar(sc);
    return g;
  }

  addGuardrails(group, z0, z1) {
    const step = 5, hw = CFG.ROAD / 2 + 1.05;
    for (let z = z0; z < z1; z += step) {
      const d = W.dir(z), l = Math.hypot(d.x, d.z) || 1;
      const nx = -d.z / l, nz = d.x / l;
      const y = W.ry(z), cx = W.rx(z);
      const yaw = Math.atan2(-d.x, -d.z);

      for (const side of [-1, 1]) {
        const px = cx + nx * hw * side;
        const pz = z + nz * hw * side;

        const post = new THREE.Mesh(this.postGeo, this.postMat);
        post.position.set(px, y + .42, pz);
        post.rotation.y = yaw;
        post.castShadow = true;
        group.add(post);

        const rail = new THREE.Mesh(this.railGeo, this.railMat);
        rail.position.set(px, y + .72, pz);
        rail.rotation.y = yaw;
        rail.castShadow = true;
        group.add(rail);
      }
    }
  }

  create(cx, cz, key) {
    const S = CFG.CHUNK, N = CFG.SEGS, sx = cx * S, sz = cz * S;
    const group = new THREE.Group(), bodies = [], obs = [], geos = [];
    const geo = new THREE.PlaneGeometry(S, S, N, N); geo.rotateX(-Math.PI / 2);
    const pa = geo.attributes.position, col = new Float32Array(pa.count * 3);
    const cG = new THREE.Color(0x3a7d44), cD = new THREE.Color(0x6b8e4e), cS = new THREE.Color(0x7c7465);
    const cR = new THREE.Color(0x64748b), cA = new THREE.Color(0xdbeafe), t = new THREE.Color();

    for (let i = 0; i < pa.count; i++) {
      const wx = sx + pa.getX(i) + S / 2, wz = sz + pa.getZ(i) + S / 2, wy = W.h(wx, wz);
      pa.setXYZ(i, wx, wy, wz);
      const d = Math.abs(wx - W.rx(wz)), n = hash(wx * .1, wz * .1);
      const slope = Math.abs(W.h(wx + 2, wz) - wy) + Math.abs(W.h(wx, wz + 2) - wy);
      if (d < 12) t.copy(cS);
      else if (wy > 34) t.copy(cR).lerp(cA, Math.min(1, (wy - 34) / 14));
      else if (slope > 1.8 || wy > 18) t.copy(cR).lerp(cD, slope > 2.4 ? .12 : .38);
      else t.copy(cG).lerp(cD, n * .65);
      col[i * 3] = t.r; col[i * 3 + 1] = t.g; col[i * 3 + 2] = t.b;
    }
    geo.setAttribute('color', new THREE.BufferAttribute(col, 3)); geo.computeVertexNormals();
    const mesh = new THREE.Mesh(geo, this.terrainMat); mesh.receiveShadow = true; group.add(mesh); geos.push(geo);

    const body = new CANNON.Body({ mass: 0, material: this.groundMat });
    body.addShape(new CANNON.Trimesh(Array.from(pa.array), Array.from(geo.index.array)));
    this.world.addBody(body); bodies.push(body);

    // road & guardrails (only if the road passes through this chunk)
    let hasRoad = false;
    for (let i = 0; i <= 20; i++) { const x = W.rx(sz + S * i / 20); if (x > sx - 12 && x < sx + S + 12) hasRoad = true; }
    if (hasRoad) {
      geos.push(this.road(group, sz, sz + S));
      this.addGuardrails(group, sz, sz + S);
    }

    // scenery: higher density with multi-part trees, rock clusters, and roadside bushes
    for (let i = 0; i < 22; i++) {
      const rx = hash(cx * 31 + i, cz * 17), rz = hash(cx * 13, cz * 43 + i), rt = hash(cx + i * 7, cz - i * 3);
      const wx = sx + rx * S, wz = sz + rz * S;
      if (Math.abs(wx - W.rx(wz)) < 15.5) continue;
      const wy = W.h(wx, wz);

      if (rt > .35) {
        const sc = .8 + hash(wx, wz) * .85;
        const kind = hash(wx * .3, wz * .3) > .45 ? 'pine' : 'broad';
        const g = this.makeTree(rt, kind, sc);
        g.position.set(wx, wy, wz);
        g.rotation.y = rx * Math.PI * 2;
        group.add(g);

        const r = .52 * sc, b = new CANNON.Body({ mass: 0 });
        b.addShape(new CANNON.Box(new CANNON.Vec3(r, 1.9 * sc, r)));
        b.position.set(wx, wy + 1.9 * sc, wz);
        this.world.addBody(b); bodies.push(b);
        const o = { x: wx, z: wz, r: r + .6 }; obs.push(o); this.obstacles.push(o);
      } else if (rt > .15) {
        // Rock cluster (2–3 boulders grouped together)
        const sc = .7 + hash(wz, wx) * 1.25;
        const cg = new THREE.Group();
        cg.position.set(wx, wy, wz);
        const main = new THREE.Mesh(this.rockGeo, this.rockMat);
        main.position.y = .45 * sc; main.rotation.set(rx * 3, rz * 3, 0); main.scale.set(sc * 1.25, sc * .85, sc); main.castShadow = true;
        cg.add(main);
        const sub = new THREE.Mesh(this.rockGeo, this.rockMat);
        sub.position.set(.95 * sc, .28 * sc, .55 * sc); sub.rotation.set(rz * 2, rx * 4, .4); sub.scale.setScalar(sc * .6); sub.castShadow = true;
        cg.add(sub);
        group.add(cg);

        const r = 1.05 * sc, b = new CANNON.Body({ mass: 0 });
        b.addShape(new CANNON.Sphere(r)); b.position.set(wx, wy + .5 * sc, wz);
        this.world.addBody(b); bodies.push(b);
        const o = { x: wx, z: wz, r: r + .5 }; obs.push(o); this.obstacles.push(o);
      } else {
        // Low bush (visual only, no collision body needed)
        const sc = .65 + hash(wx, wz) * .7;
        const bush = new THREE.Mesh(this.bushGeo, this.bushMat);
        bush.position.set(wx, wy + .35 * sc, wz);
        bush.scale.set(sc * 1.3, sc * .75, sc * 1.15);
        bush.rotation.y = rx * 6;
        bush.castShadow = true;
        group.add(bush);
      }
    }
    this.scene.add(group);
    this.map.set(key, { group, bodies, geos, obs });
  }

  // One watertight strip mesh: asphalt, edge lines and centre dashes are separate, NON-overlapping strips
  // that share exact vertex positions, wound counter-clockwise (facing up).
  road(group, z0, z1) {
    const N = 24, hw = CFG.ROAD / 2, ew = .22, cw = .13;   // N is even so dashes line up across chunk borders
    const offs = [-hw, -hw + ew, -cw, cw, hw - ew, hw];
    const asphalt = [.15, .17, .2], yellow = [.98, .75, .14], white = [.88, .9, .94];
    const rows = [], pos = [], col = [], idx = [];
    for (let i = 0; i <= N; i++) {
      const z = z0 + (z1 - z0) * i / N, d = W.dir(z), l = Math.hypot(d.x, d.z) || 1, nx = -d.z / l, nz = d.x / l, y = W.ry(z) + .05, cx = W.rx(z);
      rows.push(offs.map(o => [cx + nx * o, y, z + nz * o]));
    }
    for (let i = 0; i < N; i++) for (let k = 0; k < 5; k++) {
      const A = rows[i][k], B = rows[i][k + 1], C = rows[i + 1][k], D = rows[i + 1][k + 1];
      const c = (k === 0 || k === 4) ? white : (k === 2 && i % 2 === 0) ? yellow : asphalt, o = pos.length / 3;
      pos.push(...A, ...B, ...C, ...D); for (let q = 0; q < 4; q++) col.push(...c);
      idx.push(o, o + 2, o + 1, o + 1, o + 2, o + 3);
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
    g.setAttribute('color', new THREE.Float32BufferAttribute(col, 3));
    g.setIndex(idx); g.computeVertexNormals();
    const m = new THREE.Mesh(g, this.roadMat); m.receiveShadow = true; group.add(m);
    return g;
  }

  clear(x, z, r = .9) { for (const o of this.obstacles) if (Math.hypot(x - o.x, z - o.z) < o.r + r) return false; return true; }

  destroy(k, c) {
    this.scene.remove(c.group); c.geos.forEach(g => g.dispose());
    c.bodies.forEach(b => this.world.removeBody(b));
    const s = new Set(c.obs); this.obstacles = this.obstacles.filter(o => !s.has(o)); this.map.delete(k);
  }
}

/* ---------- vehicles ---------- */
let DIR = null; // which sign of engine force pushes a vehicle forward (found by experiment once)
const SPECS = [
  { id:'sport', name:'Sports Car', icon:'🏎️', mass:1400, half:[.95,.42,2.15], off:.22, tx:.88, fz:-1.36, rz:1.32, r:.4, wd:.28, force:8000, brake:140, steer:.52, max:195, rest:.36, trav:.3, slip:4.8, stab:0, pitch:1, camH:2.75, camD:6.8, hood:[0,1.08,-.35], seat:[-.36,.46,.08], lx:.66, ly:.22, lzf:-2.18, lzr:2.18 },
  { id:'pickup', name:'Pickup Truck', icon:'🛻', mass:2200, half:[1,.55,2.5], off:.35, tx:.95, fz:-1.7, rz:1.6, r:.5, wd:.36, force:11000, brake:200, steer:.45, max:140, rest:.5, trav:.4, slip:4.6, stab:0, pitch:.85, camH:3.4, camD:8.2, hood:[0,1.55,-.4], seat:[-.4,.95,-.5], lx:.75, ly:.5, lzf:-2.52, lzr:2.52 },
  { id:'bus', name:'City Bus', icon:'🚌', mass:9000, half:[1.3,1.2,5], off:.95, tx:1.1, fz:-3.4, rz:3.2, r:.6, wd:.4, force:32000, brake:700, steer:.36, max:105, rest:.5, trav:.4, slip:5, stab:0, pitch:.6, camH:5.2, camD:13, hood:[-.7,2.7,-3.6], seat:[-.7,1.45,-3.6], lx:.9, ly:.7, lzf:-5.02, lzr:5.02 },
  { id:'atv', name:'ATV', icon:'🛺', mass:420, half:[.55,.35,.95], off:.35, tx:.58, fz:-.8, rz:.75, r:.38, wd:.3, force:3400, brake:90, steer:.55, max:95, rest:.45, trav:.4, slip:4.2, stab:0, pitch:1.35, camH:2.4, camD:5, hood:[0,1.35,-.3], seat:[0,.75,.05], lx:.4, ly:.5, lzf:-1, lzr:.98 },
  { id:'bike', name:'Motorbike', icon:'🏍️', mass:260, half:[.18,.4,.95], off:.3, tx:.07, fz:-.85, rz:.8, r:.36, wd:.14, force:1700, brake:45, steer:.6, max:175, rest:.4, trav:.3, slip:5, stab:1500, pitch:1.8, camH:2.3, camD:4.6, hood:[0,1.4,-.2], seat:[0,.6,.15], lx:0, ly:.45, lzf:-1, lzr:1 }
];

class Vehicle {
  constructor(spec, scene, world, groundMat, onHit) {
    const s = this.spec = spec, [hx, hy, hz] = s.half;
    Object.assign(this, { world, max: s.max, pitch: s.pitch, camH: s.camH, camD: s.camD, half: s.half, hood: new THREE.Vector3(...s.hood), maxForce: s.force, maxBrake: s.brake, maxSteer: s.steer, stab: s.stab, steer: 0, spin: 0, dir: 1, _engSmooth: 0 });
    const mat = new CANNON.Material('chassis');
    this.body = new CANNON.Body({ mass: s.mass, material: mat, angularDamping: s.stab ? .6 : .45, linearDamping: .03 });
    this.body.addShape(new CANNON.Box(new CANNON.Vec3(hx, hy, hz)), new CANNON.Vec3(0, s.off, 0));
    const sy = s.off - hy + .15, sr = s.id === 'bus' ? .4 : .3; // spheres under the body so it can touch the ground if the suspension bottoms out
    [[-.85, -.8], [.85, -.8], [-.85, .8], [.85, .8]].forEach(([a, b]) => this.body.addShape(new CANNON.Sphere(sr), new CANNON.Vec3(hx * a, sy, hz * b)));
    world.addContactMaterial(new CANNON.ContactMaterial(mat, groundMat, { friction: .05, restitution: .05 }));
    this.body.addEventListener('collide', onHit);
    const conn = s.off - hy + .18; this.h0 = s.rest + s.r + .3 - conn;
    this.vehicle = new CANNON.RaycastVehicle({ chassisBody: this.body, indexRightAxis: 0, indexUpAxis: 1, indexForwardAxis: 2 });
    const wo = {
      radius: s.r, directionLocal: new CANNON.Vec3(0, -1, 0), suspensionStiffness: 42, suspensionRestLength: s.rest, frictionSlip: s.slip,
      dampingRelaxation: 2.8, dampingCompression: 4.6, maxSuspensionForce: s.mass * 110, rollInfluence: s.stab ? .02 : .06,
      axleLocal: new CANNON.Vec3(1, 0, 0), chassisConnectionPointLocal: new CANNON.Vec3(), maxSuspensionTravel: s.trav,
      customSlidingRotationalSpeed: -30, useCustomSlidingRotationalSpeed: true
    };
    // 0 front-left, 1 front-right, 2 rear-left, 3 rear-right (front is -Z)
    [[-s.tx, s.fz], [s.tx, s.fz], [-s.tx, s.rz], [s.tx, s.rz]].forEach(([x, z]) => { wo.chassisConnectionPointLocal.set(x, conn, z); this.vehicle.addWheel(wo); });
    // keeps the motorbike upright
    this._pre = () => { if (!this.stab) return; const u = new CANNON.Vec3(0, 1, 0); this.body.quaternion.vmult(u, u); this.body.torque.x -= u.z * this.stab; this.body.torque.z += u.x * this.stab; };

    this.group = new THREE.Group(); this.build(); scene.add(this.group);
    this.wheels = [];
    const tg = new THREE.CylinderGeometry(s.r, s.r, s.wd, 20); tg.rotateZ(Math.PI / 2);
    const rg = new THREE.CylinderGeometry(s.r * .6, s.r * .6, s.wd + .01, 10); rg.rotateZ(Math.PI / 2);
    const sg = new THREE.BoxGeometry(s.wd + .02, s.r * .9, .06);
    const tm = new THREE.MeshStandardMaterial({ color: 0x18181b, roughness: .85 }), rm = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, metalness: .7, roughness: .3 });
    for (let i = 0; i < 4; i++) {
      const g = new THREE.Group(), s2 = new THREE.Mesh(sg, tm); s2.rotation.x = Math.PI / 2;
      g.add(new THREE.Mesh(tg, tm), new THREE.Mesh(rg, rm), new THREE.Mesh(sg, tm), s2);
      g.children[0].castShadow = true; scene.add(g); this.wheels.push(g);
    }
    this.add();
    if (DIR === null) { this.calibrate(); DIR = this.dir; } else this.dir = DIR;
    this.reset(0);
  }

  add() {
    if (!this.world.bodies.includes(this.body)) this.world.addBody(this.body);
    this.vehicle.addToWorld(this.world);
    this.world.removeEventListener('preStep', this._pre);
    this.world.addEventListener('preStep', this._pre);
    this.group.visible = true;
    this.wheels.forEach(w => w.visible = true);
  }

  remove() {
    this.vehicle.removeFromWorld(this.world);
    this.world.removeEventListener('preStep', this._pre);
    this.group.visible = false;
    this.wheels.forEach(w => w.visible = false);
  }

  build() {
    const s = this.spec, g = this.group, M = (c, o = {}) => new THREE.MeshStandardMaterial({ color: c, roughness: .6, ...o });
    const A = (w, h, l, m, x, y, z) => { const b = new THREE.Mesh(new THREE.BoxGeometry(w, h, l), m); b.position.set(x, y, z); b.castShadow = true; g.add(b); return b; };
    const glass = M(0x0f172a, { metalness: .75, roughness: .12, transparent: true, opacity: .72 });
    const dark = M(0x1e293b, { roughness: .7 }), chrome = M(0xcbd5e1, { metalness: .85, roughness: .2 });
    this.tail = new THREE.MeshBasicMaterial({ color: 0x991b1b });
    const hl = new THREE.MeshBasicMaterial({ color: 0xfef08a });

    if (s.id === 'sport') {
      const p = M(0x0ea5e9, { metalness: .5, roughness: .25 });
      // Main body + sculpted hood
      A(1.94, .54, 4.36, p, 0, .16, 0);
      A(1.76, .14, 1.5, p, 0, .42, -1.25);
      // Cabin & roof
      A(1.56, .5, 2.05, glass, 0, .64, .18);
      A(1.48, .08, 1.45, p, 0, .91, .22);
      // Side mirrors
      A(.24, .1, .14, p, -.96, .56, -.58);
      A(.24, .1, .14, p, .96, .56, -.58);
      // Front splitter, rear diffuser & wing spoiler
      A(2.02, .12, .35, dark, 0, -.06, -2.18);
      A(2.02, .18, .3, dark, 0, -.04, 2.15);
      A(1.88, .07, .36, p, 0, .86, 1.98);
      A(.08, .38, .22, dark, -.68, .66, 1.96);
      A(.08, .38, .22, dark, .68, .66, 1.96);
      // Side skirts & dual exhaust tips
      A(.14, .16, 2.4, dark, -.96, -.02, 0);
      A(.14, .16, 2.4, dark, .96, -.02, 0);
      A(.16, .16, .2, chrome, -.42, -.02, 2.26);
      A(.16, .16, .2, chrome, .42, -.02, 2.26);
      // Hood vent & front grille
      A(.65, .04, .55, dark, 0, .5, -1.32);
      A(1.0, .18, .06, dark, 0, .12, -2.2);
    } else if (s.id === 'pickup') {
      const p = M(0xdc2626, { metalness: .4, roughness: .35 });
      A(2, .78, 5, p, 0, .15, 0);
      A(1.9, .74, 1.85, glass, 0, .94, -.58);
      A(1.82, .09, 1.62, p, 0, 1.35, -.58);
      // Bed floor & walls
      A(1.9, .1, 2.1, dark, 0, .58, 1.4);
      A(.12, .42, 2.1, p, -.94, .82, 1.4);
      A(.12, .42, 2.1, p, .94, .82, 1.4);
      A(1.9, .42, .12, p, 0, .82, 2.45);
      // Roll bar & cargo rack
      A(.08, .55, .08, chrome, -.78, 1.05, .48);
      A(.08, .55, .08, chrome, .78, 1.05, .48);
      A(1.64, .08, .08, chrome, 0, 1.3, .48);
      // Side mirrors & running boards
      A(.26, .16, .12, dark, -1.06, .88, -1.05);
      A(.26, .16, .12, dark, 1.06, .88, -1.05);
      A(.22, .1, 2.0, dark, -1.06, -.15, -.4);
      A(.22, .1, 2.0, dark, 1.06, -.15, -.4);
      // Heavy bumpers & chrome grille
      A(2.14, .3, .28, chrome, 0, -.08, -2.55);
      A(2.14, .3, .28, chrome, 0, -.08, 2.55);
      A(1.12, .38, .06, chrome, 0, .28, -2.52);
    } else if (s.id === 'bus') {
      const y = M(0xfacc15, { roughness: .38 });
      A(2.6, 2.2, 10, y, 0, .95, 0);
      A(2.64, .8, 8.8, glass, 0, 1.42, .2);
      A(2.66, .2, 10.02, dark, 0, .45, 0);
      A(2.2, 1.0, .06, glass, 0, 1.3, -5.02);
      A(2.4, .12, 9.6, M(0xe5e7eb), 0, 2.1, 0);
      // Roof AC units
      A(1.2, .24, 1.5, M(0xe2e8f0), 0, 2.22, -1.8);
      A(1.2, .24, 1.5, M(0xe2e8f0), 0, 2.22, 1.8);
      // Destination sign & side mirrors
      A(1.4, .24, .08, dark, 0, 1.92, -5.02);
      A(.24, .34, .14, dark, -1.42, 1.35, -4.45);
      A(.24, .34, .14, dark, 1.42, 1.35, -4.45);
      // Bumpers & front grille
      A(2.72, .32, .28, dark, 0, -.05, -5.06);
      A(2.72, .32, .28, dark, 0, -.05, 5.06);
      A(1.4, .28, .06, dark, 0, .4, -5.02);
    } else if (s.id === 'atv') {
      const p = M(0x16a34a, { roughness: .48 });
      A(1.0, .35, 1.72, p, 0, .3, 0);
      A(.52, .16, .82, dark, 0, .56, .2);
      A(.96, .07, .07, dark, 0, .86, -.55);
      A(.08, .5, .08, dark, 0, .6, -.55);
      // Fenders
      [-.62, .62].forEach(x => { A(.3, .12, .82, p, x, .36, -.8); A(.3, .12, .82, p, x, .36, .75); });
      // Front bumper & rear cargo rack
      A(.9, .14, .14, dark, 0, .38, -.98);
      A(.84, .05, .52, dark, 0, .52, .68);
      A(.14, .14, .45, chrome, .36, .34, .7);
    } else {
      const p = M(0x7c3aed, { metalness: .55, roughness: .28 });
      A(.16, .3, 1.42, p, 0, .35, 0);
      A(.32, .24, .54, M(0xef4444, { metalness: .5 }), 0, .64, -.25);
      A(.28, .12, .64, dark, 0, .56, .32);
      A(.76, .06, .06, dark, 0, .96, -.6);
      A(.07, .58, .07, dark, 0, .62, -.65);
      // Windshield visor & twin exhausts
      A(.28, .28, .05, glass, 0, .88, -.72);
      A(.08, .08, .72, chrome, .18, .25, .45);
      A(.08, .08, .72, chrome, -.18, .25, .45);
    }

    this.lights = [];
    (s.lx > 0 ? [-s.lx, s.lx] : [0]).forEach(x => {
      A(.34, .14, .08, hl, x, s.ly, s.lzf);
      A(.4, .14, .08, this.tail, x, s.ly, s.lzr);
      const sp = new THREE.SpotLight(0xfffbeb, 0, 60, Math.PI * .22, .45, 1.1);
      sp.position.set(x, s.ly + .15, s.lzf + .1); sp.target.position.set(x, -.5, -18);
      g.add(sp, sp.target); this.lights.push(sp);
    });
    this.driver = new THREE.Group(); this.driver.position.set(...s.seat);
    const t = new THREE.Mesh(new THREE.BoxGeometry(.34, .36, .22), M(0xf97316));
    const h = new THREE.Mesh(new THREE.BoxGeometry(.22, .22, .22), M(0xfde68a)); h.position.y = .3;
    this.driver.add(t, h); g.add(this.driver);
  }

  forward() { const f = new CANNON.Vec3(0, 0, -1); this.body.quaternion.vmult(f, f); return f; }

  // finds by experiment which engine-force sign drives forward, so it can never be backwards
  calibrate() {
    this.reset(0);
    for (let w = 0; w < 4; w++) { this.vehicle.setBrake(60, w); this.vehicle.applyEngineForce(0, w); }
    for (let i = 0; i < 40; i++) this.world.step(1 / 60);
    for (let w = 0; w < 4; w++) { this.vehicle.setBrake(0, w); this.vehicle.applyEngineForce(1500, w); }
    for (let i = 0; i < 40; i++) this.world.step(1 / 60);
    const v = this.body.velocity.dot(this.forward());
    this.dir = Math.abs(v) < .05 ? 1 : (v > 0 ? 1 : -1);
    for (let w = 0; w < 4; w++) this.vehicle.applyEngineForce(0, w);
  }

  reset(z = null) {
    const zz = z !== null ? z : this.body.position.z, d = W.dir(zz);
    this.body.velocity.set(0, 0, 0); this.body.angularVelocity.set(0, 0, 0);
    this.body.position.set(W.rx(zz), W.ry(zz) + this.h0, zz);
    this.body.quaternion.setFromEuler(0, Math.atan2(-d.x, -d.z), 0);
    this.steer = 0; this._engSmooth = 0;
  }

  place(p, yaw) {
    this.body.velocity.set(0, 0, 0); this.body.angularVelocity.set(0, 0, 0);
    this.body.position.set(p.x, Math.max(p.y + .4, W.h(p.x, p.z) + this.h0), p.z);
    this.body.quaternion.setFromEuler(0, yaw, 0);
    this.steer = 0; this._engSmooth = 0;
  }

  exitPos(chunks) {
    const p = this.body.position, q = new THREE.Quaternion(this.body.quaternion.x, this.body.quaternion.y, this.body.quaternion.z, this.body.quaternion.w), hx = this.half[0], hz = this.half[2];
    for (const [ox, oz] of [[-(hx + 1.1), 0], [hx + 1.1, 0], [-(hx + 1.4), -1.2], [hx + 1.4, -1.2], [0, hz + 1.2]]) {
      const o = new THREE.Vector3(ox, 0, oz).applyQuaternion(q), x = p.x + o.x, z = p.z + o.z;
      if (chunks.clear(x, z, .85)) return new THREE.Vector3(x, W.h(x, z), z);
    }
    return new THREE.Vector3(p.x - hx - 1.2, W.h(p.x - hx - 1.2, p.z), p.z);
  }

  update(dt, input, driving) {
    const vf = this.body.velocity.dot(this.forward()), kmh = Math.abs(vf) * 3.6, sp = this.spec;
    const speedRatio = Math.min(1, kmh / this.max);
    const curve = Math.max(.22, 1 - speedRatio * .78);
    let targetEng = 0, brake = 0, hand = false;

    if (driving) {
      const sf = Math.max(.32, 1 - kmh / (this.max * 1.1));
      this.steer += (((input.left - input.right) * this.maxSteer * sf) - this.steer) * Math.min(1, dt * 10); // + = left
      hand = input.brake;
      if (input.forward) {
        if (vf < -1.8) brake = this.maxBrake * .85;
        else targetEng = this.dir * this.maxForce * curve;
      } else if (input.backward) {
        if (vf > 1.8) brake = this.maxBrake * .85;
        else targetEng = -this.dir * this.maxForce * .65 * Math.max(.2, 1 - kmh / (this.max * .35));
      } else {
        brake = 4;
      }
    } else {
      this.steer += (0 - this.steer) * Math.min(1, dt * 8);
      brake = this.maxBrake * 1.2;
    }

    // Smooth engine force so low speeds and road seams never jerk
    this._engSmooth = (this._engSmooth ?? 0) + (targetEng - (this._engSmooth ?? 0)) * Math.min(1, dt * 12);
    const eng = this._engSmooth;

    this.tail.color.setHex(brake > 20 || (driving && input.backward && vf > .5) ? 0xff2a2a : 0x991b1b);
    this.vehicle.setSteeringValue(this.steer, 0); this.vehicle.setSteeringValue(this.steer, 1);
    const share = [.22, .22, .28, .28];
    for (let i = 0; i < 4; i++) {
      this.vehicle.applyEngineForce(eng * share[i], i);
      this.vehicle.setBrake(i > 1 && hand ? this.maxBrake * 1.5 : brake, i);
      if (i > 1) this.vehicle.wheelInfos[i].frictionSlip = hand ? sp.slip * .33 : sp.slip;
    }
    if (this.body.position.y < W.h(this.body.position.x, this.body.position.z) - 2) this.reset();

    const bp = this.body.position, bq = this.body.quaternion;
    this.group.position.set(bp.x, bp.y, bp.z); this.group.quaternion.set(bq.x, bq.y, bq.z, bq.w);
    this.spin -= vf * dt / sp.r;
    const sq = new THREE.Quaternion(), rq = new THREE.Quaternion();
    for (let i = 0; i < 4; i++) {
      this.vehicle.updateWheelTransform(i);
      const t = this.vehicle.wheelInfos[i].worldTransform, m = this.wheels[i];
      m.position.set(t.position.x, t.position.y, t.position.z); m.quaternion.copy(this.group.quaternion);
      if (i < 2) m.quaternion.multiply(sq.setFromAxisAngle(new THREE.Vector3(0, 1, 0), this.steer));
      m.quaternion.multiply(rq.setFromAxisAngle(new THREE.Vector3(1, 0, 0), this.spin));
    }
    const right = new CANNON.Vec3(1, 0, 0); this.body.quaternion.vmult(right, right);
    let gear = 'P'; if (driving) gear = vf > .7 ? String(Math.min(6, Math.floor(kmh / (this.max / 6.5)) + 1)) : vf < -.7 ? 'R' : 'N';
    return {
      kmh, gear, hand, lateral: Math.abs(this.body.velocity.dot(right)),
      onRoad: Math.abs(bp.x - W.rx(bp.z)) <= CFG.ROAD * .55,
      throttle: Math.min(1, Math.abs(eng) / this.maxForce + (kmh % 30) / 45)
    };
  }
}

/* ---------- walking character ---------- */
class Walker {
  constructor(scene, world, groundMat) {
    this.world = world; this.active = false; this.yaw = 0; this.cycle = 0; this.grounded = false;
    const mat = new CANNON.Material('char');
    this.body = new CANNON.Body({ mass: 75, material: mat, fixedRotation: true, linearDamping: .15 });
    this.body.addShape(new CANNON.Sphere(.36), new CANNON.Vec3(0, .36, 0));
    this.body.addShape(new CANNON.Sphere(.36), new CANNON.Vec3(0, 1.42, 0));
    world.addContactMaterial(new CANNON.ContactMaterial(mat, groundMat, { friction: 0, restitution: 0 }));
    this.mesh = new THREE.Group(); this.mesh.visible = false; scene.add(this.mesh);
    const M = c => new THREE.MeshStandardMaterial({ color: c, roughness: .7 });
    const jacket = M(0xf97316), pants = M(0x1e293b), skin = M(0xfde68a);
    const box = (w, h, l, m, x, y, z, parent) => { const b = new THREE.Mesh(new THREE.BoxGeometry(w, h, l), m); b.position.set(x, y, z); b.castShadow = true; parent.add(b); return b; };
    this.torso = box(.46, .58, .26, jacket, 0, 1.08, 0, this.mesh);
    box(.34, .42, .16, pants, 0, 1.12, .19, this.mesh);
    box(.28, .28, .28, skin, 0, 1.54, 0, this.mesh); box(.3, .1, .3, M(0x292524), 0, 1.68, 0, this.mesh);
    const limb = (x, y, w, h, m) => { const p = new THREE.Group(); p.position.set(x, y, 0); box(w, h, w, m, 0, -h / 2 + .04, 0, p); this.mesh.add(p); return p; };
    this.lArm = limb(-.31, 1.32, .14, .54, jacket); this.rArm = limb(.31, 1.32, .14, .54, jacket);
    this.lLeg = limb(-.13, .78, .17, .72, pants); this.rLeg = limb(.13, .78, .17, .72, pants);
  }
  spawn(pos, yaw = 0) {
    this.active = true; this.yaw = yaw;
    this.body.position.set(pos.x, Math.max(pos.y, W.h(pos.x, pos.z)) + .1, pos.z);
    this.body.velocity.set(0, 0, 0);
    if (!this.world.bodies.includes(this.body)) this.world.addBody(this.body);
    this.mesh.visible = true;
  }
  despawn() { this.active = false; this.mesh.visible = false; this.world.removeBody(this.body); }
  reset() { const z = this.body.position.z; this.spawn(new THREE.Vector3(W.rx(z), W.ry(z), z), this.yaw); }
  update(dt, input, camYaw) {
    const p = this.body.position, gy = W.h(p.x, p.z);
    this.grounded = p.y - gy <= .28 && this.body.velocity.y <= 1.5;
    if (p.y < gy) { p.y = gy + .05; if (this.body.velocity.y < 0) this.body.velocity.y = 0; this.grounded = true; }
    const fw = new THREE.Vector3(-Math.sin(camYaw), 0, -Math.cos(camYaw)), rt = new THREE.Vector3(Math.cos(camYaw), 0, -Math.sin(camYaw));
    const wish = new THREE.Vector3().addScaledVector(fw, input.forward - input.backward).addScaledVector(rt, input.right - input.left);
    const moving = wish.lengthSq() > .001; if (moving) wish.normalize();
    const speed = moving ? (input.sprint ? 11.2 : 6.2) : 0, k = Math.min(1, dt * (this.grounded ? 18 : 6));
    this.body.velocity.x += (wish.x * speed - this.body.velocity.x) * k;
    this.body.velocity.z += (wish.z * speed - this.body.velocity.z) * k;
    if (input.jump && this.grounded) { this.body.velocity.y = 8.4; this.grounded = false; }
    if (moving) {
      let d = Math.atan2(-wish.x, -wish.z) - this.yaw;
      while (d < -Math.PI) d += Math.PI * 2; while (d > Math.PI) d -= Math.PI * 2;
      this.yaw += d * Math.min(1, dt * 12);
    }
    const hs = Math.hypot(this.body.velocity.x, this.body.velocity.z), L = THREE.MathUtils.lerp, t = Math.min(1, dt * 10);
    if (!this.grounded) { this.lLeg.rotation.x = L(this.lLeg.rotation.x, .45, t); this.rLeg.rotation.x = L(this.rLeg.rotation.x, -.35, t); this.lArm.rotation.x = L(this.lArm.rotation.x, -.6, t); this.rArm.rotation.x = L(this.rArm.rotation.x, -.6, t); }
    else if (hs > .35) {
      this.cycle += dt * (input.sprint ? 13.5 : 9.5);
      const s = Math.sin(this.cycle) * (input.sprint ? .85 : .55);
      this.lLeg.rotation.x = s; this.rLeg.rotation.x = -s; this.lArm.rotation.x = -s * .85; this.rArm.rotation.x = s * .85;
    } else { [this.lLeg, this.rLeg, this.lArm, this.rArm].forEach(l => l.rotation.x = L(l.rotation.x, 0, t)); }
    this.mesh.position.set(p.x, p.y, p.z); this.mesh.rotation.y = this.yaw;
    return { kmh: hs * 3.6, moving: hs > .5 && this.grounded, stance: !this.grounded ? 'AIR' : input.sprint && moving ? 'RUN' : moving ? 'WLK' : 'IDL', onRoad: Math.abs(p.x - W.rx(p.z)) <= CFG.ROAD * .55, load: hs / 11.2 };
  }
}

/* ---------- camera ---------- */
class Cam {
  constructor(cam, el) {
    this.cam = cam; this.dMode = 0; this.wMode = 0; this.pos = new THREE.Vector3(0, 5, 10); this.look = new THREE.Vector3();
    this.yaw = 0; this.pitch = .28; this.drag = false; this.prev = { x: 0, y: 0 };
    el.addEventListener('pointerdown', e => { this.drag = true; this.prev = { x: e.clientX, y: e.clientY }; el.focus(); });
    window.addEventListener('pointerup', () => this.drag = false);
    window.addEventListener('pointermove', e => {
      if (!this.drag) return;
      this.yaw -= (e.clientX - this.prev.x) * .0075;
      this.pitch = THREE.MathUtils.clamp(this.pitch + (e.clientY - this.prev.y) * .006, .06, 1.25);
      this.prev = { x: e.clientX, y: e.clientY };
    });
  }
  label(driving) { return driving ? ['Chase Cam', 'Hood Cam'][this.dMode] : ['Follow Cam', 'Close Cam'][this.wMode]; }
  cycle(driving) { if (driving) this.dMode = (this.dMode + 1) % 2; else this.wMode = (this.wMode + 1) % 2; return this.label(driving); }
  fov(target, dt) { if (Math.abs(this.cam.fov - target) > .05) { this.cam.fov += (target - this.cam.fov) * Math.min(1, dt * 5); this.cam.updateProjectionMatrix(); } }
  driving(dt, v, kmh) {
    const car = v.group, p = car.position, q = car.quaternion;
    if (this.dMode === 0) {
      const tp = new THREE.Vector3(0, v.camH, v.camD + Math.min(1.6, kmh * .01)).applyQuaternion(q).add(p);
      tp.y = Math.max(tp.y, W.h(tp.x, tp.z) + 1.1);
      const tl = new THREE.Vector3(0, 1.15, -8).applyQuaternion(q).add(p);
      this.pos.lerp(tp, 1 - Math.exp(-dt * 9)); this.look.lerp(tl, 1 - Math.exp(-dt * 15));
      this.cam.position.copy(this.pos); this.cam.lookAt(this.look);
    } else {
      this.cam.position.copy(p).add(v.hood.clone().applyQuaternion(q));
      this.cam.lookAt(p.clone().add(new THREE.Vector3(0, v.hood.y - .1, -14).applyQuaternion(q)));
    }
    this.fov(60 + Math.min(14, kmh * .085), dt);
  }
  walking(dt, mesh) {
    const p = mesh.position, d = this.wMode === 0 ? 5.2 : 2.8, ho = this.wMode === 0 ? 1.55 : 1.45;
    const tp = new THREE.Vector3(p.x + Math.sin(this.yaw) * Math.cos(this.pitch) * d, p.y + Math.sin(this.pitch) * d + ho, p.z + Math.cos(this.yaw) * Math.cos(this.pitch) * d);
    tp.y = Math.max(tp.y, W.h(tp.x, tp.z) + .65);
    this.pos.lerp(tp, 1 - Math.exp(-dt * 14)); this.look.lerp(new THREE.Vector3(p.x, p.y + 1.35, p.z), 1 - Math.exp(-dt * 18));
    this.cam.position.copy(this.pos); this.cam.lookAt(this.look); this.fov(60, dt);
  }
}

/* ---------- weather / time of day ---------- */
class Env {
  constructor(scene, sun, hemi) {
    this.scene = scene; this.sun = sun; this.hemi = hemi; this.i = 0;
    this.presets = [
      { n: 'Clear Day', sky: 0x7dd3fc, fog: 0xbae6fd, fd: .0042, sc: 0xfff7ed, si: 2.1, hs: 0xe0f2fe, hg: 0x3f6212, hi: .85, hl: 0 },
      { n: 'Golden Sunset', sky: 0xfb923c, fog: 0xfdba74, fd: .005, sc: 0xffedd5, si: 1.85, hs: 0xfed7aa, hg: 0x431407, hi: .75, hl: 1.5 },
      { n: 'Foggy Morning', sky: 0x94a3b8, fog: 0xcbd5e1, fd: .008, sc: 0xf1f5f9, si: 1.1, hs: 0xe2e8f0, hg: 0x334155, hi: .95, hl: 1.2 },
      { n: 'Starry Night', sky: 0x090d16, fog: 0x0f172a, fd: .0055, sc: 0x93c5fd, si: .45, hs: 0x1e293b, hg: 0x020617, hi: .55, hl: 4.8 }
    ];
  }
  apply(car) {
    const p = this.presets[this.i];
    this.scene.background = new THREE.Color(p.sky); this.scene.fog = new THREE.FogExp2(p.fog, p.fd);
    this.sun.color.setHex(p.sc); this.sun.intensity = p.si; this.hemi.color.setHex(p.hs); this.hemi.groundColor.setHex(p.hg); this.hemi.intensity = p.hi;
    if (car) car.lights.forEach(l => l.intensity = p.hl);
    return p.n;
  }
  next(car) { this.i = (this.i + 1) % this.presets.length; return this.apply(car); }
}

/* ---------- sound (all generated in the browser, no files needed) ---------- */
class Sound {
  constructor() { this.ctx = null; this.on = true; this.lastCrash = 0; }
  init() {
    if (this.ctx) { if (this.ctx.state === 'suspended') this.ctx.resume(); return; }
    const AC = window.AudioContext || window.webkitAudioContext; if (!AC) return;
    const c = this.ctx = new AC();
    this.master = c.createGain(); this.master.gain.value = this.on ? .7 : 0; this.master.connect(c.destination);
    const buf = c.createBuffer(1, c.sampleRate * 2, c.sampleRate), d = buf.getChannelData(0);
    for (let i = 0; i < d.length; i++) d[i] = Math.random() * 2 - 1;
    this.noise = buf;
    this.engGain = c.createGain(); this.engGain.gain.value = 0;
    this.lp = c.createBiquadFilter(); this.lp.type = 'lowpass'; this.lp.frequency.value = 400;
    this.o1 = c.createOscillator(); this.o1.type = 'sawtooth';
    this.o2 = c.createOscillator(); this.o2.type = 'square';
    const g2 = c.createGain(); g2.gain.value = .35;
    this.o1.connect(this.lp); this.o2.connect(g2); g2.connect(this.lp); this.lp.connect(this.engGain); this.engGain.connect(this.master);
    this.o1.start(); this.o2.start();
    this.wind = this.loop('bandpass', 700, .6); this.tire = this.loop('bandpass', 1400, 2); this.road = this.loop('lowpass', 260, .7);
  }
  loop(type, freq, q) {
    const c = this.ctx, s = c.createBufferSource(), f = c.createBiquadFilter(), g = c.createGain();
    s.buffer = this.noise; s.loop = true; f.type = type; f.frequency.value = freq; f.Q.value = q; g.gain.value = 0;
    s.connect(f); f.connect(g); g.connect(this.master); s.start(); return g;
  }
  set(param, v, t = .08) { param.setTargetAtTime(v, this.ctx.currentTime, t); }
  update(s) {
    if (!this.ctx) return;
    const c = this.ctx;
    if (s.driving) {
      const gearIdx = Math.min(5, Math.floor(s.kmh / 32)), within = Math.min(1, (s.kmh - gearIdx * 32) / 32);
      const rpm = s.kmh < 1 ? 0 : within * .85 + .1;
      const base = (38 + rpm * 85 + s.throttle * 16) * (s.pitch || 1);
      this.o1.frequency.setTargetAtTime(base, c.currentTime, .05); this.o2.frequency.setTargetAtTime(base * 2, c.currentTime, .05);
      this.set(this.lp.frequency, 350 + rpm * 900 + s.throttle * 500); this.set(this.engGain.gain, .1 + s.throttle * .11);
    } else this.set(this.engGain.gain, 0, .15);
    this.set(this.wind.gain, Math.min(.28, s.kmh / 220));
    const slide = s.driving ? Math.min(1, Math.max(0, (s.lateral - 2.5) / 7) + (s.hand && s.kmh > 15 ? .6 : 0)) : 0;
    this.set(this.tire.gain, slide * .12);
    this.set(this.road.gain, s.driving ? Math.min(.2, s.kmh / 260) * (s.onRoad ? .6 : 1.2) : 0);
  }
  burst(freq, dur, vol, type = 'lowpass') {
    if (!this.ctx) return; const c = this.ctx, s = c.createBufferSource(), f = c.createBiquadFilter(), g = c.createGain();
    s.buffer = this.noise; f.type = type; f.frequency.value = freq; g.gain.setValueAtTime(vol, c.currentTime); g.gain.exponentialRampToValueAtTime(.001, c.currentTime + dur);
    s.connect(f); f.connect(g); g.connect(this.master); s.start(c.currentTime, Math.random()); s.stop(c.currentTime + dur);
  }
  tone(f0, f1, dur, vol, type = 'sine') {
    if (!this.ctx) return; const c = this.ctx, o = c.createOscillator(), g = c.createGain();
    o.type = type; o.frequency.setValueAtTime(f0, c.currentTime); o.frequency.exponentialRampToValueAtTime(f1, c.currentTime + dur);
    g.gain.setValueAtTime(vol, c.currentTime); g.gain.exponentialRampToValueAtTime(.001, c.currentTime + dur);
    o.connect(g); g.connect(this.master); o.start(); o.stop(c.currentTime + dur);
  }
  step(road) { this.burst(road ? 1800 : 700, .07, road ? .22 : .3); }
  door() { this.tone(180, 70, .14, .4, 'square'); this.burst(900, .1, .25); }
  crash(v) { const n = performance.now(); if (n - this.lastCrash < 250) return; this.lastCrash = n; const k = Math.min(1, v / 14); this.burst(500, .35, .3 + k * .5); this.tone(110, 40, .3, .3 * k + .1); }
  horn() { this.tone(370, 368, .35, .18, 'square'); this.tone(466, 464, .35, .15, 'square'); }
  jump() { this.burst(600, .06, .2); }
  toggle() { this.on = !this.on; if (this.ctx) this.set(this.master.gain, this.on ? .7 : 0, .03); return this.on; }
}

/* ---------- start the game ---------- */
function start() {
  const canvas = $('c');
  let renderer;
  try { renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance', logarithmicDepthBuffer: true }); }
  catch (e) { showError('Your browser could not start WebGL (3D graphics). Try Chrome, Edge or Firefox with hardware acceleration on.'); return; }
  renderer.setSize(innerWidth, innerHeight); renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping; renderer.toneMappingExposure = 1.05;

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(60, innerWidth / innerHeight, .25, 480);
  const hemi = new THREE.HemisphereLight(0xe0f2fe, 0x3f6212, .85); scene.add(hemi);
  const sun = new THREE.DirectionalLight(0xfff7ed, 2.1); sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048); Object.assign(sun.shadow.camera, { near: 10, far: 220, left: -65, right: 65, top: 65, bottom: -65 }); sun.shadow.bias = -.0004; sun.shadow.normalBias = .04;
  scene.add(sun, sun.target);
  const LN = new THREE.Vector3(45, 65, 35).normalize(), LR = new THREE.Vector3(0, 1, 0).cross(LN).normalize(), LU = LN.clone().cross(LR), TEXEL = 130 / 2048, snap = new THREE.Vector3();

  const world = new CANNON.World(); world.gravity.set(0, -20, 0); world.broadphase = new CANNON.SAPBroadphase(world); world.allowSleep = false;
  const chunks = new Chunks(scene, world); chunks.update(new THREE.Vector3(0, 0, 0), Infinity);
  const sound = new Sound(); const tut = { on: false, i: 0, ev: {}, st: {}, done: 0 }; let car = null; const vehicles = [];
  const onHit = e => { const v = Math.abs(e.contact.getImpactVelocityAlongNormal()); if (v > 3) sound.crash(v); };
  const makeVehicle = i => vehicles[i] || (vehicles[i] = new Vehicle(SPECS[i], scene, world, chunks.groundMat, onHit));
  car = makeVehicle(0);
  const walker = new Walker(scene, world, chunks.groundMat);
  const cam = new Cam(camera, canvas);
  const env = new Env(scene, sun, hemi); env.apply(car);

  let mode = 'DRIVING';
  const input = { forward: 0, backward: 0, left: 0, right: 0, brake: false, jump: false, sprint: false };
  const keys = {}, touch = {};
  const sync = () => {
    const k = c => keys[c] || false;
    input.forward = (k('KeyW') || k('ArrowUp') || touch.forward) ? 1 : 0;
    input.backward = (k('KeyS') || k('ArrowDown') || touch.backward) ? 1 : 0;
    input.left = (k('KeyA') || k('ArrowLeft') || touch.left) ? 1 : 0;
    input.right = (k('KeyD') || k('ArrowRight') || touch.right) ? 1 : 0;
    input.brake = input.jump = k('Space'); input.sprint = k('ShiftLeft') || k('ShiftRight');
  };

  let tt; const toast = m => { $('toastText').textContent = m; $('toast').style.opacity = 1; clearTimeout(tt); tt = setTimeout(() => $('toast').style.opacity = 0, 2200); };
  const refreshUI = () => {
    const d = mode === 'DRIVING';
    $('mode').textContent = mode + ' · ' + car.spec.name; $('mode').style.color = d ? '#38bdf8' : '#fbbf24';
    $('bEnter').textContent = d ? 'Exit Car [F]' : 'Enter Car [F]';
    $('helpDrive').style.display = d ? '' : 'none'; $('helpWalk').style.display = d ? 'none' : '';
    $('bCam').textContent = cam.label(d) + ' [C]';
  };

  function toggleVehicle() {
    sound.init();
    if (mode === 'DRIVING') {
      const pos = car.exitPos(chunks), e = new THREE.Euler().setFromQuaternion(car.group.quaternion, 'YXZ');
      mode = 'WALKING'; car.driver.visible = false; walker.spawn(pos, e.y); cam.yaw = e.y; cam.pitch = .26;
      tut.ev.exit = 1; sound.door(); toast('Exited vehicle: walking mode');
    } else {
      const a = walker.body.position, b = car.body.position;
      if (Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z) <= 4.5) { mode = 'DRIVING'; walker.despawn(); car.driver.visible = true; tut.ev.enter = 1; sound.door(); toast('Entered vehicle: driving mode'); }
      else toast('Move closer to the car to enter');
    }
    refreshUI();
  }
  const camSwitch = () => { tut.ev.cam = 1; toast('Camera: ' + cam.cycle(mode === 'DRIVING')); refreshUI(); };
  const weather = () => { tut.ev.weather = 1; const n = env.next(car); $('bWeather').textContent = n + ' [T]'; toast('Environment: ' + n); };
  const recover = () => { tut.ev.recover = 1; if (mode === 'DRIVING') { car.reset(); toast('Car recovered onto road'); } else { walker.reset(); toast('Player recovered onto road'); } };
  const mute = () => { sound.init(); const on = sound.toggle(); $('bSound').textContent = 'Sound: ' + (on ? 'On' : 'Off') + ' [M]'; };

  const ring = v => $('ring').style.setProperty('--p', Math.round(Math.min(1, v) * 100) + '%');
  const garage = $('garage');
  SPECS.forEach((sp, i) => { const b = document.createElement('button'); b.className = 'gc'; b.innerHTML = `<span class="ic">${sp.icon}</span><b>${sp.name}</b><small>${sp.max} km/h · key ${i + 1}</small>`; b.onclick = () => swapVehicle(i); garage.appendChild(b); });
  const markGarage = () => [...garage.children].forEach((b, i) => b.classList.toggle('on', vehicles[i] === car));
  function swapVehicle(i) {
    if (vehicles[i] === car) { garage.classList.remove('open'); return; }
    const p = car.body.position;
    const pos = { x: p.x, y: p.y, z: p.z };
    const yaw = new THREE.Euler().setFromQuaternion(car.group.quaternion, 'YXZ').y;
    const existed = Boolean(vehicles[i]);
    car.remove();
    car = makeVehicle(i);
    if (existed) car.add();
    car.place(pos, yaw);
    car.driver.visible = mode === 'DRIVING';
    env.apply(car);
    garage.classList.remove('open');
    markGarage();
    refreshUI();
    sound.init();
    sound.door();
    tut.ev.garage = 1;
    toast('Switched to ' + car.spec.name);
  }
  $('bGarage').onclick = () => garage.classList.toggle('open');
  $('go').onclick = () => { $('start').style.display = 'none'; sound.init(); canvas.focus(); };
  const mc = $('map').getContext('2d'); let mf = 0;
  function drawMap(ap, driving) {
    if (++mf % 3) return;
    const yaw = driving ? new THREE.Euler().setFromQuaternion(car.group.quaternion, 'YXZ').y : cam.yaw, sn = Math.sin(yaw), cs = Math.cos(yaw), cx = 66, cy = 78;
    const P = (x, z) => { const dx = x - ap.x, dz = z - ap.z; return [cx + (dx * cs - dz * sn) * .45, cy + (dx * sn + dz * cs) * .45]; };
    mc.clearRect(0, 0, 132, 132); mc.lineCap = mc.lineJoin = 'round'; mc.beginPath();
    for (let z = ap.z - 150; z <= ap.z + 150; z += 10) { const [x, y] = P(W.rx(z), z); z === ap.z - 150 ? mc.moveTo(x, y) : mc.lineTo(x, y); }
    mc.strokeStyle = '#64748b'; mc.lineWidth = 6; mc.stroke(); mc.strokeStyle = '#fbbf24'; mc.lineWidth = 1; mc.stroke();
    if (!driving) { const b = car.body.position, [x, y] = P(b.x, b.z); mc.fillStyle = '#34d399'; mc.fillRect(x - 3, y - 3, 6, 6); }
    mc.fillStyle = '#38bdf8'; mc.beginPath(); mc.moveTo(cx, cy - 8); mc.lineTo(cx - 5, cy + 6); mc.lineTo(cx + 5, cy + 6); mc.closePath(); mc.fill();
  }

  /* ----- interactive tutorial: every step watches what the player actually does ----- */
  const STEPS = [
    { t: 'Accelerate', d: 'Hold the gas pedal to build speed. Reach 30 km/h. Watch the speedometer ring fill up.', k: [['KeyW,ArrowUp', 'W / ↑']], p: c => c.driving ? c.kmh / 30 : 0 },
    { t: 'Steer', d: 'While moving, steer left and then right. The faster you go, the less the wheels turn, so ease off the gas in corners.', k: [['KeyA,ArrowLeft', 'A / ←'], ['KeyD,ArrowRight', 'D / →']], p: c => { if (c.driving && c.kmh > 8) { if (c.input.left) c.st.l = 1; if (c.input.right) c.st.r = 1; } return ((c.st.l || 0) + (c.st.r || 0)) / 2; } },
    { t: 'Brake to a stop', d: 'Get above 25 km/h, then press the brake pedal and come to a complete stop. Keep it pressed.', k: [['KeyS,ArrowDown', 'S / ↓']], p: c => { c.st.pk = Math.max(c.st.pk || 0, c.kmh); return c.st.pk < 25 ? c.st.pk / 50 : (c.kmh < 3 ? 1 : .5 + .45 * (1 - c.kmh / c.st.pk)); } },
    { t: 'Reverse', d: 'When stopped, hold the brake pedal again and the vehicle backs up. The gear display shows R.', k: [['KeyS,ArrowDown', 'S / ↓']], p: c => c.driving && c.gear === 'R' ? Math.min(1, c.kmh / 8) : 0 },
    { t: 'Handbrake drift', d: 'Drive above 25 km/h, steer, and hold Space. The rear wheels lose grip so the vehicle slides.', k: [['Space', 'Space']], p: c => c.driving && c.kmh > 25 ? (c.input.brake ? 1 : .5) : (c.driving ? c.kmh / 50 : 0) },
    { t: 'Change the camera', d: 'Switch between chase and hood views. When walking, drag the mouse to look around.', k: [['KeyC', 'C']], p: c => c.ev.cam ? 1 : 0 },
    { t: 'Open the garage', d: 'You have 5 vehicles: car, pickup, bus, ATV and motorbike. Press G, pick a different one, or press a number key 1-5.', k: [['KeyG', 'G'], ['Digit1,Digit2,Digit3,Digit4,Digit5', '1-5']], p: c => c.ev.garage ? 1 : 0 },
    { t: 'Weather and time', d: 'Cycle through day, sunset, fog and night. Headlights switch on automatically.', k: [['KeyT', 'T']], p: c => c.ev.weather ? 1 : 0 },
    { t: 'Get out, then back in', d: 'Press F to step out and walk around (WASD, Shift to sprint, Space to jump). Walk back to the vehicle and press F again.', k: [['KeyF,KeyE', 'F']], p: c => c.ev.enter && c.ev.exit ? 1 : c.ev.exit ? .5 : 0 },
    { t: 'Recover', d: 'Stuck or flipped? Press R to put the vehicle back on the road. Press H to use the horn.', k: [['KeyR', 'R'], ['KeyH', 'H']], p: c => c.ev.recover ? 1 : 0 }
  ];
  function capSet(code, down) { document.querySelectorAll('kbd[data-c]').forEach(k => { if (k.dataset.c.split(',').includes(code)) k.classList.toggle('down', down); }); }
  function tutShow(i) {
    tut.i = i; tut.st = {}; tut.ev = {}; tut.done = 0; const st = STEPS[i];
    $('tutStep').textContent = `STEP ${i + 1} OF ${STEPS.length}`; $('tutTitle').textContent = st.t; $('tutText').textContent = st.d;
    $('tutKeys').innerHTML = st.k.map(([c, l]) => `<kbd data-c="${c}">${l}</kbd>`).join('');
    $('tutDots').innerHTML = STEPS.map((_, j) => `<s class="${j < i ? 'd' : j === i ? 'c' : ''}"></s>`).join('');
    $('tutFill').style.width = '0%'; $('tut').classList.remove('ok'); for (const c in keys) if (keys[c]) capSet(c, true);
  }
  function tutStart() { tut.on = true; $('tut').classList.add('on'); tutShow(0); if (mode === 'WALKING') toast('Walk back to the vehicle and press F to start'); }
  function tutEnd(done) { tut.on = false; $('tut').classList.remove('on'); try { localStorage.setItem('hd_tut', '1'); } catch (e) { } toast(done ? 'Tutorial complete! Enjoy free roam' : 'Tutorial skipped. Reopen it any time from the top bar'); }
  function tutUpdate(kmh, driving, gear) {
    if (!tut.on) return;
    if (tut.done) { if (performance.now() - tut.done > 900) { tut.i + 1 < STEPS.length ? tutShow(tut.i + 1) : tutEnd(true); } return; }
    const st = STEPS[tut.i], pr = Math.max(0, Math.min(1, st.p({ kmh, driving, gear, input, st: tut.st, ev: tut.ev })));
    $('tutFill').style.width = Math.round(pr * 100) + '%';
    if (pr >= 1) { tut.done = performance.now(); $('tut').classList.add('ok'); $('tutTitle').textContent = '✓ ' + st.t; sound.tone(660, 990, .18, .2); }
  }
  $('goTut').onclick = () => { $('start').style.display = 'none'; sound.init(); canvas.focus(); tutStart(); };
  $('bTut').onclick = tutStart; $('tutSkip').onclick = () => tutEnd(false);
  $('bHelp').onclick = () => { const h = $('bl'); h.style.display = getComputedStyle(h).display === 'none' ? 'block' : 'none'; };
  try { if (localStorage.getItem('hd_tut')) $('goTut').textContent = '🎓 Replay driving tutorial'; } catch (e) { }
  $('bEnter').onclick = toggleVehicle; $('bCam').onclick = camSwitch; $('bWeather').onclick = weather; $('bReset').onclick = recover; $('bSound').onclick = mute;
  $('tAct').onclick = toggleVehicle;

  addEventListener('keydown', e => {
    sound.init();
    if (['Space', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'].includes(e.code)) e.preventDefault();
    if (e.repeat) return;
    keys[e.code] = true; sync(); capSet(e.code, true);
    if (e.code === 'KeyF' || e.code === 'KeyE') toggleVehicle();
    if (e.code === 'KeyC') camSwitch(); if (e.code === 'KeyT') weather(); if (e.code === 'KeyR') recover(); if (e.code === 'KeyM') mute();
    if (e.code === 'KeyH' && mode === 'DRIVING') sound.horn();
    if (e.code === 'KeyG') $('garage').classList.toggle('open');
    if (/^Digit[1-9]$/.test(e.code) && +e.code[5] <= SPECS.length) swapVehicle(+e.code[5] - 1);
    if (e.code === 'Space' && mode === 'WALKING' && walker.grounded) sound.jump();
  });
  addEventListener('keyup', e => { keys[e.code] = false; sync(); capSet(e.code, false); });
  addEventListener('blur', () => { for (const k in keys) keys[k] = false; sync(); });
  addEventListener('pointerdown', () => { sound.init(); canvas.focus(); });
  addEventListener('touchstart', () => sound.init(), { passive: true });

  const bindTouch = (id, prop) => {
    const el = $(id), on = e => { e.preventDefault(); touch[prop] = 1; sync(); }, off = e => { e.preventDefault(); touch[prop] = 0; sync(); };
    el.addEventListener('touchstart', on, { passive: false }); el.addEventListener('touchend', off); el.addEventListener('touchcancel', off);
    el.addEventListener('mousedown', on); el.addEventListener('mouseup', off); el.addEventListener('mouseleave', off);
  };
  bindTouch('tLeft', 'left'); bindTouch('tRight', 'right'); bindTouch('tGas', 'forward'); bindTouch('tRev', 'backward');

  addEventListener('resize', () => { camera.aspect = innerWidth / innerHeight; camera.updateProjectionMatrix(); renderer.setSize(innerWidth, innerHeight); });

  let total = 0, last = new THREE.Vector3(car.body.position.x, car.body.position.y, car.body.position.z), lastT = performance.now(), lastStep = 0;
  refreshUI(); markGarage(); $('goTut').focus();

  function frame(now) {
    requestAnimationFrame(frame);
    const dt = Math.min(.05, (now - lastT) / 1000); lastT = now;
    world.step(1 / 60, dt, 4);

    const driving = mode === 'DRIVING';
    const ct = car.update(dt, input, driving);
    const wt = driving ? null : walker.update(dt, input, cam.yaw);
    const ap = driving ? car.body.position : walker.body.position, av = new THREE.Vector3(ap.x, ap.y, ap.z);
    const fd = av.distanceTo(last); if (fd < 20) total += fd; last.copy(av);

    chunks.update(av, 2);
    // move the shadow camera in whole shadow-map texels so shadows never shimmer
    const sx = Math.round((ap.x * LR.x + ap.y * LR.y + ap.z * LR.z) / TEXEL) * TEXEL;
    const sy = Math.round((ap.x * LU.x + ap.y * LU.y + ap.z * LU.z) / TEXEL) * TEXEL;
    const sz = ap.x * LN.x + ap.y * LN.y + ap.z * LN.z;
    snap.set(0, 0, 0).addScaledVector(LR, sx).addScaledVector(LU, sy).addScaledVector(LN, sz);
    sun.target.position.copy(snap); sun.position.set(snap.x + 45, snap.y + 65, snap.z + 35);

    if (driving) {
      cam.driving(dt, car, ct.kmh);
      $('prompt').style.display = 'none';
      $('speed').textContent = Math.round(ct.kmh); ring(ct.kmh / car.max);
      $('gear').textContent = ct.gear; $('surf').textContent = ct.onRoad ? 'ASPHALT' : 'OFF-ROAD';
      sound.update({ driving: true, pitch: car.pitch, kmh: ct.kmh, throttle: ct.throttle, lateral: ct.lateral, hand: ct.hand, onRoad: ct.onRoad });
    } else {
      cam.walking(dt, walker.mesh);
      const near = Math.hypot(ap.x - car.body.position.x, ap.y - car.body.position.y, ap.z - car.body.position.z) <= 4.5;
      $('prompt').style.display = near ? 'block' : 'none';
      $('speed').textContent = Math.round(wt.kmh); ring(wt.load);
      $('gear').textContent = wt.stance; $('surf').textContent = wt.onRoad ? 'ASPHALT' : 'TERRAIN';
      const si = Math.floor(walker.cycle / Math.PI);
      if (wt.moving && si !== lastStep) { sound.step(wt.onRoad); } lastStep = si;
      sound.update({ driving: false, kmh: wt.kmh * .5, throttle: 0, lateral: 0, hand: false, onRoad: wt.onRoad });
    }
    tutUpdate(ct.kmh, driving, ct.gear);
    drawMap(av, driving);
    $('dist').textContent = (total / 1000).toFixed(2) + ' km'; $('alt').textContent = Math.round(ap.y) + ' m';
    renderer.render(scene, camera);
  }
  requestAnimationFrame(frame);
}

try { start(); } catch (e) { showError('Start-up error: ' + e.message); console.error(e); }
