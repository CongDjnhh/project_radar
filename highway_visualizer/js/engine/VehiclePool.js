/**
 * VehiclePool.js - Pooled Procedural 3D Highway Vehicles, Status Halos & Trails
 *
 * Z-up world space (1:1 with HighwayGeometry road frame):
 *   +X: lateral right, +Y: downrange forward, +Z: vertical up (wheels flush on z = 0)
 * Local vehicle model faces +Y (headlights at +L/2, taillights at -L/2).
 */

let THREE = globalThis.THREE || null;
if (!THREE) {
  try {
    const mod = await import('three');
    THREE = mod.default || mod;
  } catch (_) {
    try {
      const mod = await import('../../vendor/three.module.js');
      THREE = mod.default || mod;
    } catch (_2) {
      THREE = null;
    }
  }
}

const DEFAULT_POOL_SIZE = 64;
const MAX_TRAIL_POINTS = 28;

const STATUS_COLORS = Object.freeze({
  normal: 0x42be65,
  fast: 0xf1c21b,
  overspeed: 0xfa4d56,
  selected: 0x4589ff,
});

const CLASS_DIMS = Object.freeze({
  sedan: { width: 1.85, length: 4.5, height: 1.48 },
  suv: { width: 2.02, length: 4.8, height: 1.82 },
  truck: { width: 2.46, length: 10.2, height: 3.35 },
  motorcycle: { width: 0.78, length: 2.15, height: 1.32 },
});

function normalizeClass(vehicleClass) {
  const cls = typeof vehicleClass === 'string' ? vehicleClass.toLowerCase() : 'sedan';
  if (cls === 'suv' || cls === 'truck' || cls === 'motorcycle' || cls === 'sedan') {
    return cls;
  }
  return 'sedan';
}

export class VehiclePool {
  /**
   * @param {THREE.Scene} scene
   * @param {Object} [options]
   */
  constructor(scene, options = {}) {
    const _three = options.threeInstance || THREE;
    if (!_three) {
      throw new Error('VehiclePool requires THREE module.');
    }
    if (!scene) {
      throw new Error('VehiclePool requires a THREE.Scene instance.');
    }

    this.three = _three;
    this.scene = scene;
    this.maxVehicles = Math.max(8, Number(options.maxVehicles) || DEFAULT_POOL_SIZE);
    this.selectedTrackId = null;
    this._disposed = false;

    this.container = new _three.Group();
    this.container.name = 'VehiclePool_Root';
    this.scene.add(this.container);

    this._sharedGeometries = [];
    this._sharedMaterials = [];
    this._initSharedAssets();

    this.slots = [];
    this._trackToSlot = new Map();
    this._pickables = [];
    this._renderVehicles = [];

    this._initPool();
  }

  _trackGeo(geo) {
    this._sharedGeometries.push(geo);
    return geo;
  }

  _trackMat(mat) {
    this._sharedMaterials.push(mat);
    return mat;
  }

  _initSharedAssets() {
    const _three = this.three;

    const makeBodyMats = (colorHex) => ({
      normal: this._trackMat(
        new _three.MeshStandardMaterial({
          color: colorHex,
          roughness: 0.38,
          metalness: 0.45,
        })
      ),
      coasted: this._trackMat(
        new _three.MeshStandardMaterial({
          color: colorHex,
          roughness: 0.55,
          metalness: 0.2,
          transparent: true,
          opacity: 0.52,
        })
      ),
    });

    this.mats = {
      sedanBody: makeBodyMats(0x637387),
      suvBody: makeBodyMats(0x4b5c73),
      truckCab: makeBodyMats(0x566982),
      truckTrailer: makeBodyMats(0x98a2b3),
      motoBody: makeBodyMats(0x7c8a9e),
      glass: this._trackMat(
        new _three.MeshStandardMaterial({
          color: 0x0f1722,
          roughness: 0.15,
          metalness: 0.75,
        })
      ),
      trim: this._trackMat(
        new _three.MeshStandardMaterial({
          color: 0x20252d,
          roughness: 0.78,
          metalness: 0.25,
        })
      ),
      wheel: this._trackMat(
        new _three.MeshStandardMaterial({
          color: 0x16181d,
          roughness: 0.88,
          metalness: 0.08,
        })
      ),
      hubcap: this._trackMat(
        new _three.MeshStandardMaterial({
          color: 0x9aa4b2,
          roughness: 0.35,
          metalness: 0.8,
        })
      ),
      headlight: this._trackMat(new _three.MeshBasicMaterial({ color: 0xf4f8ff })),
      taillight: this._trackMat(new _three.MeshBasicMaterial({ color: 0xff3b47 })),
      amberMarker: this._trackMat(new _three.MeshBasicMaterial({ color: 0xf1c21b })),
      hitbox: this._trackMat(
        new _three.MeshBasicMaterial({
          color: 0xffffff,
          transparent: true,
          opacity: 0.0,
          depthWrite: false,
        })
      ),
    };

    // Shared procedural geometries for each class
    this.geos = {
      unitBox: this._trackGeo(new _three.BoxGeometry(1, 1, 1)),
      unitPlane: this._trackGeo(new _three.PlaneGeometry(1, 1)),
      sedanBody: this._trackGeo(new _three.BoxGeometry(1.78, 4.35, 0.58)),
      sedanCabin: this._trackGeo(new _three.BoxGeometry(1.50, 2.22, 0.56)),
      sedanGlass: this._trackGeo(new _three.BoxGeometry(1.54, 1.98, 0.42)),
      sedanBumper: this._trackGeo(new _three.BoxGeometry(1.76, 0.14, 0.24)),
      wheelSedan: this._trackGeo(new _three.CylinderGeometry(0.34, 0.34, 0.24, 14)),
      hubSedan: this._trackGeo(new _three.CylinderGeometry(0.18, 0.18, 0.26, 10)),
      headlight: this._trackGeo(new _three.BoxGeometry(0.30, 0.08, 0.14)),
      taillight: this._trackGeo(new _three.BoxGeometry(0.34, 0.08, 0.14)),

      suvBody: this._trackGeo(new _three.BoxGeometry(1.94, 4.68, 0.72)),
      suvCabin: this._trackGeo(new _three.BoxGeometry(1.72, 3.05, 0.68)),
      suvGlass: this._trackGeo(new _three.BoxGeometry(1.76, 2.82, 0.50)),
      suvRoofRail: this._trackGeo(new _three.BoxGeometry(0.08, 2.6, 0.07)),
      wheelSuv: this._trackGeo(new _three.CylinderGeometry(0.41, 0.41, 0.28, 14)),
      hubSuv: this._trackGeo(new _three.CylinderGeometry(0.22, 0.22, 0.30, 10)),

      truckFrame: this._trackGeo(new _three.BoxGeometry(1.85, 9.6, 0.32)),
      truckCab: this._trackGeo(new _three.BoxGeometry(2.36, 2.55, 2.42)),
      truckWindshield: this._trackGeo(new _three.BoxGeometry(2.12, 0.12, 0.92)),
      truckGrille: this._trackGeo(new _three.BoxGeometry(1.90, 0.12, 0.85)),
      truckTrailer: this._trackGeo(new _three.BoxGeometry(2.44, 7.15, 2.74)),
      wheelTruck: this._trackGeo(new _three.CylinderGeometry(0.48, 0.48, 0.34, 14)),
      hubTruck: this._trackGeo(new _three.CylinderGeometry(0.24, 0.24, 0.36, 10)),
      truckMarker: this._trackGeo(new _three.BoxGeometry(0.18, 0.12, 0.10)),

      motoChassis: this._trackGeo(new _three.BoxGeometry(0.40, 1.42, 0.54)),
      motoFairing: this._trackGeo(new _three.BoxGeometry(0.46, 0.58, 0.48)),
      motoHandle: this._trackGeo(new _three.BoxGeometry(0.76, 0.08, 0.08)),
      motoRider: this._trackGeo(new _three.BoxGeometry(0.38, 0.34, 0.50)),
      motoHelmet: this._trackGeo(new _three.SphereGeometry(0.16, 10, 8)),
      wheelMoto: this._trackGeo(new _three.CylinderGeometry(0.32, 0.32, 0.14, 14)),
      motoLight: this._trackGeo(new _three.BoxGeometry(0.18, 0.08, 0.14)),
    };
  }

  _createFrameRig(mat, zOffset) {
    const _three = this.three;
    const grp = new _three.Group();
    grp.position.set(0, 0, zOffset);
    grp.frustumCulled = false;
    const bars = {};
    for (const side of ['top', 'bottom', 'left', 'right']) {
      const m = new _three.Mesh(this.geos.unitPlane, mat);
      m.frustumCulled = false;
      m.userData.trackId = -1;
      grp.add(m);
      bars[side] = m;
    }
    return { group: grp, bars };
  }

  _sizeFrameRig(rig, width, length, thickness = 0.14) {
    const hw = width * 0.5;
    const hl = length * 0.5;
    rig.bars.top.position.set(0, hl + thickness * 0.5, 0);
    rig.bars.top.scale.set(width + thickness * 2, thickness, 1);
    rig.bars.bottom.position.set(0, -hl - thickness * 0.5, 0);
    rig.bars.bottom.scale.set(width + thickness * 2, thickness, 1);
    rig.bars.left.position.set(-hw - thickness * 0.5, 0, 0);
    rig.bars.left.scale.set(thickness, length, 1);
    rig.bars.right.position.set(hw + thickness * 0.5, 0, 0);
    rig.bars.right.scale.set(thickness, length, 1);
  }

  _buildClassModels(bodyMeshRegistry) {
    const _three = this.three;
    const g = this.geos;
    const m = this.mats;

    const addPart = (parent, geo, mat, x, y, z, rx = 0, ry = 0, rz = 0, bodyRole = null) => {
      const mesh = new _three.Mesh(geo, mat);
      mesh.position.set(x, y, z);
      if (rx || ry || rz) mesh.rotation.set(rx, ry, rz);
      mesh.frustumCulled = false;
      mesh.userData.trackId = -1;
      parent.add(mesh);
      if (bodyRole) bodyMeshRegistry.push({ mesh, role: bodyRole });
      return mesh;
    };

    const addWheel = (parent, wheelGeo, hubGeo, x, y, z) => {
      addPart(parent, wheelGeo, m.wheel, x, y, z, 0, 0, Math.PI * 0.5);
      if (hubGeo) {
        addPart(parent, hubGeo, m.hubcap, x, y, z, 0, 0, Math.PI * 0.5);
      }
    };

    // 1. Sedan
    const sedan = new _three.Group();
    addPart(sedan, g.sedanBody, m.sedanBody.normal, 0, 0, 0.52, 0, 0, 0, 'sedanBody');
    addPart(sedan, g.sedanCabin, m.sedanBody.normal, 0, -0.18, 1.06, 0, 0, 0, 'sedanBody');
    addPart(sedan, g.sedanGlass, m.glass, 0, -0.18, 1.04);
    addPart(sedan, g.sedanBumper, m.trim, 0, 2.18, 0.38);
    addPart(sedan, g.sedanBumper, m.trim, 0, -2.18, 0.38);
    for (const [wx, wy] of [[-0.84, 1.35], [0.84, 1.35], [-0.84, -1.35], [0.84, -1.35]]) {
      addWheel(sedan, g.wheelSedan, g.hubSedan, wx, wy, 0.34);
    }
    for (const lx of [-0.62, 0.62]) {
      addPart(sedan, g.headlight, m.headlight, lx, 2.18, 0.56);
      addPart(sedan, g.taillight, m.taillight, lx, -2.18, 0.60);
    }
    sedan.visible = false;

    // 2. SUV
    const suv = new _three.Group();
    addPart(suv, g.suvBody, m.suvBody.normal, 0, 0, 0.68, 0, 0, 0, 'suvBody');
    addPart(suv, g.suvCabin, m.suvBody.normal, 0, -0.45, 1.36, 0, 0, 0, 'suvBody');
    addPart(suv, g.suvGlass, m.glass, 0, -0.45, 1.35);
    addPart(suv, g.suvRoofRail, m.trim, -0.72, -0.5, 1.73);
    addPart(suv, g.suvRoofRail, m.trim, 0.72, -0.5, 1.73);
    for (const [wx, wy] of [[-0.90, 1.45], [0.90, 1.45], [-0.90, -1.45], [0.90, -1.45]]) {
      addWheel(suv, g.wheelSuv, g.hubSuv, wx, wy, 0.41);
    }
    for (const lx of [-0.68, 0.68]) {
      addPart(suv, g.headlight, m.headlight, lx, 2.36, 0.74);
      addPart(suv, g.taillight, m.taillight, lx, -2.36, 0.78);
    }
    suv.visible = false;

    // 3. Truck
    const truck = new _three.Group();
    addPart(truck, g.truckFrame, m.trim, 0, -0.1, 0.52);
    addPart(truck, g.truckCab, m.truckCab.normal, 0, 3.65, 1.55, 0, 0, 0, 'truckCab');
    addPart(truck, g.truckWindshield, m.glass, 0, 4.90, 2.10);
    addPart(truck, g.truckGrille, m.trim, 0, 4.92, 1.05);
    addPart(truck, g.truckTrailer, m.truckTrailer.normal, 0, -1.45, 1.98, 0, 0, 0, 'truckTrailer');
    for (const [wx, wy] of [
      [-1.06, 3.95], [1.06, 3.95],
      [-1.06, -2.65], [1.06, -2.65],
      [-1.06, -3.85], [1.06, -3.85],
    ]) {
      addWheel(truck, g.wheelTruck, g.hubTruck, wx, wy, 0.48);
    }
    for (const lx of [-0.86, 0.86]) {
      addPart(truck, g.headlight, m.headlight, lx, 5.02, 0.72);
      addPart(truck, g.truckMarker, m.amberMarker, lx * 0.8, 4.86, 2.82);
      addPart(truck, g.taillight, m.taillight, lx * 1.08, -5.04, 0.85);
    }
    truck.visible = false;

    // 4. Motorcycle
    const motorcycle = new _three.Group();
    addPart(motorcycle, g.motoChassis, m.motoBody.normal, 0, 0, 0.62, 0, 0, 0, 'motoBody');
    addPart(motorcycle, g.motoFairing, m.motoBody.normal, 0, 0.42, 0.96, 0, 0, 0, 'motoBody');
    addPart(motorcycle, g.motoHandle, m.trim, 0, 0.55, 1.08);
    addPart(motorcycle, g.motoRider, m.trim, 0, -0.08, 1.15);
    addPart(motorcycle, g.motoHelmet, m.hubcap, 0, 0.02, 1.54);
    addWheel(motorcycle, g.wheelMoto, null, 0, 0.72, 0.32);
    addWheel(motorcycle, g.wheelMoto, null, 0, -0.72, 0.32);
    addPart(motorcycle, g.motoLight, m.headlight, 0, 0.80, 0.88);
    addPart(motorcycle, g.motoLight, m.taillight, 0, -0.82, 0.74);
    motorcycle.visible = false;

    return { sedan, suv, truck, motorcycle };
  }

  _initPool() {
    const _three = this.three;

    for (let i = 0; i < this.maxVehicles; i++) {
      const group = new _three.Group();
      group.name = `VehicleSlot_${i}`;
      group.visible = false;
      group.frustumCulled = false;
      group.userData.trackId = -1;

      const bodyMeshRegistry = [];
      const models = this._buildClassModels(bodyMeshRegistry);
      group.add(models.sedan);
      group.add(models.suv);
      group.add(models.truck);
      group.add(models.motorcycle);

      // Padded invisible pick hitbox for effortless clicking at all ranges
      const hitMesh = new _three.Mesh(this.geos.unitBox, this.mats.hitbox);
      hitMesh.frustumCulled = false;
      hitMesh.userData.trackId = -1;
      hitMesh.name = `VehicleHitbox_${i}`;
      group.add(hitMesh);

      // Speed-coded status ring / halo + translucent footprint pad
      const haloMat = new _three.MeshBasicMaterial({
        color: STATUS_COLORS.normal,
        transparent: true,
        opacity: 0.92,
        side: _three.DoubleSide,
        depthWrite: false,
      });
      const haloRig = this._createFrameRig(haloMat, 0.04);
      group.add(haloRig.group);

      const padMat = new _three.MeshBasicMaterial({
        color: STATUS_COLORS.normal,
        transparent: true,
        opacity: 0.14,
        side: _three.DoubleSide,
        depthWrite: false,
      });
      const padMesh = new _three.Mesh(this.geos.unitPlane, padMat);
      padMesh.position.set(0, 0, 0.028);
      padMesh.frustumCulled = false;
      padMesh.userData.trackId = -1;
      group.add(padMesh);

      // Outer selection bracket ring (visible only when selected)
      const selectMat = new _three.MeshBasicMaterial({
        color: STATUS_COLORS.selected,
        transparent: true,
        opacity: 0.95,
        side: _three.DoubleSide,
        depthWrite: false,
      });
      const selectRig = this._createFrameRig(selectMat, 0.055);
      selectRig.group.visible = false;
      group.add(selectRig.group);

      // Collect all child meshes so trackId stays synchronized for raycasting
      const allMeshes = [];
      group.traverse((node) => {
        if (node.isMesh) {
          node.frustumCulled = false;
          allMeshes.push(node);
        }
      });

      // Pre-allocated world-space motion trail ribbon
      const trailPositions = new Float32Array(MAX_TRAIL_POINTS * 2 * 3);
      const trailColors = new Float32Array(MAX_TRAIL_POINTS * 2 * 3);
      const trailIndices = [];
      for (let t = 0; t < MAX_TRAIL_POINTS - 1; t++) {
        const a = t * 2;
        const b = t * 2 + 1;
        const c = (t + 1) * 2;
        const d = (t + 1) * 2 + 1;
        trailIndices.push(a, b, c, b, d, c);
      }
      const trailGeo = new _three.BufferGeometry();
      const trailPosAttr = new _three.BufferAttribute(trailPositions, 3);
      const trailColAttr = new _three.BufferAttribute(trailColors, 3);
      if (_three.DynamicDrawUsage) {
        trailPosAttr.setUsage(_three.DynamicDrawUsage);
        trailColAttr.setUsage(_three.DynamicDrawUsage);
      }
      trailGeo.setAttribute('position', trailPosAttr);
      trailGeo.setAttribute('color', trailColAttr);
      trailGeo.setIndex(trailIndices);
      trailGeo.setDrawRange(0, 0);

      const trailMat = new _three.MeshBasicMaterial({
        vertexColors: true,
        transparent: true,
        opacity: 0.58,
        side: _three.DoubleSide,
        depthWrite: false,
      });
      const trailMesh = new _three.Mesh(trailGeo, trailMat);
      trailMesh.name = `VehicleTrail_${i}`;
      trailMesh.visible = false;
      trailMesh.frustumCulled = false;
      trailMesh.renderOrder = 2;

      this.container.add(group);
      this.container.add(trailMesh);

      this.slots.push({
        index: i,
        active: false,
        trackId: -1,
        vehicleClass: 'sedan',
        group,
        models,
        bodyMeshRegistry,
        allMeshes,
        hitMesh,
        haloRig,
        haloMat,
        padMesh,
        padMat,
        selectRig,
        selectMat,
        trailMesh,
        trailGeo,
        trailMat,
        trailPosAttr,
        trailColAttr,
        trailPositions,
        trailColors,
        trailHistory: [],
        lastTrailDistTime: 0,
        // Interpolation state
        radarX: 0,
        radarY: 0,
        vx: 0,
        vy: 0,
        displayX: 0,
        displayY: 0,
        yaw: 0,
        timeSinceRadar: 0,
        coastedState: false,
        lastVehicle: null,
      });
    }
  }

  _setSlotTrackId(slot, trackId) {
    if (slot.trackId === trackId) return;
    slot.trackId = trackId;
    slot.group.userData.trackId = trackId;
    for (const mesh of slot.allMeshes) {
      mesh.userData.trackId = trackId;
    }
  }

  _setSlotCoasted(slot, isCoasted) {
    const flag = Boolean(isCoasted);
    if (slot.coastedState === flag) return;
    slot.coastedState = flag;
    const key = flag ? 'coasted' : 'normal';
    for (const entry of slot.bodyMeshRegistry) {
      entry.mesh.material = this.mats[entry.role][key];
    }
  }

  _setSlotClass(slot, cls) {
    const normalized = normalizeClass(cls);
    if (slot.vehicleClass !== normalized) {
      slot.models[slot.vehicleClass].visible = false;
      slot.models[normalized].visible = true;
      slot.vehicleClass = normalized;
    } else if (!slot.models[normalized].visible) {
      slot.models[normalized].visible = true;
    }
    return normalized;
  }

  _resolveStatusHex(vehicle, isSelected, speedLimitKmh) {
    if (isSelected) return STATUS_COLORS.selected;
    const speedKmh = Number(vehicle.speedKmh) || (Number(vehicle.speedMs) || 0) * 3.6;
    if (vehicle.isOverspeed || speedKmh > speedLimitKmh) return STATUS_COLORS.overspeed;
    if (speedKmh > speedLimitKmh * 0.85) return STATUS_COLORS.fast;
    return STATUS_COLORS.normal;
  }

  _computeHeadingYaw(vehicle) {
    const vx = Number(vehicle.vx) || 0;
    const vy = Number(vehicle.vy) || 0;
    const speedSq = vx * vx + vy * vy;
    if (speedSq > 0.64) {
      // Local +Y rotated around +Z by theta gives (-sin theta, cos theta)
      return Math.atan2(-vx, vy);
    }
    if (vehicle.direction === 'approaching') return Math.PI;
    if (vehicle.direction === 'receding') return 0;
    return vy < 0 ? Math.PI : 0;
  }

  _updateTrailGeometry(slot, showTrails, statusHex) {
    if (!showTrails || slot.trailHistory.length < 2) {
      slot.trailMesh.visible = false;
      slot.trailGeo.setDrawRange(0, 0);
      return;
    }

    const pts = slot.trailHistory;
    const n = Math.min(pts.length, MAX_TRAIL_POINTS);
    const startIdx = pts.length - n;

    const rTarget = ((statusHex >> 16) & 0xff) / 255;
    const gTarget = ((statusHex >> 8) & 0xff) / 255;
    const bTarget = (statusHex & 0xff) / 255;

    const halfWidthBase = slot.vehicleClass === 'motorcycle' ? 0.22 : slot.vehicleClass === 'truck' ? 0.56 : 0.42;

    for (let i = 0; i < n; i++) {
      const curr = pts[startIdx + i];
      const prev = pts[Math.max(0, startIdx + i - 1)];
      const next = pts[Math.min(pts.length - 1, startIdx + i + 1)];

      let tx = next.x - prev.x;
      let ty = next.y - prev.y;
      const len = Math.hypot(tx, ty);
      let nx = 1;
      let ny = 0;
      if (len > 1e-4) {
        tx /= len;
        ty /= len;
        nx = -ty;
        ny = tx;
      }

      const t = n > 1 ? i / (n - 1) : 1; // 0 = oldest tail, 1 = vehicle head
      const hw = halfWidthBase * (0.2 + 0.8 * t);
      const posIdx = i * 6;

      slot.trailPositions[posIdx] = curr.x - nx * hw;
      slot.trailPositions[posIdx + 1] = curr.y - ny * hw;
      slot.trailPositions[posIdx + 2] = 0.036;

      slot.trailPositions[posIdx + 3] = curr.x + nx * hw;
      slot.trailPositions[posIdx + 4] = curr.y + ny * hw;
      slot.trailPositions[posIdx + 5] = 0.036;

      // Fade tail color smoothly into asphalt #181b20
      const mix = t * t;
      const r = 0.094 + (rTarget - 0.094) * mix;
      const g = 0.106 + (gTarget - 0.106) * mix;
      const b = 0.125 + (bTarget - 0.125) * mix;

      slot.trailColors[posIdx] = r;
      slot.trailColors[posIdx + 1] = g;
      slot.trailColors[posIdx + 2] = b;
      slot.trailColors[posIdx + 3] = r;
      slot.trailColors[posIdx + 4] = g;
      slot.trailColors[posIdx + 5] = b;
    }

    slot.trailPosAttr.needsUpdate = true;
    slot.trailColAttr.needsUpdate = true;
    slot.trailGeo.setDrawRange(0, (n - 1) * 6);
    slot.trailMesh.visible = true;
  }

  /**
   * Update active vehicles and smoothly interpolate between 20 Hz radar frames.
   * @param {Array<Object>} vehicles
   * @param {number} [renderDt=0.016] - Elapsed seconds since previous render pass
   * @param {Object} [options]
   * @param {boolean} [options.showTrails=true]
   * @param {number} [options.speedLimitKmh=100]
   */
  updateVehicles(vehicles, renderDt = 0.016, options = {}) {
    if (this._disposed) return;

    const showTrails = options.showTrails !== false;
    const speedLimitKmh = Number.isFinite(options.speedLimitKmh) ? options.speedLimitKmh : 100;
    const dt = Number.isFinite(renderDt) ? Math.max(0, Math.min(0.1, renderDt)) : 0.016;
    const list = Array.isArray(vehicles) ? vehicles : [];

    const seenTrackIds = new Set();
    for (const v of list) {
      if (v && v.trackId !== undefined && v.trackId !== null) {
        seenTrackIds.add(v.trackId);
      }
    }

    // Release slots whose tracks disappeared
    for (const slot of this.slots) {
      if (slot.active && !seenTrackIds.has(slot.trackId)) {
        this._releaseSlot(slot);
      }
    }

    this._pickables.length = 0;
    this._renderVehicles.length = 0;

    for (let i = 0; i < list.length; i++) {
      const v = list[i];
      if (!v || v.trackId === undefined || v.trackId === null) continue;
      if (!Number.isFinite(v.x) || !Number.isFinite(v.y)) continue;

      let slot = this._trackToSlot.get(v.trackId);
      const isNew = !slot;
      if (!slot) {
        slot = this.slots.find((s) => !s.active);
        if (!slot) continue; // Pool exhausted cleanly
        this._acquireSlot(slot, v);
      }

      const radarChanged =
        isNew ||
        Math.abs(v.x - slot.radarX) > 1e-4 ||
        Math.abs(v.y - slot.radarY) > 1e-4 ||
        Math.abs((v.vx || 0) - slot.vx) > 1e-3 ||
        Math.abs((v.vy || 0) - slot.vy) > 1e-3;

      if (radarChanged) {
        slot.radarX = v.x;
        slot.radarY = v.y;
        slot.vx = Number(v.vx) || 0;
        slot.vy = Number(v.vy) || 0;
        slot.timeSinceRadar = 0;
      } else {
        slot.timeSinceRadar = Math.min(0.15, slot.timeSinceRadar + dt);
      }

      const predX = slot.radarX + slot.vx * slot.timeSinceRadar;
      const predY = slot.radarY + slot.vy * slot.timeSinceRadar;
      const errDist = Math.hypot(predX - slot.displayX, predY - slot.displayY);

      if (isNew || errDist > 12.0 || dt === 0) {
        slot.displayX = predX;
        slot.displayY = predY;
      } else {
        // Dead-reckon at renderDt and spring-correct toward predicted radar state
        slot.displayX += slot.vx * dt;
        slot.displayY += slot.vy * dt;
        const blend = 1 - Math.exp(-14 * dt);
        slot.displayX += (predX - slot.displayX) * blend;
        slot.displayY += (predY - slot.displayY) * blend;
      }

      const cls = this._setSlotClass(slot, v.vehicleClass);
      const nom = CLASS_DIMS[cls];
      const targetYaw = this._computeHeadingYaw(v);

      if (isNew) {
        slot.yaw = targetYaw;
      } else {
        let diff = targetYaw - slot.yaw;
        while (diff > Math.PI) diff -= Math.PI * 2;
        while (diff < -Math.PI) diff += Math.PI * 2;
        slot.yaw += diff * (1 - Math.exp(-12 * dt));
      }

      slot.group.position.set(slot.displayX, slot.displayY, 0);
      slot.group.rotation.z = slot.yaw;

      // Subtle class-respecting footprint scaling
      const scaleW = Number.isFinite(v.width) && v.width > 0.3
        ? Math.max(0.85, Math.min(1.22, v.width / nom.width))
        : 1.0;
      const scaleL = Number.isFinite(v.length) && v.length > 0.8
        ? Math.max(0.82, Math.min(1.28, v.length / nom.length))
        : 1.0;
      slot.models[cls].scale.set(scaleW, scaleL, 1.0);

      const footW = nom.width * scaleW;
      const footL = nom.length * scaleL;
      const footH = nom.height;

      slot.hitMesh.position.set(0, 0, footH * 0.5 + 0.15);
      slot.hitMesh.scale.set(footW + 0.7, footL + 0.9, footH + 0.5);

      const isSelected =
        this.selectedTrackId !== null &&
        String(v.trackId) === String(this.selectedTrackId);
      const statusHex = this._resolveStatusHex(v, isSelected, speedLimitKmh);

      this._sizeFrameRig(slot.haloRig, footW + 0.55, footL + 0.65, 0.14);
      slot.haloMat.color.setHex(statusHex);
      slot.haloMat.opacity = v.isCoasted ? 0.5 : 0.94;

      slot.padMesh.scale.set(footW + 0.52, footL + 0.62, 1);
      slot.padMat.color.setHex(statusHex);
      slot.padMat.opacity = isSelected ? 0.28 : (v.isCoasted ? 0.06 : 0.12);

      slot.selectRig.group.visible = isSelected;
      if (isSelected) {
        this._sizeFrameRig(slot.selectRig, footW + 1.05, footL + 1.15, 0.16);
      }

      this._setSlotCoasted(slot, v.isCoasted);

      // Update motion trail history from tracker trail or smooth live position
      if (isNew && Array.isArray(v.trail) && v.trail.length > 0) {
        slot.trailHistory = v.trail
          .slice(-MAX_TRAIL_POINTS + 1)
          .filter((p) => p && Number.isFinite(p.x) && Number.isFinite(p.y))
          .map((p) => ({ x: p.x, y: p.y }));
      }
      const lastPt = slot.trailHistory[slot.trailHistory.length - 1];
      if (!lastPt || Math.hypot(slot.displayX - lastPt.x, slot.displayY - lastPt.y) >= 0.45) {
        slot.trailHistory.push({ x: slot.displayX, y: slot.displayY });
        if (slot.trailHistory.length > MAX_TRAIL_POINTS) {
          slot.trailHistory.shift();
        }
      }
      this._updateTrailGeometry(slot, showTrails, statusHex);

      slot.lastVehicle = v;
      this._pickables.push(slot.hitMesh);
      this._renderVehicles.push({
        ...v,
        x: slot.displayX,
        y: slot.displayY,
        z: 0,
        height: Number.isFinite(v.height) && v.height > 0.3 ? v.height : footH,
      });
    }
  }

  _acquireSlot(slot, vehicle) {
    slot.active = true;
    slot.group.visible = true;
    slot.displayX = vehicle.x;
    slot.displayY = vehicle.y;
    slot.radarX = vehicle.x;
    slot.radarY = vehicle.y;
    slot.vx = Number(vehicle.vx) || 0;
    slot.vy = Number(vehicle.vy) || 0;
    slot.timeSinceRadar = 0;
    slot.trailHistory.length = 0;
    this._setSlotTrackId(slot, vehicle.trackId);
    this._trackToSlot.set(vehicle.trackId, slot);
  }

  _releaseSlot(slot) {
    if (slot.trackId !== -1) {
      this._trackToSlot.delete(slot.trackId);
    }
    slot.active = false;
    slot.group.visible = false;
    slot.trailMesh.visible = false;
    slot.trailGeo.setDrawRange(0, 0);
    slot.trailHistory.length = 0;
    slot.lastVehicle = null;
    this._setSlotTrackId(slot, -1);
  }

  setSelectedTrackId(trackId) {
    this.selectedTrackId = trackId !== undefined && trackId !== null ? trackId : null;
  }

  /**
   * Returns active pickable meshes with `mesh.userData.trackId` populated.
   * @returns {Array<THREE.Object3D>}
   */
  getPickables() {
    return this._pickables;
  }

  /**
   * Optional helper returning smoothed 60fps vehicle snapshots for synced HUD labels.
   * @returns {Array<Object>}
   */
  getRenderVehicles() {
    return this._renderVehicles;
  }

  dispose() {
    if (this._disposed) return;
    this._disposed = true;

    for (const slot of this.slots) {
      this._releaseSlot(slot);
      slot.haloMat.dispose();
      slot.padMat.dispose();
      slot.selectMat.dispose();
      slot.trailGeo.dispose();
      slot.trailMat.dispose();
      this.container.remove(slot.group);
      this.container.remove(slot.trailMesh);
    }
    this.slots.length = 0;
    this._pickables.length = 0;
    this._renderVehicles.length = 0;

    for (const geo of this._sharedGeometries) geo.dispose();
    for (const mat of this._sharedMaterials) mat.dispose();
    this._sharedGeometries.length = 0;
    this._sharedMaterials.length = 0;

    if (this.container && this.container.parent) {
      this.container.parent.remove(this.container);
    }
  }
}

export default VehiclePool;
