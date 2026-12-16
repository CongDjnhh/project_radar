/**
 * HighwayScene.js - Z-Up 3D Highway Infrastructure, Gantry & Point Cloud Layer
 *
 * World coordinates (1:1 with HighwayGeometry road frame):
 *   +X: Lateral right across lanes L1..L4 (m)
 *   +Y: Forward downrange along highway (m, default 5m..160m)
 *   +Z: Vertical elevation up (0m = asphalt surface, radarMountHeight = gantry)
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

const MAX_POINTS = 8192;

const DEFAULT_CONFIG = Object.freeze({
  mode: 'bidirectional',
  oneWayDirection: 'approaching',
  laneWidth: 3.75,
  medianWidth: 1.5,
  radarMountHeight: 5.5,
  radarMountX: 0.0,
  radarPitchDeg: 0.0,
  roadMinY: 5.0,
  roadMaxY: 160.0,
  speedLimitKmh: 100,
});

function buildDefaultLanes(cfg) {
  const w = cfg.laneWidth;
  const halfMed = cfg.mode === 'bidirectional' ? cfg.medianWidth * 0.5 : 0;
  if (cfg.mode === 'bidirectional') {
    return [
      { laneId: 1, label: 'L1', minX: -halfMed - 2 * w, maxX: -halfMed - w, centerX: -halfMed - 1.5 * w, width: w, direction: 'approaching' },
      { laneId: 2, label: 'L2', minX: -halfMed - w, maxX: -halfMed, centerX: -halfMed - 0.5 * w, width: w, direction: 'approaching' },
      { laneId: 3, label: 'L3', minX: halfMed, maxX: halfMed + w, centerX: halfMed + 0.5 * w, width: w, direction: 'receding' },
      { laneId: 4, label: 'L4', minX: halfMed + w, maxX: halfMed + 2 * w, centerX: halfMed + 1.5 * w, width: w, direction: 'receding' },
    ];
  }
  return [
    { laneId: 1, label: 'L1', minX: -2 * w, maxX: -w, centerX: -1.5 * w, width: w, direction: cfg.oneWayDirection },
    { laneId: 2, label: 'L2', minX: -w, maxX: 0, centerX: -0.5 * w, width: w, direction: cfg.oneWayDirection },
    { laneId: 3, label: 'L3', minX: 0, maxX: w, centerX: 0.5 * w, width: w, direction: cfg.oneWayDirection },
    { laneId: 4, label: 'L4', minX: w, maxX: 2 * w, centerX: 1.5 * w, width: w, direction: cfg.oneWayDirection },
  ];
}

export class HighwayScene {
  /**
   * @param {THREE.Scene} scene
   * @param {Object} geometry - HighwayGeometry-like object { getConfig(), getLanes() }
   * @param {Object} [options]
   */
  constructor(scene, geometry, options = {}) {
    const _three = options.threeInstance || THREE;
    if (!_three) {
      throw new Error('HighwayScene requires THREE module.');
    }
    if (!scene) {
      throw new Error('HighwayScene requires a THREE.Scene instance.');
    }

    this.three = _three;
    this.scene = scene;
    this.geometry = geometry || null;
    this._disposed = false;

    this.rootGroup = new _three.Group();
    this.rootGroup.name = 'HighwayScene_Root';
    this.scene.add(this.rootGroup);

    this.infraGroup = new _three.Group();
    this.infraGroup.name = 'HighwayScene_Infra';
    this.rootGroup.add(this.infraGroup);

    this.laneZones = new Map(); // laneId -> { mesh, material }
    this.medianGroup = null;
    this._textures = [];

    this._initPointCloud();
    this.updateGeometry(geometry);
  }

  _extractGeometryData(geometry) {
    const rawCfg = geometry && typeof geometry.getConfig === 'function' ? geometry.getConfig() : (geometry || {});
    const cfg = { ...DEFAULT_CONFIG, ...rawCfg };
    const lanes =
      geometry && typeof geometry.getLanes === 'function'
        ? geometry.getLanes()
        : buildDefaultLanes(cfg);
    return { cfg, lanes };
  }

  _initPointCloud() {
    const _three = this.three;
    this.maxPoints = MAX_POINTS;
    this.pcPositions = new Float32Array(this.maxPoints * 3);
    this.pcColors = new Float32Array(this.maxPoints * 3);

    this.pcGeometry = new _three.BufferGeometry();
    this.pcPosAttr = new _three.BufferAttribute(this.pcPositions, 3);
    this.pcColAttr = new _three.BufferAttribute(this.pcColors, 3);

    if (_three.DynamicDrawUsage) {
      this.pcPosAttr.setUsage(_three.DynamicDrawUsage);
      this.pcColAttr.setUsage(_three.DynamicDrawUsage);
    }

    this.pcGeometry.setAttribute('position', this.pcPosAttr);
    this.pcGeometry.setAttribute('color', this.pcColAttr);
    this.pcGeometry.setDrawRange(0, 0);

    this.pcMaterial = new _three.ShaderMaterial({
      uniforms: {
        baseSize: { value: 6.5 },
      },
      vertexShader: `
        uniform float baseSize;
        varying vec3 vColor;
        void main() {
          vColor = color;
          vec4 mvPos = modelViewMatrix * vec4(position, 1.0);
          gl_Position = projectionMatrix * mvPos;
          float dist = max(1.0, -mvPos.z);
          gl_PointSize = clamp(baseSize * (42.0 / dist), 3.5, 9.5);
        }
      `,
      fragmentShader: `
        varying vec3 vColor;
        void main() {
          float r = length(gl_PointCoord - vec2(0.5));
          if (r > 0.5) discard;
          float alpha = 1.0 - smoothstep(0.32, 0.5, r);
          gl_FragColor = vec4(vColor, mix(0.65, 0.98, alpha));
        }
      `,
      transparent: true,
      depthTest: true,
      depthWrite: false,
      vertexColors: true,
    });

    this.pointsMesh = new _three.Points(this.pcGeometry, this.pcMaterial);
    this.pointsMesh.name = 'Highway_TLV1_PointCloud';
    this.pointsMesh.frustumCulled = false;
    this.pointsMesh.renderOrder = 4;
    this.rootGroup.add(this.pointsMesh);
  }

  /**
   * Rebuild highway roadbed, lanes, dividers, median barrier, markers, and radar gantry.
   * @param {Object} geometry
   */
  updateGeometry(geometry) {
    if (this._disposed) return;
    if (geometry) {
      this.geometry = geometry;
    }
    this._clearInfra();

    const { cfg, lanes } = this._extractGeometryData(this.geometry);
    if (!lanes || lanes.length === 0) return;

    const minLaneX = Math.min(...lanes.map((l) => l.minX));
    const maxLaneX = Math.max(...lanes.map((l) => l.maxX));
    const shoulderWidth = 1.8;
    const roadLeftX = minLaneX - shoulderWidth;
    const roadRightX = maxLaneX + shoulderWidth;
    const roadWidth = roadRightX - roadLeftX;
    const roadCenterX = (roadLeftX + roadRightX) * 0.5;

    const minY = Math.max(0, Number(cfg.roadMinY) || 5.0);
    const maxY = Math.max(minY + 10, Number(cfg.roadMaxY) || 160.0);
    const asphaltStartY = -4.0;
    const asphaltEndY = maxY + 10.0;
    const asphaltLen = asphaltEndY - asphaltStartY;
    const asphaltCenterY = (asphaltStartY + asphaltEndY) * 0.5;

    this._buildRoadbed(roadCenterX, asphaltCenterY, roadWidth, asphaltLen, asphaltStartY, asphaltEndY);
    this._buildLaneZones(lanes, minY, maxY);
    this._buildLaneMarkings(lanes, cfg.mode, asphaltStartY, asphaltEndY);
    this._buildDistanceMarkers(roadLeftX, roadRightX, minY, maxY);
    this._buildMedianBarrier(cfg, asphaltStartY, asphaltEndY);
    this._buildGantryAndFov(cfg, roadLeftX, roadRightX, maxY);
  }

  _buildRoadbed(centerX, centerY, roadWidth, roadLen, startY, endY) {
    const _three = this.three;

    // Dark asphalt slab: top surface sits at z = -0.008 so markings/zones at z >= 0 never Z-fight.
    const slabThickness = 0.24;
    const roadGeo = new _three.BoxGeometry(roadWidth, roadLen, slabThickness);
    const roadMat = new _three.MeshStandardMaterial({
      color: 0x181b20,
      roughness: 0.92,
      metalness: 0.04,
    });
    const roadMesh = new _three.Mesh(roadGeo, roadMat);
    roadMesh.position.set(centerX, centerY, -slabThickness * 0.5 - 0.008);
    roadMesh.name = 'Highway_Asphalt';
    this.infraGroup.add(roadMesh);

    // Subtle dark apron / outer corridor edges for visual grounding.
    const apronWidth = roadWidth + 18;
    const apronGeo = new _three.PlaneGeometry(apronWidth, roadLen + 16);
    const apronMat = new _three.MeshBasicMaterial({
      color: 0x131519,
      side: _three.FrontSide,
    });
    const apronMesh = new _three.Mesh(apronGeo, apronMat);
    apronMesh.position.set(centerX, centerY, -0.05);
    this.infraGroup.add(apronMesh);

    // Subtle guardrails along outer shoulders.
    const railVerts = [];
    const postPositions = [];
    for (const sideX of [centerX - roadWidth * 0.5 - 0.35, centerX + roadWidth * 0.5 + 0.35]) {
      railVerts.push(sideX, startY, 0.58, sideX, endY, 0.58);
      railVerts.push(sideX, startY, 0.35, sideX, endY, 0.35);
      for (let y = 0; y <= endY; y += 8) {
        postPositions.push(sideX, y, 0.32);
      }
    }
    const railGeo = new _three.BufferGeometry();
    railGeo.setAttribute('position', new _three.Float32BufferAttribute(railVerts, 3));
    const railMat = new _three.LineBasicMaterial({ color: 0x3a3f4a });
    this.infraGroup.add(new _three.LineSegments(railGeo, railMat));

    if (postPositions.length > 0) {
      const postGeo = new _three.BoxGeometry(0.1, 0.1, 0.64);
      const postMat = new _three.MeshStandardMaterial({ color: 0x333842, roughness: 0.8, metalness: 0.3 });
      const count = postPositions.length / 3;
      const posts = new _three.InstancedMesh(postGeo, postMat, count);
      const dummy = new _three.Object3D();
      for (let i = 0; i < count; i++) {
        dummy.position.set(postPositions[i * 3], postPositions[i * 3 + 1], postPositions[i * 3 + 2]);
        dummy.updateMatrix();
        posts.setMatrixAt(i, dummy.matrix);
      }
      posts.instanceMatrix.needsUpdate = true;
      posts.frustumCulled = false;
      this.infraGroup.add(posts);
    }
  }

  _buildLaneZones(lanes, minY, maxY) {
    const _three = this.three;
    const zoneLen = maxY - minY;
    const zoneCenterY = (minY + maxY) * 0.5;

    for (const lane of lanes) {
      const laneGeo = new _three.PlaneGeometry(Math.max(0.5, lane.width - 0.14), zoneLen);
      const laneMat = new _three.MeshBasicMaterial({
        color: 0x4589ff,
        transparent: true,
        opacity: 0.02,
        depthWrite: false,
      });
      const laneMesh = new _three.Mesh(laneGeo, laneMat);
      laneMesh.position.set(lane.centerX, zoneCenterY, 0.004);
      laneMesh.name = `Highway_LaneZone_L${lane.laneId}`;
      laneMesh.frustumCulled = false;
      this.infraGroup.add(laneMesh);

      this.laneZones.set(lane.laneId, { mesh: laneMesh, material: laneMat });

      // Lane label plaque near start of radar zone (L1..L4)
      const labelTex = this._makeTextTexture(lane.label || `L${lane.laneId}`, {
        width: 128,
        height: 96,
        font: '700 46px "IBM Plex Mono", Consolas, monospace',
        color: '#b4b4b4',
        bg: 'rgba(24, 27, 32, 0.0)',
      });
      if (labelTex) {
        const labelMat = new _three.MeshBasicMaterial({
          map: labelTex,
          transparent: true,
          opacity: 0.85,
          depthWrite: false,
        });
        const labelMesh = new _three.Mesh(new _three.PlaneGeometry(1.7, 1.25), labelMat);
        labelMesh.position.set(lane.centerX, minY + 2.8, 0.016);
        this.infraGroup.add(labelMesh);
      }

      // Direction chevrons painted down each lane to show traffic flow
      this._buildLaneChevrons(lane, minY, maxY);
    }
  }

  _buildLaneChevrons(lane, minY, maxY) {
    const _three = this.three;
    const dirSign = lane.direction === 'approaching' ? -1 : 1;
    const verts = [];
    const halfSpan = Math.min(0.65, lane.width * 0.18);
    const tipOffset = 0.75 * dirSign;

    for (let y = minY + 15; y < maxY - 10; y += 30) {
      // V-chevron pair at y and y + 1.8m
      for (const dy of [0, 1.6]) {
        const cy = y + dy;
        verts.push(
          lane.centerX - halfSpan, cy - tipOffset * 0.45, 0.014,
          lane.centerX, cy + tipOffset * 0.55, 0.014,
          lane.centerX, cy + tipOffset * 0.55, 0.014,
          lane.centerX + halfSpan, cy - tipOffset * 0.45, 0.014
        );
      }
    }

    if (verts.length === 0) return;
    const geo = new _three.BufferGeometry();
    geo.setAttribute('position', new _three.Float32BufferAttribute(verts, 3));
    const mat = new _three.LineBasicMaterial({
      color: lane.direction === 'approaching' ? 0xf1c21b : 0x4589ff,
      transparent: true,
      opacity: 0.42,
    });
    const lines = new _three.LineSegments(geo, mat);
    lines.frustumCulled = false;
    this.infraGroup.add(lines);
  }

  _buildLaneMarkings(lanes, mode, startY, endY) {
    const _three = this.three;
    const whiteVerts = [];
    const amberVerts = [];

    const pushStrip = (arr, x, y0, y1, halfW, z) => {
      arr.push(
        x - halfW, y0, z,
        x + halfW, y0, z,
        x + halfW, y1, z,
        x - halfW, y0, z,
        x + halfW, y1, z,
        x - halfW, y1, z
      );
    };

    const totalLen = endY - startY;
    // Outer solid white shoulder lines
    pushStrip(whiteVerts, lanes[0].minX + 0.08, startY, endY, 0.08, 0.012);
    pushStrip(whiteVerts, lanes[lanes.length - 1].maxX - 0.08, startY, endY, 0.08, 0.012);

    // Dashed dividers between contiguous lanes; solid amber borders at median gap
    for (let i = 0; i < lanes.length - 1; i++) {
      const leftLane = lanes[i];
      const rightLane = lanes[i + 1];
      const gap = rightLane.minX - leftLane.maxX;

      if (gap > 0.4 && mode === 'bidirectional') {
        pushStrip(amberVerts, leftLane.maxX - 0.06, startY, endY, 0.075, 0.012);
        pushStrip(amberVerts, rightLane.minX + 0.06, startY, endY, 0.075, 0.012);
      } else {
        const dividerX = (leftLane.maxX + rightLane.minX) * 0.5;
        const dashLen = 3.2;
        const cycle = 9.6;
        for (let y = Math.max(0, startY); y < endY - 1; y += cycle) {
          const yEnd = Math.min(endY, y + dashLen);
          pushStrip(whiteVerts, dividerX, y, yEnd, 0.065, 0.012);
        }
      }
    }

    if (whiteVerts.length > 0 && totalLen > 0) {
      const geo = new _three.BufferGeometry();
      geo.setAttribute('position', new _three.Float32BufferAttribute(whiteVerts, 3));
      const mat = new _three.MeshBasicMaterial({ color: 0xdce1ea, side: _three.DoubleSide });
      const mesh = new _three.Mesh(geo, mat);
      mesh.frustumCulled = false;
      this.infraGroup.add(mesh);
    }

    if (amberVerts.length > 0) {
      const geo = new _three.BufferGeometry();
      geo.setAttribute('position', new _three.Float32BufferAttribute(amberVerts, 3));
      const mat = new _three.MeshBasicMaterial({ color: 0xf1c21b, side: _three.DoubleSide });
      const mesh = new _three.Mesh(geo, mat);
      mesh.frustumCulled = false;
      this.infraGroup.add(mesh);
    }
  }

  _buildDistanceMarkers(roadLeftX, roadRightX, minY, maxY) {
    const _three = this.three;
    const lineVerts = [];

    for (let dist = 20; dist <= maxY; dist += 20) {
      if (dist < minY) continue;
      lineVerts.push(roadLeftX, dist, 0.009, roadRightX, dist, 0.009);

      if (dist <= 140 || dist === 160) {
        const tex = this._makeTextTexture(`${dist}m`, {
          width: 144,
          height: 56,
          font: '600 28px "IBM Plex Mono", Consolas, monospace',
          color: '#b4b4b4',
          bg: 'rgba(25, 25, 25, 0.92)',
          border: '#3a3a3a',
        });
        if (tex) {
          const mat = new _three.MeshBasicMaterial({
            map: tex,
            transparent: true,
            side: _three.DoubleSide,
          });
          // Roadside distance plaque tilted slightly toward camera and readable from top
          const sign = new _three.Mesh(new _three.PlaneGeometry(2.4, 0.95), mat);
          sign.position.set(roadRightX + 1.55, dist, 0.04);
          this.infraGroup.add(sign);
        }
      }
    }

    if (lineVerts.length > 0) {
      const geo = new _three.BufferGeometry();
      geo.setAttribute('position', new _three.Float32BufferAttribute(lineVerts, 3));
      const mat = new _three.LineBasicMaterial({
        color: 0x3a3a3a,
        transparent: true,
        opacity: 0.85,
      });
      const lines = new _three.LineSegments(geo, mat);
      lines.frustumCulled = false;
      this.infraGroup.add(lines);
    }
  }

  _buildMedianBarrier(cfg, startY, endY) {
    const _three = this.three;
    this.medianGroup = new _three.Group();
    this.medianGroup.name = 'Highway_JerseyBarrier';
    this.medianGroup.visible = cfg.mode === 'bidirectional';

    if (cfg.mode !== 'bidirectional') {
      this.infraGroup.add(this.medianGroup);
      return;
    }

    const barrierLen = endY - Math.max(0, startY);
    const centerY = (Math.max(0, startY) + endY) * 0.5;
    const baseW = Math.min(Math.max(0.45, cfg.medianWidth * 0.58), 0.92);
    const topW = baseW * 0.34;

    const concreteMat = new _three.MeshStandardMaterial({
      color: 0x3f4550,
      roughness: 0.85,
      metalness: 0.08,
    });
    const darkBaseMat = new _three.MeshStandardMaterial({
      color: 0x2c313a,
      roughness: 0.9,
      metalness: 0.05,
    });

    // Lower Jersey curb
    const baseMesh = new _three.Mesh(new _three.BoxGeometry(baseW, barrierLen, 0.28), darkBaseMat);
    baseMesh.position.set(0, centerY, 0.14);
    baseMesh.frustumCulled = false;
    this.medianGroup.add(baseMesh);

    // Upper tapered concrete wall
    const wallMesh = new _three.Mesh(new _three.BoxGeometry(topW, barrierLen, 0.62), concreteMat);
    wallMesh.position.set(0, centerY, 0.28 + 0.31);
    wallMesh.frustumCulled = false;
    this.medianGroup.add(wallMesh);

    // Amber median delineator reflectors every 20m
    const refGeo = new _three.BoxGeometry(topW + 0.04, 0.14, 0.12);
    const refMat = new _three.MeshBasicMaterial({ color: 0xf1c21b });
    const count = Math.floor(endY / 20) + 1;
    const reflectors = new _three.InstancedMesh(refGeo, refMat, count);
    const dummy = new _three.Object3D();
    let idx = 0;
    for (let y = 10; y <= endY && idx < count; y += 20) {
      dummy.position.set(0, y, 0.92);
      dummy.updateMatrix();
      reflectors.setMatrixAt(idx++, dummy.matrix);
    }
    reflectors.count = idx;
    reflectors.instanceMatrix.needsUpdate = true;
    reflectors.frustumCulled = false;
    this.medianGroup.add(reflectors);

    this.infraGroup.add(this.medianGroup);
  }

  _buildGantryAndFov(cfg, roadLeftX, roadRightX, maxY) {
    const _three = this.three;
    const gantryGroup = new _three.Group();
    gantryGroup.name = 'Highway_RadarGantry';

    const mountX = Number(cfg.radarMountX) || 0;
    const mountZ = Math.max(2.0, Number(cfg.radarMountHeight) || 5.5);
    const pitchRad = ((Number(cfg.radarPitchDeg) || 0) * Math.PI) / 180;

    const leftPostX = Math.min(roadLeftX - 0.8, mountX - 2.0);
    const rightPostX = Math.max(roadRightX + 0.8, mountX + 2.0);
    const spanWidth = rightPostX - leftPostX;
    const spanCenterX = (leftPostX + rightPostX) * 0.5;
    const beamZ = mountZ + 0.45;

    const steelMat = new _three.MeshStandardMaterial({
      color: 0x3b424d,
      roughness: 0.48,
      metalness: 0.65,
    });
    const footingMat = new _three.MeshStandardMaterial({
      color: 0x262a31,
      roughness: 0.9,
      metalness: 0.1,
    });

    // Left & right support pillars + footings
    for (const px of [leftPostX, rightPostX]) {
      const footing = new _three.Mesh(new _three.BoxGeometry(0.9, 0.9, 0.4), footingMat);
      footing.position.set(px, 0, 0.2);
      gantryGroup.add(footing);

      const post = new _three.Mesh(new _three.CylinderGeometry(0.18, 0.22, beamZ + 0.2, 12), steelMat);
      post.rotation.x = Math.PI * 0.5;
      post.position.set(px, 0, (beamZ + 0.2) * 0.5);
      gantryGroup.add(post);
    }

    // Overhead gantry truss crossbeam
    const topBeam = new _three.Mesh(new _three.BoxGeometry(spanWidth + 0.4, 0.34, 0.22), steelMat);
    topBeam.position.set(spanCenterX, 0, beamZ + 0.18);
    gantryGroup.add(topBeam);

    const botBeam = new _three.Mesh(new _three.BoxGeometry(spanWidth + 0.4, 0.28, 0.18), steelMat);
    botBeam.position.set(spanCenterX, 0, beamZ - 0.18);
    gantryGroup.add(botBeam);

    // Radar sensor head mounted at (radarMountX, 0, radarMountHeight)
    const sensorPivot = new _three.Group();
    sensorPivot.position.set(mountX, 0, mountZ);
    sensorPivot.rotation.x = -pitchRad;

    const bracket = new _three.Mesh(new _three.BoxGeometry(0.24, 0.22, 0.45), steelMat);
    bracket.position.set(0, -0.05, 0.22);
    sensorPivot.add(bracket);

    const chassisMat = new _three.MeshStandardMaterial({
      color: 0x22262e,
      roughness: 0.35,
      metalness: 0.7,
    });
    const sensorBody = new _three.Mesh(new _three.BoxGeometry(0.62, 0.32, 0.36), chassisMat);
    sensorPivot.add(sensorBody);

    const radomeMat = new _three.MeshBasicMaterial({ color: 0x4589ff });
    const radome = new _three.Mesh(new _three.BoxGeometry(0.46, 0.05, 0.24), radomeMat);
    radome.position.set(0, 0.17, 0);
    sensorPivot.add(radome);

    gantryGroup.add(sensorPivot);

    // Translucent azimuth FOV wedge projected downrange from radar head onto roadbed
    const fovHalfRad = (52 * Math.PI) / 180;
    const fovLen = Math.min(maxY, 160);
    const farX = Math.tan(fovHalfRad) * fovLen;

    const wedgeVerts = new Float32Array([
      mountX, 0, mountZ,
      mountX - farX, fovLen, 0.08,
      mountX + farX, fovLen, 0.08,
    ]);
    const wedgeGeo = new _three.BufferGeometry();
    wedgeGeo.setAttribute('position', new _three.BufferAttribute(wedgeVerts, 3));
    const wedgeMat = new _three.MeshBasicMaterial({
      color: 0x4589ff,
      transparent: true,
      opacity: 0.045,
      side: _three.DoubleSide,
      depthWrite: false,
    });
    const wedgeMesh = new _three.Mesh(wedgeGeo, wedgeMat);
    wedgeMesh.frustumCulled = false;
    gantryGroup.add(wedgeMesh);

    const edgeVerts = new Float32Array([
      mountX, 0, mountZ, mountX - farX, fovLen, 0.08,
      mountX, 0, mountZ, mountX + farX, fovLen, 0.08,
      mountX, 0, mountZ, mountX, fovLen, 0.08,
    ]);
    const edgeGeo = new _three.BufferGeometry();
    edgeGeo.setAttribute('position', new _three.BufferAttribute(edgeVerts, 3));
    const edgeMat = new _three.LineBasicMaterial({
      color: 0x4589ff,
      transparent: true,
      opacity: 0.24,
    });
    const edgeLines = new _three.LineSegments(edgeGeo, edgeMat);
    edgeLines.frustumCulled = false;
    gantryGroup.add(edgeLines);

    this.infraGroup.add(gantryGroup);
  }

  _makeTextTexture(text, opts = {}) {
    if (typeof document === 'undefined') return null;
    const canvas = document.createElement('canvas');
    canvas.width = opts.width || 128;
    canvas.height = opts.height || 64;
    const ctx = canvas.getContext('2d');
    if (!ctx) return null;

    if (opts.bg) {
      ctx.fillStyle = opts.bg;
      ctx.fillRect(0, 0, canvas.width, canvas.height);
    }
    if (opts.border) {
      ctx.strokeStyle = opts.border;
      ctx.lineWidth = 3;
      ctx.strokeRect(2, 2, canvas.width - 4, canvas.height - 4);
    }
    ctx.font = opts.font || '600 28px "IBM Plex Mono", monospace';
    ctx.fillStyle = opts.color || '#eeeeee';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(text, canvas.width * 0.5, canvas.height * 0.5);

    const tex = new this.three.CanvasTexture(canvas);
    tex.needsUpdate = true;
    this._textures.push(tex);
    return tex;
  }

  /**
   * Highlight occupied or overspeeding lane floor zones.
   * @param {Array<Object>} laneStats
   */
  updateLaneOccupancy(laneStats) {
    if (this._disposed) return;
    const statsById = new Map();
    if (Array.isArray(laneStats)) {
      for (const s of laneStats) {
        if (s && s.laneId !== undefined) statsById.set(Number(s.laneId), s);
      }
    }

    for (const [laneId, entry] of this.laneZones.entries()) {
      const st = statsById.get(laneId);
      const count = st ? Number(st.count) || 0 : 0;
      const overspeed = st ? Number(st.overspeedCount) || 0 : 0;

      if (overspeed > 0) {
        entry.material.color.setHex(0xfa4d56);
        entry.material.opacity = Math.min(0.24, 0.14 + overspeed * 0.035);
      } else if (count > 0) {
        entry.material.color.setHex(0x4589ff);
        entry.material.opacity = Math.min(0.16, 0.075 + count * 0.02);
      } else {
        entry.material.color.setHex(0x4589ff);
        entry.material.opacity = 0.02;
      }
    }
  }

  /**
   * Update pooled TLV 1 point cloud buffer in Z-up road coordinates.
   * @param {Array<Object>} points - Road-frame points [{ x, y, z, velocity, vy, isMoving }]
   * @param {boolean} [visible=true]
   * @param {boolean} [inSensorFrame=false] - Optional transform via geometry.radarToRoad
   */
  updatePointCloud(points, visible = true, inSensorFrame = false) {
    if (this._disposed || !this.pointsMesh) return;
    this.pointsMesh.visible = visible !== false;
    if (!this.pointsMesh.visible || !Array.isArray(points) || points.length === 0) {
      this.pcGeometry.setDrawRange(0, 0);
      return;
    }

    const canTransform =
      inSensorFrame && this.geometry && typeof this.geometry.radarToRoad === 'function';
    const count = Math.min(points.length, this.maxPoints);
    let out = 0;

    for (let i = 0; i < count; i++) {
      const pt = points[i];
      if (!pt) continue;

      let px = Number(pt.x);
      let py = Number(pt.y);
      let pz = Number(pt.z);
      if (!Number.isFinite(px) || !Number.isFinite(py) || !Number.isFinite(pz)) continue;

      if (canTransform) {
        const road = this.geometry.radarToRoad(px, py, pz);
        px = road.x;
        py = road.y;
        pz = road.z;
      }

      const idx = out * 3;
      this.pcPositions[idx] = px;
      this.pcPositions[idx + 1] = py;
      this.pcPositions[idx + 2] = pz;

      const vel = Number.isFinite(pt.vy) ? pt.vy : (Number.isFinite(pt.velocity) ? pt.velocity : 0);
      const isStatic = pt.isMoving === false || (pt.isMoving === undefined && Math.abs(vel) < 1.0);

      if (isStatic) {
        // Dim neutral gray for static guardrail/road clutter
        this.pcColors[idx] = 0.42;
        this.pcColors[idx + 1] = 0.45;
        this.pcColors[idx + 2] = 0.50;
      } else if (vel < 0) {
        // Approaching (-Y): Carbon Red / Amber highlight
        const t = Math.min(1, Math.abs(vel) / 30);
        this.pcColors[idx] = 0.98;
        this.pcColors[idx + 1] = 0.76 - 0.46 * t;
        this.pcColors[idx + 2] = 0.16 + 0.18 * t;
      } else {
        // Receding (+Y): Carbon Blue highlight
        const t = Math.min(1, vel / 30);
        this.pcColors[idx] = 0.27 + 0.20 * t;
        this.pcColors[idx + 1] = 0.54 + 0.14 * t;
        this.pcColors[idx + 2] = 1.0;
      }
      out++;
    }

    this.pcGeometry.setDrawRange(0, out);
    this.pcPosAttr.needsUpdate = true;
    this.pcColAttr.needsUpdate = true;
  }

  _clearInfra() {
    this.laneZones.clear();
    this.medianGroup = null;

    for (const tex of this._textures) {
      if (typeof tex.dispose === 'function') tex.dispose();
    }
    this._textures.length = 0;

    const disposeSubtree = (obj) => {
      if (obj.geometry && typeof obj.geometry.dispose === 'function') {
        obj.geometry.dispose();
      }
      if (obj.material) {
        if (Array.isArray(obj.material)) {
          obj.material.forEach((m) => m && typeof m.dispose === 'function' && m.dispose());
        } else if (typeof obj.material.dispose === 'function') {
          obj.material.dispose();
        }
      }
      if (obj.children) {
        for (const child of obj.children) disposeSubtree(child);
      }
    };

    while (this.infraGroup.children.length > 0) {
      const child = this.infraGroup.children[0];
      this.infraGroup.remove(child);
      disposeSubtree(child);
    }
  }

  dispose() {
    if (this._disposed) return;
    this._disposed = true;
    this._clearInfra();
    if (this.pcGeometry) this.pcGeometry.dispose();
    if (this.pcMaterial) this.pcMaterial.dispose();
    if (this.rootGroup && this.rootGroup.parent) {
      this.rootGroup.parent.remove(this.rootGroup);
    }
  }
}

export default HighwayScene;
