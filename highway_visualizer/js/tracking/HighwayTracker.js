/**
 * HighwayTracker.js
 *
 * Multi-vehicle highway point-cloud clustering, 2D Constant-Velocity Kalman filtering,
 * and Global Nearest Neighbor (GNN / Hungarian) data association for AWR2944P radar.
 *
 * Supports:
 * - OOB 2x44p point-cloud pipeline (TLV 1 + TLV 7): road transform, static clutter rejection,
 *   lane-aware anisotropic spatio-velocity DBSCAN, Kalman CV tracking, vehicle classification.
 * - HECR hardware track ingestion (TLV 10 / TLV 1010): direct hardware track association.
 */

import { HighwayGeometry } from './HighwayGeometry.js';

export const DEFAULT_TRACKER_OPTIONS = Object.freeze({
  minMovingSpeedMs: 1.5,
  clusterEpsXY: 2.2,
  clusterEpsVel: 2.5,
  maxCoastFrames: 6,
  minConfirmHits: 2,
  maxTrailLength: 25,
});

const GEOMETRY_CONFIG_KEYS = new Set([
  'mode',
  'oneWayDirection',
  'laneWidth',
  'medianWidth',
  'radarMountHeight',
  'radarMountX',
  'radarPitchDeg',
  'roadMinY',
  'roadMaxY',
  'speedLimitKmh',
]);

const TRACK_STATES = Object.freeze({
  TENTATIVE: 'TENTATIVE',
  ACTIVE: 'ACTIVE',
  COASTED: 'COASTED',
  DELETED: 'DELETED',
});

const BIG_ASSIGNMENT_COST = 1e6;
const MAX_GATED_COST = 1e4;

// Kalman tuning constants tuned for 10-30 Hz highway vehicle kinematics
const SIGMA_ACCEL_X = 0.55; // m/s^2 lateral maneuver process noise
const SIGMA_ACCEL_Y = 2.2; // m/s^2 longitudinal acceleration process noise
const MEAS_VAR_X = 0.16; // m^2 lateral centroid variance
const MEAS_VAR_Y = 0.45; // m^2 longitudinal centroid variance
const MEAS_VAR_VY = 0.10; // (m/s)^2 Doppler speed variance

function clampDt(dt) {
  if (!Number.isFinite(dt) || dt <= 0) return 0.05;
  return Math.max(0.005, Math.min(0.5, dt));
}

function computeMedian(values) {
  const n = values.length;
  if (n === 0) return 0;
  if (n === 1) return values[0];
  if (n === 2) return (values[0] + values[1]) * 0.5;
  const sorted = values.slice().sort((a, b) => a - b);
  const mid = n >> 1;
  return n % 2 === 1 ? sorted[mid] : (sorted[mid - 1] + sorted[mid]) * 0.5;
}

/**
 * Solve minimum-cost bipartite assignment using 1-indexed Jonker/Tarjan Hungarian algorithm.
 * Returns array of length numRows where result[r] = assignedCol (0..numCols-1) or -1.
 *
 * @param {Array<Float64Array|Array<number>>} costMatrix - numRows x numCols
 * @param {number} maxAllowedCost
 * @returns {Int32Array}
 */
function solveHungarianAssignment(costMatrix, maxAllowedCost = MAX_GATED_COST) {
  const numRows = costMatrix.length;
  const result = new Int32Array(numRows).fill(-1);
  if (numRows === 0) return result;
  const numCols = costMatrix[0].length;
  if (numCols === 0) return result;

  const n = Math.max(numRows, numCols);
  const a = Array.from({ length: n }, (_, r) => {
    const row = new Float64Array(n).fill(BIG_ASSIGNMENT_COST);
    if (r < numRows) {
      for (let c = 0; c < numCols; c++) {
        row[c] = costMatrix[r][c];
      }
    }
    return row;
  });

  const u = new Float64Array(n + 1);
  const v = new Float64Array(n + 1);
  const p = new Int32Array(n + 1);
  const way = new Int32Array(n + 1);

  for (let i = 1; i <= n; i++) {
    p[0] = i;
    let j0 = 0;
    const minv = new Float64Array(n + 1).fill(Infinity);
    const used = new Uint8Array(n + 1);

    do {
      used[j0] = 1;
      const i0 = p[j0];
      let delta = Infinity;
      let j1 = 0;

      for (let j = 1; j <= n; j++) {
        if (!used[j]) {
          const cur = a[i0 - 1][j - 1] - u[i0] - v[j];
          if (cur < minv[j]) {
            minv[j] = cur;
            way[j] = j0;
          }
          if (minv[j] < delta) {
            delta = minv[j];
            j1 = j;
          }
        }
      }

      for (let j = 0; j <= n; j++) {
        if (used[j]) {
          u[p[j]] += delta;
          v[j] -= delta;
        } else {
          minv[j] -= delta;
        }
      }
      j0 = j1;
    } while (p[j0] !== 0);

    do {
      const j1 = way[j0];
      p[j0] = p[j1];
      j0 = j1;
    } while (j0 !== 0);
  }

  for (let j = 1; j <= n; j++) {
    const r = p[j] - 1;
    const c = j - 1;
    if (r >= 0 && r < numRows && c >= 0 && c < numCols) {
      if (costMatrix[r][c] <= maxAllowedCost) {
        result[r] = c;
      }
    }
  }

  return result;
}

/**
 * Classify vehicle type from smoothed cluster bounding extents and SNR.
 */
function classifyVehicle(length, width, height, snrDb, hasSnr, pointCount) {
  if (length >= 6.8 || (length >= 5.8 && (width >= 2.15 || height >= 2.3))) {
    return 'truck';
  }
  const smallFootprint = length <= 2.6 && width <= 1.25;
  if (
    (smallFootprint && pointCount >= 4) ||
    (smallFootprint && hasSnr && snrDb < 24.5) ||
    (!hasSnr && smallFootprint && pointCount >= 3)
  ) {
    return 'motorcycle';
  }
  if (length >= 4.55 || (length >= 4.35 && height >= 1.12) || height >= 1.65 || width >= 1.95) {
    return 'suv';
  }
  return 'sedan';
}

function getClassDimensionFloor(vehicleClass) {
  switch (vehicleClass) {
    case 'motorcycle':
      return { width: 0.75, length: 2.0, height: 1.15 };
    case 'truck':
      return { width: 2.35, length: 8.5, height: 2.8 };
    case 'suv':
      return { width: 1.9, length: 4.7, height: 1.7 };
    case 'sedan':
    default:
      return { width: 1.75, length: 4.2, height: 1.42 };
  }
}

export class HighwayTracker {
  /**
   * @param {HighwayGeometry} [geometry]
   * @param {Object} [options]
   */
  constructor(geometry, options = {}) {
    this.geometry = geometry instanceof HighwayGeometry ? geometry : new HighwayGeometry(geometry || {});
    this.options = { ...DEFAULT_TRACKER_OPTIONS };
    this._tracks = [];
    this._hwTracks = [];
    this._nextTrackId = 1;
    this._totalUniqueTracked = 0;

    this.updateConfig(options);
  }

  /**
   * Update tracker options and forward any highway geometry keys to this.geometry.
   * @param {Object} [partial]
   */
  updateConfig(partial = {}) {
    if (!partial || typeof partial !== 'object') return;

    if (Number.isFinite(partial.minMovingSpeedMs) && partial.minMovingSpeedMs >= 0) {
      this.options.minMovingSpeedMs = Number(partial.minMovingSpeedMs);
    }
    if (Number.isFinite(partial.clusterEpsXY) && partial.clusterEpsXY > 0.1) {
      this.options.clusterEpsXY = Number(partial.clusterEpsXY);
    }
    if (Number.isFinite(partial.clusterEpsVel) && partial.clusterEpsVel > 0.1) {
      this.options.clusterEpsVel = Number(partial.clusterEpsVel);
    }
    if (Number.isFinite(partial.maxCoastFrames) && partial.maxCoastFrames >= 0) {
      this.options.maxCoastFrames = Math.floor(partial.maxCoastFrames);
    }
    if (Number.isFinite(partial.minConfirmHits) && partial.minConfirmHits >= 1) {
      this.options.minConfirmHits = Math.floor(partial.minConfirmHits);
    }
    if (Number.isFinite(partial.maxTrailLength) && partial.maxTrailLength >= 1) {
      this.options.maxTrailLength = Math.floor(partial.maxTrailLength);
    }

    if (this.geometry && typeof this.geometry.updateConfig === 'function') {
      const geoPatch = {};
      let hasGeoPatch = false;
      for (const key of Object.keys(partial)) {
        if (GEOMETRY_CONFIG_KEYS.has(key)) {
          geoPatch[key] = partial[key];
          hasGeoPatch = true;
        }
      }
      if (hasGeoPatch) {
        this.geometry.updateConfig(geoPatch);
      }
    }
  }

  /**
   * Reset all internal track state and counters.
   */
  reset() {
    this._tracks = [];
    this._hwTracks = [];
    this._nextTrackId = 1;
    this._totalUniqueTracked = 0;
  }

  /**
   * Process one radar frame (point cloud and/or hardware tracks).
   *
   * @param {Object} frame - FrameObject from TLVParser or mock
   * @param {number} [dt=0.05] - Frame period in seconds
   * @returns {Object} Tracking result contract
   */
  processFrame(frame, dt = 0.05) {
    const safeDt = clampDt(dt);
    const frameNumber = frame?.header?.frameNumber ?? frame?.frameNumber ?? 0;
    const timestamp = frame?.timestamp ?? Date.now();
    const rawPoints = Array.isArray(frame?.points) ? frame.points : [];
    const hwInputs = Array.isArray(frame?.hardwareTracks) ? frame.hardwareTracks : [];

    // Step 1: Transform every radar point to Road Frame, compute Doppler road speed, tag clutter
    const classifiedPoints = new Array(rawPoints.length);
    const movingIndices = [];

    for (let i = 0; i < rawPoints.length; i++) {
      const pt = rawPoints[i];
      const rx = Number(pt.x);
      const ry = Number(pt.y);
      const rz = Number(pt.z);
      const vr = Number.isFinite(pt.velocity) ? pt.velocity : 0;

      const road = this.geometry.radarToRoad(rx, ry, rz);
      const vRoad = this.geometry.radialToRoadSpeed(vr, rx, ry, rz);
      const isMoving = road.inRoad && Math.abs(vRoad) >= this.options.minMovingSpeedMs;
      const hasValidSnr = pt.snr_db != null && Number.isFinite(pt.snr_db);
      const snrDb = hasValidSnr ? pt.snr_db : Number.isFinite(pt.snr) ? pt.snr : 0;

      classifiedPoints[i] = {
        ...pt,
        radarX: rx,
        radarY: ry,
        radarZ: rz,
        x: road.x,
        y: road.y,
        z: road.z,
        vr,
        vRoad,
        range: Number.isFinite(pt.range) ? pt.range : Math.hypot(rx, ry, rz),
        snr_db: snrDb,
        laneId: road.laneId,
        inRoad: road.inRoad,
        isMoving,
        hasValidSnr: hasValidSnr || (Number.isFinite(pt.snr) && pt.snr !== 0),
        clusterTrackId: null,
      };

      if (isMoving) {
        movingIndices.push(i);
      }
    }

    let vehicles;

    if (hwInputs.length > 0) {
      // Hardware tracker path (HECR TLV 10 / 1010)
      vehicles = this._processHardwareTracks(hwInputs, safeDt);
      this._assignPointsToVehicles(classifiedPoints, movingIndices, vehicles);
    } else {
      // Point-cloud path (OOB AWR2944P TLV 1 + TLV 7)
      const clusters = this._clusterMovingPoints(classifiedPoints, movingIndices);
      this._stepKalmanTracks(clusters, classifiedPoints, safeDt);
      vehicles = this._buildSoftwareVehicles();
    }

    const { laneStats, summary } = this._computeStats(vehicles);

    // Strip internal helper field hasValidSnr from public classifiedPoints if desired, keep clean shape
    for (let i = 0; i < classifiedPoints.length; i++) {
      delete classifiedPoints[i].hasValidSnr;
    }

    return {
      frameNumber,
      timestamp,
      vehicles,
      laneStats,
      summary,
      classifiedPoints,
    };
  }

  /**
   * Step 2: Lane-aware anisotropic spatio-velocity DBSCAN clustering.
   * Isolates vehicles in adjacent lanes via strict laneId matching while allowing
   * longitudinal cohesion up to ~12m trucks along +Y.
   */
  _clusterMovingPoints(classifiedPoints, movingIndices) {
    const n = movingIndices.length;
    if (n === 0) return [];

    const epsX = this.options.clusterEpsXY;
    const epsY = Math.max(epsX * 2.4, 5.2);
    const epsV = this.options.clusterEpsVel;
    const invEpsX2 = 1.0 / (epsX * epsX);
    const invEpsY2 = 1.0 / (epsY * epsY);
    const invEpsV2 = 1.0 / (epsV * epsV);

    const visited = new Uint8Array(n);
    const clusterAssigned = new Uint8Array(n);
    const clusters = [];

    for (let i = 0; i < n; i++) {
      if (visited[i]) continue;
      visited[i] = 1;

      const seedIdx = movingIndices[i];
      const seed = classifiedPoints[seedIdx];
      const queue = [i];
      const memberPointIndices = [seedIdx];
      clusterAssigned[i] = 1;

      for (let q = 0; q < queue.length; q++) {
        const curLocal = queue[q];
        const curPt = classifiedPoints[movingIndices[curLocal]];

        for (let j = 0; j < n; j++) {
          if (clusterAssigned[j]) continue;
          const candIdx = movingIndices[j];
          const cand = classifiedPoints[candIdx];

          // Strict lane isolation prevents vehicles in adjacent lanes from merging
          if (cand.laneId !== curPt.laneId) continue;

          const dx = cand.x - curPt.x;
          const dy = cand.y - curPt.y;
          const dv = cand.vRoad - curPt.vRoad;

          const normDist2 = dx * dx * invEpsX2 + dy * dy * invEpsY2 + dv * dv * invEpsV2;
          if (normDist2 <= 1.0) {
            visited[j] = 1;
            clusterAssigned[j] = 1;
            queue.push(j);
            memberPointIndices.push(candIdx);
          }
        }
      }

      clusters.push(this._summarizeCluster(memberPointIndices, classifiedPoints, seed.laneId));
    }

    return clusters;
  }

  _summarizeCluster(pointIndices, classifiedPoints, laneId) {
    const count = pointIndices.length;
    let sumX = 0;
    let sumY = 0;
    let sumZ = 0;
    let sumVr = 0;
    let sumSnr = 0;
    let snrCount = 0;

    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;
    let minZ = Infinity;
    let maxZ = -Infinity;

    const vRoads = new Array(count);

    for (let i = 0; i < count; i++) {
      const pt = classifiedPoints[pointIndices[i]];
      sumX += pt.x;
      sumY += pt.y;
      sumZ += pt.z;
      sumVr += pt.vr;
      vRoads[i] = pt.vRoad;

      if (pt.hasValidSnr) {
        sumSnr += pt.snr_db;
        snrCount++;
      }

      if (pt.x < minX) minX = pt.x;
      if (pt.x > maxX) maxX = pt.x;
      if (pt.y < minY) minY = pt.y;
      if (pt.y > maxY) maxY = pt.y;
      if (pt.z < minZ) minZ = pt.z;
      if (pt.z > maxZ) maxZ = pt.z;
    }

    return {
      pointIndices,
      pointCount: count,
      laneId,
      x: sumX / count,
      y: sumY / count,
      z: Math.max(0, sumZ / count),
      vr: sumVr / count,
      vRoad: computeMedian(vRoads),
      snrDb: snrCount > 0 ? sumSnr / snrCount : 0,
      hasSnr: snrCount > 0,
      spanX: maxX - minX,
      spanY: maxY - minY,
      spanZ: maxZ - minZ,
    };
  }

  /**
   * Step 3: Predict Kalman states, associate clusters via two-stage GNN,
   * update tracks, manage coasting/confirmation/deletion.
   */
  _stepKalmanTracks(clusters, classifiedPoints, dt) {
    // 3a. Predict all existing tracks forward by dt
    for (let i = 0; i < this._tracks.length; i++) {
      this._predictTrack(this._tracks[i], dt);
    }

    // Partition tracks into priority Stage 1 (ACTIVE / COASTED) and Stage 2 (TENTATIVE)
    const confirmedIndices = [];
    const tentativeIndices = [];
    for (let i = 0; i < this._tracks.length; i++) {
      const trk = this._tracks[i];
      if (trk.state === TRACK_STATES.ACTIVE || trk.state === TRACK_STATES.COASTED) {
        confirmedIndices.push(i);
      } else if (trk.state === TRACK_STATES.TENTATIVE) {
        tentativeIndices.push(i);
      }
    }

    const clusterMatched = new Uint8Array(clusters.length);
    const trackMatched = new Uint8Array(this._tracks.length);

    // Stage 1 GNN: associate confirmed tracks first so tentative clutter cannot steal hits
    this._associateTrackGroup(confirmedIndices, clusters, clusterMatched, trackMatched, classifiedPoints, dt);

    // Stage 2 GNN: associate tentative tracks to remaining clusters
    this._associateTrackGroup(tentativeIndices, clusters, clusterMatched, trackMatched, classifiedPoints, dt);

    // 3b. Handle unmatched tracks (coasting or deletion)
    const roadBounds = this.geometry.getRoadBounds();
    const surviving = [];

    for (let i = 0; i < this._tracks.length; i++) {
      const trk = this._tracks[i];
      if (!trackMatched[i]) {
        trk.missedFrames++;
        if (trk.state === TRACK_STATES.TENTATIVE) {
          // Drop unconfirmed false alarms immediately on miss
          trk.state = TRACK_STATES.DELETED;
          continue;
        }
        if (trk.missedFrames > this.options.maxCoastFrames) {
          trk.state = TRACK_STATES.DELETED;
          continue;
        }
        if (trk.y < roadBounds.minY - 2.0 || trk.y > roadBounds.maxY + 2.0) {
          trk.state = TRACK_STATES.DELETED;
          continue;
        }
        trk.state = TRACK_STATES.COASTED;
        trk.isCoasted = true;
        trk.pointCount = 0;
        trk.ageFrames++;
        // Damp lateral velocity while coasting so track does not drift across lane dividers
        trk.vx *= 0.8;
        this._refreshTrackDerived(trk);
        this._appendTrail(trk);
      }

      if (trk.state !== TRACK_STATES.DELETED) {
        surviving.push(trk);
      }
    }

    // 3c. Spawn new TENTATIVE (or immediately ACTIVE if minConfirmHits <= 1) tracks for unmatched clusters
    for (let c = 0; c < clusters.length; c++) {
      if (clusterMatched[c]) continue;
      const cl = clusters[c];
      const trk = this._createTrackFromCluster(cl);
      if (trk.state === TRACK_STATES.ACTIVE) {
        for (let k = 0; k < cl.pointIndices.length; k++) {
          classifiedPoints[cl.pointIndices[k]].clusterTrackId = trk.trackId;
        }
      }
      surviving.push(trk);
    }

    this._tracks = surviving;
  }

  _predictTrack(trk, dt) {
    const dt2 = dt * dt;
    const dt3 = dt2 * dt;
    const dt4 = dt2 * dt2;

    // State transition x = F * x
    trk.x += trk.vx * dt;
    trk.y += trk.vy * dt;

    // Decoupled X block covariance: P = F*P*F' + Q
    const qx = SIGMA_ACCEL_X * SIGMA_ACCEL_X;
    const px = trk.px;
    const p00x = px[0] + dt * (px[1] + px[2]) + dt2 * px[3] + 0.25 * dt4 * qx;
    const p01x = px[1] + dt * px[3] + 0.5 * dt3 * qx;
    const p11x = px[3] + dt2 * qx;
    px[0] = p00x;
    px[1] = p01x;
    px[2] = p01x;
    px[3] = p11x;

    // Decoupled Y block covariance: P = F*P*F' + Q
    const qy = SIGMA_ACCEL_Y * SIGMA_ACCEL_Y;
    const py = trk.py;
    const p00y = py[0] + dt * (py[1] + py[2]) + dt2 * py[3] + 0.25 * dt4 * qy;
    const p01y = py[1] + dt * py[3] + 0.5 * dt3 * qy;
    const p11y = py[3] + dt2 * qy;
    py[0] = p00y;
    py[1] = p01y;
    py[2] = p01y;
    py[3] = p11y;
  }

  _associateTrackGroup(trackIndices, clusters, clusterMatched, trackMatched, classifiedPoints, dt) {
    const availableClusters = [];
    for (let c = 0; c < clusters.length; c++) {
      if (!clusterMatched[c]) availableClusters.push(c);
    }
    if (trackIndices.length === 0 || availableClusters.length === 0) return;

    const laneWidth = this.geometry.getConfig().laneWidth;
    const maxLatGate = Math.max(2.1, laneWidth * 0.65);

    const costMatrix = new Array(trackIndices.length);
    for (let r = 0; r < trackIndices.length; r++) {
      const trk = this._tracks[trackIndices[r]];
      const row = new Float64Array(availableClusters.length);
      const gateY = Math.max(4.5, 3.5 + 0.85 * trk.missedFrames) + 0.5 * trk.length;
      const gateV = Math.max(5.5, 0.35 * Math.abs(trk.vy));
      const sigX = 1.1;
      const sigY = 2.4 + 0.5 * trk.missedFrames;
      const sigV = 2.5;

      for (let c = 0; c < availableClusters.length; c++) {
        const cl = clusters[availableClusters[c]];
        const dx = Math.abs(trk.x - cl.x);
        const dy = Math.abs(trk.y - cl.y);
        const dv = Math.abs(trk.vy - cl.vRoad);

        if (dx > maxLatGate || dy > gateY || dv > gateV) {
          row[c] = BIG_ASSIGNMENT_COST;
        } else {
          const lanePenalty = trk.laneId === cl.laneId ? 0.0 : 4.0;
          row[c] =
            (dx / sigX) ** 2 +
            (dy / sigY) ** 2 +
            (dv / sigV) ** 2 +
            lanePenalty;
        }
      }
      costMatrix[r] = row;
    }

    const assignment = solveHungarianAssignment(costMatrix, MAX_GATED_COST);

    for (let r = 0; r < trackIndices.length; r++) {
      const col = assignment[r];
      if (col < 0) continue;

      const tIdx = trackIndices[r];
      const cIdx = availableClusters[col];
      const trk = this._tracks[tIdx];
      const cl = clusters[cIdx];

      trackMatched[tIdx] = 1;
      clusterMatched[cIdx] = 1;

      this._updateTrackWithCluster(trk, cl, dt);

      if (trk.state === TRACK_STATES.ACTIVE) {
        for (let k = 0; k < cl.pointIndices.length; k++) {
          classifiedPoints[cl.pointIndices[k]].clusterTrackId = trk.trackId;
        }
      }
    }
  }

  _updateTrackWithCluster(trk, cl) {
    // 1. X Kalman update with scalar z = cl.x, H = [1, 0]
    const px = trk.px;
    const sX = px[0] + MEAS_VAR_X;
    const k0x = px[0] / sX;
    const k1x = px[2] / sX;
    const innovX = cl.x - trk.x;
    trk.x += k0x * innovX;
    trk.vx += k1x * innovX;

    const p00x = (1 - k0x) * px[0];
    const p01x = (1 - k0x) * px[1];
    const p11x = px[3] - k1x * px[1];
    px[0] = p00x;
    px[1] = p01x;
    px[2] = p01x;
    px[3] = Math.max(1e-4, p11x);

    // 2. Y Kalman update with vector z = [cl.y, cl.vRoad], H = I_2
    const py = trk.py;
    const s00 = py[0] + MEAS_VAR_Y;
    const s01 = py[1];
    const s10 = py[2];
    const s11 = py[3] + MEAS_VAR_VY;
    const det = s00 * s11 - s01 * s10;
    const invDet = det > 1e-9 ? 1.0 / det : 0.0;

    // S^{-1}
    const is00 = s11 * invDet;
    const is01 = -s01 * invDet;
    const is10 = -s10 * invDet;
    const is11 = s00 * invDet;

    // K = P * S^{-1}
    const k00 = py[0] * is00 + py[1] * is10;
    const k01 = py[0] * is01 + py[1] * is11;
    const k10 = py[2] * is00 + py[3] * is10;
    const k11 = py[2] * is01 + py[3] * is11;

    const innovY = cl.y - trk.y;
    const innovVy = cl.vRoad - trk.vy;

    trk.y += k00 * innovY + k01 * innovVy;
    trk.vy += k10 * innovY + k11 * innovVy;

    // P = (I - K) * P
    const i00 = 1 - k00;
    const i01 = -k01;
    const i10 = -k10;
    const i11 = 1 - k11;
    const np00 = i00 * py[0] + i01 * py[2];
    const np01 = i00 * py[1] + i01 * py[3];
    const np10 = i10 * py[0] + i11 * py[2];
    const np11 = i10 * py[1] + i11 * py[3];
    py[0] = Math.max(1e-4, np00);
    py[1] = 0.5 * (np01 + np10);
    py[2] = py[1];
    py[3] = Math.max(1e-4, np11);

    // 3. Smooth height, dimensions, and SNR (expand rapidly on full-body returns, decay slowly on sparse frames)
    trk.z = Math.max(0, trk.z * 0.7 + cl.z * 0.3);
    if (cl.pointCount >= 3) {
      const baseAlpha = Math.min(0.35, 0.08 * cl.pointCount);
      const alphaW = cl.spanX > trk.obsWidth ? 0.55 : baseAlpha;
      const alphaL = cl.spanY > trk.obsLength ? 0.6 : baseAlpha * 0.6;
      const alphaH = cl.spanZ > trk.obsHeight ? 0.55 : baseAlpha;
      trk.obsWidth = trk.obsWidth * (1 - alphaW) + cl.spanX * alphaW;
      trk.obsLength = trk.obsLength * (1 - alphaL) + cl.spanY * alphaL;
      trk.obsHeight = trk.obsHeight * (1 - alphaH) + cl.spanZ * alphaH;
    } else {
      trk.obsWidth = Math.max(trk.obsWidth, cl.spanX);
      trk.obsLength = Math.max(trk.obsLength, cl.spanY);
      trk.obsHeight = Math.max(trk.obsHeight, cl.spanZ);
    }

    if (cl.hasSnr) {
      trk.snrDb = trk.hasSnr ? trk.snrDb * 0.75 + cl.snrDb * 0.25 : cl.snrDb;
      trk.hasSnr = true;
    }

    trk.vr = cl.vr;
    trk.pointCount = cl.pointCount;
    trk.hits++;
    trk.ageFrames++;
    trk.missedFrames = 0;
    trk.isCoasted = false;

    if (trk.state === TRACK_STATES.TENTATIVE && trk.hits >= this.options.minConfirmHits) {
      trk.state = TRACK_STATES.ACTIVE;
      if (trk.trackId === null) {
        trk.trackId = this._nextTrackId++;
        this._totalUniqueTracked++;
      }
    } else if (trk.state === TRACK_STATES.COASTED) {
      trk.state = TRACK_STATES.ACTIVE;
    }

    this._refreshTrackDerived(trk, cl.laneId);
    this._appendTrail(trk);
  }

  _createTrackFromCluster(cl) {
    const initialClass = classifyVehicle(
      cl.spanY,
      cl.spanX,
      cl.spanZ,
      cl.snrDb,
      cl.hasSnr,
      cl.pointCount
    );
    const floor = getClassDimensionFloor(initialClass);
    const immediateConfirm = this.options.minConfirmHits <= 1;
    const trackId = immediateConfirm ? this._nextTrackId++ : null;
    if (immediateConfirm) {
      this._totalUniqueTracked++;
    }

    const trk = {
      trackId,
      state: immediateConfirm ? TRACK_STATES.ACTIVE : TRACK_STATES.TENTATIVE,
      x: cl.x,
      y: cl.y,
      z: Math.max(0, cl.z),
      vx: 0,
      vy: cl.vRoad,
      vr: cl.vr,
      px: new Float64Array([1.0, 0.0, 0.0, 2.0]),
      py: new Float64Array([1.0, 0.0, 0.0, 1.5]),
      laneId: cl.laneId,
      obsWidth: cl.pointCount >= 3 ? Math.max(cl.spanX, 0.5) : floor.width,
      obsLength: cl.pointCount >= 3 ? Math.max(cl.spanY, 1.5) : floor.length,
      obsHeight: cl.pointCount >= 3 ? Math.max(cl.spanZ, 0.8) : floor.height,
      width: floor.width,
      length: floor.length,
      height: floor.height,
      vehicleClass: initialClass,
      snrDb: cl.snrDb,
      hasSnr: cl.hasSnr,
      pointCount: cl.pointCount,
      hits: 1,
      missedFrames: 0,
      ageFrames: 1,
      isCoasted: false,
      source: 'point_cloud',
      trail: [{ x: cl.x, y: cl.y, z: Math.max(0, cl.z) }],
    };

    this._refreshTrackDerived(trk, cl.laneId);
    return trk;
  }

  _refreshTrackDerived(trk, fallbackLaneId = null) {
    const mappedLane = this.geometry.getLaneForX(trk.x);
    if (mappedLane !== null) {
      trk.laneId = mappedLane;
    } else if (fallbackLaneId !== null) {
      trk.laneId = fallbackLaneId;
    } else if (trk.laneId === null) {
      const nearest = this.geometry.getNearestLane(trk.x);
      trk.laneId = nearest ? nearest.laneId : 1;
    }

    const cls = classifyVehicle(
      trk.obsLength,
      trk.obsWidth,
      trk.obsHeight,
      trk.snrDb,
      trk.hasSnr,
      Math.max(trk.pointCount, trk.hits >= 2 ? 3 : trk.pointCount)
    );
    const floor = getClassDimensionFloor(cls);
    trk.vehicleClass = cls;
    trk.width = Math.max(trk.obsWidth, floor.width);
    trk.length = Math.max(trk.obsLength, floor.length);
    trk.height = Math.max(trk.obsHeight, floor.height);

    if (trk.isCoasted) {
      const radarPos = this.geometry.roadToRadar(trk.x, trk.y, trk.z);
      const r = Math.hypot(radarPos.x, radarPos.y, radarPos.z);
      trk.vr = r > 1e-4 ? (radarPos.x * trk.vx + radarPos.y * trk.vy) / r : trk.vy;
    }
  }

  _appendTrail(trk) {
    trk.trail.push({ x: trk.x, y: trk.y, z: trk.z });
    if (trk.trail.length > this.options.maxTrailLength) {
      trk.trail.shift();
    }
  }

  _buildSoftwareVehicles() {
    const cfg = this.geometry.getConfig();
    const lanes = this.geometry.getLanes();
    const out = [];

    for (let i = 0; i < this._tracks.length; i++) {
      const trk = this._tracks[i];
      if (trk.state !== TRACK_STATES.ACTIVE && trk.state !== TRACK_STATES.COASTED) continue;
      if (trk.trackId === null) continue;

      const laneObj = lanes[trk.laneId - 1];
      const speedMs = Math.hypot(trk.vx, trk.vy);
      const speedKmh = speedMs * 3.6;
      const direction =
        trk.vy < -0.1 ? 'approaching' : trk.vy > 0.1 ? 'receding' : laneObj?.direction || 'approaching';
      const range = Math.hypot(
        trk.x - cfg.radarMountX,
        trk.y,
        trk.z - cfg.radarMountHeight
      );

      out.push({
        trackId: trk.trackId,
        laneId: trk.laneId,
        vehicleClass: trk.vehicleClass,
        x: trk.x,
        y: trk.y,
        z: trk.z,
        vx: trk.vx,
        vy: trk.vy,
        vr: trk.vr,
        speedMs,
        speedKmh,
        direction,
        width: trk.width,
        length: trk.length,
        height: trk.height,
        range,
        snrDb: trk.snrDb,
        pointCount: trk.pointCount,
        isOverspeed: speedKmh > cfg.speedLimitKmh,
        isCoasted: trk.isCoasted,
        ageFrames: trk.ageFrames,
        source: 'point_cloud',
        trail: trk.trail.map((p) => ({ ...p })),
      });
    }

    out.sort((a, b) => a.trackId - b.trackId);
    return out;
  }

  /**
   * Ingest HECR TLV 10 / TLV 1010 hardware tracks directly.
   */
  _processHardwareTracks(hwInputs, dt) {
    const cfg = this.geometry.getConfig();
    const pitchRad = (cfg.radarPitchDeg * Math.PI) / 180.0;
    const cosPitch = Math.cos(pitchRad);
    const sinPitch = Math.sin(pitchRad);

    // Predict existing hardware tracks for association fallback
    for (let i = 0; i < this._hwTracks.length; i++) {
      this._hwTracks[i].x += this._hwTracks[i].vx * dt;
      this._hwTracks[i].y += this._hwTracks[i].vy * dt;
    }

    const matchedHwTrack = new Uint8Array(this._hwTracks.length);
    const nextHwTracks = [];
    const vehicles = [];
    const lanes = this.geometry.getLanes();

    for (let i = 0; i < hwInputs.length; i++) {
      const hw = hwInputs[i];
      if (!hw || !Number.isFinite(hw.x) || !Number.isFinite(hw.y)) continue;

      const hz = Number.isFinite(hw.z) ? hw.z : -cfg.radarMountHeight + 0.75;
      const road = this.geometry.radarToRoad(hw.x, hw.y, hz);
      const vxRaw = Number.isFinite(hw.vx) ? hw.vx : 0;
      const vyRaw = Number.isFinite(hw.vy) ? hw.vy : 0;
      const vzRaw = Number.isFinite(hw.vz) ? hw.vz : 0;

      const vxRoad = vxRaw;
      const vyRoad = vyRaw * cosPitch + vzRaw * sinPitch;
      const zRoad = Math.max(0, road.z);

      const laneId =
        road.laneId !== null ? road.laneId : this.geometry.getNearestLane(road.x)?.laneId ?? 1;
      if (road.y < cfg.roadMinY - 2.0 || road.y > cfg.roadMaxY + 2.0) continue;

      const rawId = Number.isInteger(hw.tid)
        ? hw.tid
        : Number.isInteger(hw.trackId)
          ? hw.trackId
          : Number.isInteger(hw.id)
            ? hw.id
            : null;

      // Match existing hardware track by explicit ID (if spatially plausible) or nearest neighbor
      let matchedIdx = -1;
      if (rawId !== null) {
        for (let k = 0; k < this._hwTracks.length; k++) {
          if (matchedHwTrack[k]) continue;
          const prev = this._hwTracks[k];
          if (prev.rawId === rawId && Math.hypot(prev.x - road.x, prev.y - road.y) <= 10.0) {
            matchedIdx = k;
            break;
          }
        }
      }
      if (matchedIdx < 0) {
        let bestDist = 4.5;
        for (let k = 0; k < this._hwTracks.length; k++) {
          if (matchedHwTrack[k]) continue;
          const prev = this._hwTracks[k];
          const d = Math.hypot(prev.x - road.x, prev.y - road.y);
          if (d < bestDist) {
            bestDist = d;
            matchedIdx = k;
          }
        }
      }

      let trackEntry;
      if (matchedIdx >= 0) {
        matchedHwTrack[matchedIdx] = 1;
        const prev = this._hwTracks[matchedIdx];
        trackEntry = {
          trackId: prev.trackId,
          rawId: rawId ?? prev.rawId,
          x: road.x,
          y: road.y,
          z: zRoad,
          vx: vxRoad,
          vy: vyRoad,
          ageFrames: prev.ageFrames + 1,
          trail: prev.trail,
        };
      } else {
        let newId;
        if (rawId !== null && rawId > 0 && !this._hwTracks.some((t) => t.trackId === rawId)) {
          newId = rawId;
          this._nextTrackId = Math.max(this._nextTrackId, newId + 1);
        } else {
          newId = this._nextTrackId++;
        }
        this._totalUniqueTracked++;
        trackEntry = {
          trackId: newId,
          rawId,
          x: road.x,
          y: road.y,
          z: zRoad,
          vx: vxRoad,
          vy: vyRoad,
          ageFrames: 1,
          trail: [],
        };
      }

      trackEntry.trail.push({ x: road.x, y: road.y, z: zRoad });
      if (trackEntry.trail.length > this.options.maxTrailLength) {
        trackEntry.trail.shift();
      }
      nextHwTracks.push(trackEntry);

      const speedMs = Math.hypot(vxRoad, vyRoad);
      const speedKmh = speedMs * 3.6;
      const range = Math.hypot(hw.x, hw.y, hz);
      const vr = range > 1e-4 ? (hw.x * vxRaw + hw.y * vyRaw + hz * vzRaw) / range : vyRaw;
      const laneObj = lanes[laneId - 1];
      const direction =
        vyRoad < -0.1 ? 'approaching' : vyRoad > 0.1 ? 'receding' : laneObj?.direction || 'approaching';

      const width = Number.isFinite(hw.width) && hw.width > 0 ? hw.width : 1.85;
      const length = Number.isFinite(hw.length) && hw.length > 0 ? hw.length : 4.4;
      const height = Number.isFinite(hw.height) && hw.height > 0 ? hw.height : 1.5;
      const vehicleClass = hw.vehicleClass || classifyVehicle(length, width, height, 30, false, 5);

      vehicles.push({
        trackId: trackEntry.trackId,
        laneId,
        vehicleClass,
        x: road.x,
        y: road.y,
        z: zRoad,
        vx: vxRoad,
        vy: vyRoad,
        vr,
        speedMs,
        speedKmh,
        direction,
        width,
        length,
        height,
        range,
        snrDb: Number.isFinite(hw.snrDb) ? hw.snrDb : 0,
        pointCount: Number.isFinite(hw.pointCount) ? hw.pointCount : 0,
        isOverspeed: speedKmh > cfg.speedLimitKmh,
        isCoasted: false,
        ageFrames: trackEntry.ageFrames,
        source: 'hardware_tlv',
        trail: trackEntry.trail.map((p) => ({ ...p })),
      });
    }

    this._hwTracks = nextHwTracks;
    vehicles.sort((a, b) => a.trackId - b.trackId);
    return vehicles;
  }

  _assignPointsToVehicles(classifiedPoints, movingIndices, vehicles) {
    for (let i = 0; i < movingIndices.length; i++) {
      const pt = classifiedPoints[movingIndices[i]];
      let bestId = null;
      let bestDist = Infinity;
      for (let v = 0; v < vehicles.length; v++) {
        const veh = vehicles[v];
        if (veh.laneId !== pt.laneId) continue;
        const dx = Math.abs(pt.x - veh.x);
        const dy = Math.abs(pt.y - veh.y);
        if (dx <= veh.width * 0.75 + 0.5 && dy <= veh.length * 0.65 + 1.0) {
          const d = dx + dy;
          if (d < bestDist) {
            bestDist = d;
            bestId = veh.trackId;
          }
        }
      }
      pt.clusterTrackId = bestId;
    }
  }

  _computeStats(vehicles) {
    const lanes = this.geometry.getLanes();
    const laneStats = lanes.map((lane) => ({
      laneId: lane.laneId,
      count: 0,
      avgSpeedKmh: 0,
      maxSpeedKmh: 0,
      overspeedCount: 0,
      direction: lane.direction,
    }));

    const laneSpeedSums = [0, 0, 0, 0];
    let totalSpeedSum = 0;
    let maxSpeedKmh = 0;
    let overspeedCount = 0;

    for (let i = 0; i < vehicles.length; i++) {
      const v = vehicles[i];
      const idx = v.laneId - 1;
      if (idx >= 0 && idx < 4) {
        const ls = laneStats[idx];
        ls.count++;
        laneSpeedSums[idx] += v.speedKmh;
        if (v.speedKmh > ls.maxSpeedKmh) ls.maxSpeedKmh = v.speedKmh;
        if (v.isOverspeed) ls.overspeedCount++;
      }

      totalSpeedSum += v.speedKmh;
      if (v.speedKmh > maxSpeedKmh) maxSpeedKmh = v.speedKmh;
      if (v.isOverspeed) overspeedCount++;
    }

    for (let i = 0; i < 4; i++) {
      if (laneStats[i].count > 0) {
        laneStats[i].avgSpeedKmh = laneSpeedSums[i] / laneStats[i].count;
      }
    }

    const activeCount = vehicles.length;
    const summary = {
      activeCount,
      avgSpeedKmh: activeCount > 0 ? totalSpeedSum / activeCount : 0,
      maxSpeedKmh,
      overspeedCount,
      totalUniqueTracked: this._totalUniqueTracked,
    };

    return { laneStats, summary };
  }
}

export default HighwayTracker;
