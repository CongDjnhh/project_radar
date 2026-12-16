/**
 * AWR2944HighwayMock.js
 *
 * Physics-consistent 4-lane highway radar target and AWR2944P OOB binary UART
 * packet generator. Emits exact TI mmWave SDK 4.7.2.1 OOB frames (40B header,
 * platform = 0x2944, 32-byte segment padding, TLV 1/7/6/9, optional TLV 2/3/10)
 * in radar sensor coordinates so packets traverse PacketSyncBuffer -> TLVParser
 * identically to live AWR2944PEVM hardware.
 *
 * Compatible with Browser ES Modules and Node 24+.
 */

import { MAGIC_WORD, HEADER_SIZE, SEGMENT_LEN } from './PacketSyncBuffer.js';
import { TLV_HEADER_SIZE, TLV_TYPES } from './TLVParser.js';

export const AWR2944_PLATFORM = 0x2944;
export const AWR2944_SDK_VERSION = 0x04070201; // SDK 4.7.2.1

const VALID_SCENARIOS = new Set(['normal', 'rush_hour', 'overspeed', 'mixed_vehicles']);

const VEHICLE_SPECS = Object.freeze({
  motorcycle: { width: 0.85, length: 2.1, height: 1.32, pointCount: 5, snrDb: 22.0 },
  sedan: { width: 1.85, length: 4.5, height: 1.48, pointCount: 9, snrDb: 30.5 },
  suv: { width: 2.02, length: 4.9, height: 1.78, pointCount: 11, snrDb: 33.5 },
  truck: { width: 2.48, length: 10.6, height: 3.45, pointCount: 16, snrDb: 40.5 },
});

function createPrng(seed = 0x2944a110) {
  let a = seed >>> 0;
  return function nextRand() {
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function gaussianNoise(rand, mean = 0, stdDev = 1) {
  let u1 = rand();
  while (u1 <= 1e-12) u1 = rand();
  const u2 = rand();
  const z0 = Math.sqrt(-2.0 * Math.log(u1)) * Math.cos(2.0 * Math.PI * u2);
  return mean + z0 * stdDev;
}

function clamp(v, min, max) {
  return Math.max(min, Math.min(max, v));
}

function normalizeScenario(name) {
  const key = String(name || 'normal')
    .trim()
    .toLowerCase()
    .replace(/-/g, '_');
  if (key === 'mixed') return 'mixed_vehicles';
  if (!VALID_SCENARIOS.has(key)) {
    throw new Error(
      `Unsupported scenario "${name}". Expected one of: ${Array.from(VALID_SCENARIOS).join(', ')}`
    );
  }
  return key;
}

export class AWR2944HighwayMock {
  /**
   * @param {Object} [options={}]
   */
  constructor(options = {}) {
    this.fps = clamp(Number(options.fps) || 20, 1, 60);
    this.scenario = normalizeScenario(options.scenario || 'normal');
    this.config = {
      highwayMode: options.highwayMode || options.mode || 'bidirectional',
      oneWayDirection: options.oneWayDirection || 'approaching',
      laneWidth: Number(options.laneWidth) > 0 ? Number(options.laneWidth) : 3.75,
      medianWidth: Number(options.medianWidth) >= 0 ? Number(options.medianWidth) : 1.5,
      radarMountHeight:
        Number(options.radarMountHeight) >= 0 ? Number(options.radarMountHeight) : 5.5,
      radarMountX: Number.isFinite(Number(options.radarMountX)) ? Number(options.radarMountX) : 0.0,
      radarPitchDeg: Number.isFinite(Number(options.radarPitchDeg))
        ? Number(options.radarPitchDeg)
        : 0.0,
      roadMinY: Number.isFinite(Number(options.roadMinY)) ? Number(options.roadMinY) : 5.0,
      roadMaxY: Number.isFinite(Number(options.roadMaxY)) ? Number(options.roadMaxY) : 160.0,
      speedLimitKmh: Number(options.speedLimitKmh) > 0 ? Number(options.speedLimitKmh) : 100,
    };
    this.includeProfiles = Boolean(options.includeProfiles);
    this.includeHardwareTrackerTlv = Boolean(options.includeHardwareTrackerTlv);
    this._seed = Number.isInteger(options.seed) ? options.seed : 0x2944a110;

    this.time = 0.0;
    this.frameNumber = 0;
    this._nextVehicleId = 1;
    this._vehicles = [];
    this._rand = createPrng(this._seed);
    this._timerId = null;
    this._isRunning = false;
    this._onBytes = null;

    this.reset();
  }

  _getLanes() {
    const w = this.config.laneWidth;
    if (this.config.highwayMode === 'oneway') {
      const dir = this.config.oneWayDirection === 'receding' ? 'receding' : 'approaching';
      return [
        { laneId: 1, centerX: -1.5 * w, direction: dir },
        { laneId: 2, centerX: -0.5 * w, direction: dir },
        { laneId: 3, centerX: 0.5 * w, direction: dir },
        { laneId: 4, centerX: 1.5 * w, direction: dir },
      ];
    }

    const halfMedian = this.config.medianWidth * 0.5;
    return [
      { laneId: 1, centerX: -(halfMedian + 1.5 * w), direction: 'approaching' },
      { laneId: 2, centerX: -(halfMedian + 0.5 * w), direction: 'approaching' },
      { laneId: 3, centerX: halfMedian + 0.5 * w, direction: 'receding' },
      { laneId: 4, centerX: halfMedian + 1.5 * w, direction: 'receding' },
    ];
  }

  _pickClassForScenario(laneId, slotIdx) {
    if (this.scenario === 'mixed_vehicles') {
      const cycle = ['truck', 'sedan', 'suv', 'motorcycle'];
      return cycle[(laneId + slotIdx) % cycle.length];
    }
    if (this.scenario === 'overspeed') {
      if (laneId === 2 || laneId === 3) {
        return slotIdx % 2 === 0 ? 'sedan' : 'motorcycle';
      }
      return slotIdx % 2 === 0 ? 'suv' : 'sedan';
    }
    if (this.scenario === 'rush_hour') {
      const mix = ['sedan', 'suv', 'truck', 'sedan', 'motorcycle'];
      return mix[(laneId * 2 + slotIdx) % mix.length];
    }
    // 'normal'
    if (laneId === 1 && slotIdx === 0) return 'truck';
    if (laneId === 4 && slotIdx === 1) return 'suv';
    if (laneId === 3 && slotIdx === 1) return 'motorcycle';
    return slotIdx % 2 === 0 ? 'sedan' : 'suv';
  }

  _pickTargetSpeedKmh(vehicleClass, laneId, slotIdx) {
    const limit = this.config.speedLimitKmh;
    if (this.scenario === 'overspeed') {
      // Half of traffic exceeds limit clearly for alert verification; outer lanes stay near limit.
      if ((laneId === 2 || laneId === 3) && slotIdx === 0) {
        return limit + 18 + this._rand() * 24;
      }
      if (vehicleClass === 'motorcycle' && slotIdx === 0) {
        return limit + 25 + this._rand() * 15;
      }
      return clamp(limit * (0.85 + this._rand() * 0.12), 65, limit - 2);
    }
    if (this.scenario === 'rush_hour') {
      const base = vehicleClass === 'truck' ? 42 : vehicleClass === 'motorcycle' ? 58 : 48;
      return base + this._rand() * 16;
    }
    if (this.scenario === 'mixed_vehicles') {
      if (vehicleClass === 'truck') return clamp(72 + this._rand() * 12, 55, limit - 5);
      if (vehicleClass === 'motorcycle') return clamp(88 + this._rand() * 18, 65, limit + 12);
      return clamp(78 + this._rand() * 18, 60, limit - 2);
    }
    // 'normal'
    if (vehicleClass === 'truck') return clamp(76 + this._rand() * 10, 60, limit - 10);
    if (vehicleClass === 'motorcycle') return clamp(86 + this._rand() * 10, 65, limit - 2);
    return clamp(78 + this._rand() * 18, 65, limit - 2);
  }

  _spawnVehicle(lane, y, slotIdx) {
    const vehicleClass = this._pickClassForScenario(lane.laneId, slotIdx);
    const spec = VEHICLE_SPECS[vehicleClass];
    const speedKmh = this._pickTargetSpeedKmh(vehicleClass, lane.laneId, slotIdx);
    const speedMs = speedKmh / 3.6;
    const sign = lane.direction === 'approaching' ? -1 : 1;

    return {
      id: this._nextVehicleId++,
      laneId: lane.laneId,
      vehicleClass,
      laneOffsetX: (this._rand() - 0.5) * 0.25,
      x: lane.centerX,
      y,
      z: spec.height * 0.5,
      vx: 0,
      vy: sign * speedMs,
      targetSpeedMs: speedMs,
      speedKmh,
      width: spec.width,
      length: spec.length,
      height: spec.height,
      phase: this._rand() * Math.PI * 2,
    };
  }

  _populateScenarioVehicles() {
    this._vehicles = [];
    const lanes = this._getLanes();
    const minY = this.config.roadMinY + 12;
    const maxY = this.config.roadMaxY - 14;
    const span = Math.max(40, maxY - minY);

    const perLaneCount =
      this.scenario === 'rush_hour' ? 3 : this.scenario === 'mixed_vehicles' ? 2 : 2;

    for (const lane of lanes) {
      const step = span / perLaneCount;
      for (let slot = 0; slot < perLaneCount; slot++) {
        // Stagger initial positions across lanes so vehicles never spawn side-by-side in lockstep.
        const laneJitter = ((lane.laneId - 1) * 11 + this._rand() * 12) % (step * 0.65);
        const y = clamp(minY + slot * step + laneJitter + 4, minY, maxY);
        const veh = this._spawnVehicle(lane, y, slot);
        veh.x = lane.centerX + veh.laneOffsetX;
        this._vehicles.push(veh);
      }
    }
  }

  setScenario(name) {
    this.scenario = normalizeScenario(name);
    this._populateScenarioVehicles();
  }

  setHighwayConfig(cfg = {}) {
    if (!cfg || typeof cfg !== 'object') return;
    const nextMode = cfg.highwayMode ?? cfg.mode;
    if (nextMode === 'bidirectional' || nextMode === 'oneway') {
      this.config.highwayMode = nextMode;
    }
    if (cfg.oneWayDirection === 'approaching' || cfg.oneWayDirection === 'receding') {
      this.config.oneWayDirection = cfg.oneWayDirection;
    }
    if (Number.isFinite(Number(cfg.laneWidth)) && Number(cfg.laneWidth) > 0) {
      this.config.laneWidth = Number(cfg.laneWidth);
    }
    if (Number.isFinite(Number(cfg.medianWidth)) && Number(cfg.medianWidth) >= 0) {
      this.config.medianWidth = Number(cfg.medianWidth);
    }
    if (Number.isFinite(Number(cfg.radarMountHeight)) && Number(cfg.radarMountHeight) >= 0) {
      this.config.radarMountHeight = Number(cfg.radarMountHeight);
    }
    if (Number.isFinite(Number(cfg.radarMountX))) {
      this.config.radarMountX = Number(cfg.radarMountX);
    }
    if (Number.isFinite(Number(cfg.radarPitchDeg))) {
      this.config.radarPitchDeg = Number(cfg.radarPitchDeg);
    }
    if (Number.isFinite(Number(cfg.roadMinY))) {
      this.config.roadMinY = Number(cfg.roadMinY);
    }
    if (Number.isFinite(Number(cfg.roadMaxY))) {
      this.config.roadMaxY = Number(cfg.roadMaxY);
    }
    if (Number.isFinite(Number(cfg.speedLimitKmh)) && Number(cfg.speedLimitKmh) > 0) {
      this.config.speedLimitKmh = Number(cfg.speedLimitKmh);
    }
    if (cfg.includeProfiles !== undefined) {
      this.includeProfiles = Boolean(cfg.includeProfiles);
    }
    if (cfg.includeHardwareTrackerTlv !== undefined) {
      this.includeHardwareTrackerTlv = Boolean(cfg.includeHardwareTrackerTlv);
    }

    // Re-align active vehicles seamlessly to the updated lane geometry and driving directions.
    const lanesById = new Map(this._getLanes().map(l => [l.laneId, l]));
    for (const v of this._vehicles) {
      const lane = lanesById.get(v.laneId);
      if (!lane) continue;
      v.x = lane.centerX + (v.laneOffsetX || 0);
      const sign = lane.direction === 'approaching' ? -1 : 1;
      const mag = Math.abs(v.vy) || v.targetSpeedMs;
      v.vy = sign * mag;
    }
  }

  setFps(fps) {
    const val = Number(fps);
    if (!Number.isFinite(val) || val <= 0) return;
    this.fps = clamp(val, 1, 60);
    if (this._isRunning) {
      const cb = this._onBytes;
      this.stop();
      this.start(cb);
    }
  }

  reset() {
    this.time = 0.0;
    this.frameNumber = 0;
    this._nextVehicleId = 1;
    this._rand = createPrng(this._seed);
    this._populateScenarioVehicles();
  }

  _advanceVehicles(dt) {
    if (dt <= 0) return;
    this.time += dt;

    const lanes = this._getLanes();
    const lanesById = new Map(lanes.map(l => [l.laneId, l]));
    const minY = this.config.roadMinY + 3.0;
    const maxY = this.config.roadMaxY - 5.0;

    // Maintain safe longitudinal headway within each lane so scatter clouds never merge.
    for (const lane of lanes) {
      const laneVehicles = this._vehicles.filter(v => v.laneId === lane.laneId);
      const dirSign = lane.direction === 'approaching' ? -1 : 1;
      laneVehicles.sort((a, b) => (dirSign < 0 ? a.y - b.y : b.y - a.y));

      for (let i = 0; i < laneVehicles.length; i++) {
        const veh = laneVehicles[i];
        let desiredSpeedMs = veh.targetSpeedMs;

        if (i > 0) {
          const leader = laneVehicles[i - 1];
          const gap = Math.abs(leader.y - veh.y) - (leader.length + veh.length) * 0.5;
          const safeGap = this.scenario === 'rush_hour' ? 14.0 : 22.0;
          if (gap < safeGap) {
            desiredSpeedMs = Math.min(desiredSpeedMs, Math.abs(leader.vy) * 0.9);
          }
        }

        const currentSpeed = Math.abs(veh.vy);
        const nextSpeed = currentSpeed + (desiredSpeedMs - currentSpeed) * Math.min(1.0, dt * 2.5);
        veh.vy = dirSign * nextSpeed;
        veh.speedKmh = nextSpeed * 3.6;

        const sway = Math.sin(this.time * 0.8 + veh.phase) * 0.06;
        const nextX = lane.centerX + (veh.laneOffsetX || 0) + sway;
        veh.vx = (nextX - veh.x) / dt;
        veh.x = nextX;
        veh.y += veh.vy * dt;
      }
    }

    // Respawn vehicles that exit the monitored highway segment.
    for (let i = 0; i < this._vehicles.length; i++) {
      const v = this._vehicles[i];
      const lane = lanesById.get(v.laneId);
      if (!lane) continue;
      const outLow = lane.direction === 'approaching' && v.y < minY;
      const outHigh = lane.direction === 'receding' && v.y > maxY;
      if (outLow || outHigh) {
        const sameLane = this._vehicles.filter(other => other.laneId === v.laneId && other !== v);
        let spawnY = lane.direction === 'approaching' ? maxY - 2.0 : minY + 2.0;
        if (sameLane.length > 0) {
          if (lane.direction === 'approaching') {
            const furthest = Math.max(...sameLane.map(o => o.y + o.length * 0.5));
            spawnY = Math.max(spawnY, furthest + 24.0);
          } else {
            const nearest = Math.min(...sameLane.map(o => o.y - o.length * 0.5));
            spawnY = Math.min(spawnY, nearest - 24.0);
          }
        }
        spawnY = clamp(spawnY, minY + 1.0, maxY - 1.0);
        const fresh = this._spawnVehicle(lane, spawnY, i);
        fresh.x = lane.centerX + fresh.laneOffsetX;
        this._vehicles[i] = fresh;
      }
    }
  }

  _roadToSensorPoint(xRoad, yRoad, zRoad, vxRoad, vyRoad, vzRoad = 0) {
    const pitchRad = (this.config.radarPitchDeg * Math.PI) / 180.0;
    const cosP = Math.cos(pitchRad);
    const sinP = Math.sin(pitchRad);

    const dx = xRoad - this.config.radarMountX;
    const dy = yRoad;
    const dz = zRoad - this.config.radarMountHeight;

    const x = dx;
    const y = dy * cosP - dz * sinP;
    const z = dy * sinP + dz * cosP;

    const vx = vxRoad;
    const vy = vyRoad * cosP - vzRoad * sinP;
    const vz = vyRoad * sinP + vzRoad * cosP;

    const range = Math.hypot(x, y, z);
    const vr = range > 1e-6 ? (x * vx + y * vy + z * vz) / range : vy;

    return { x, y, z, vx, vy, vz, vr };
  }

  _generateRadarPoints(groundTruth) {
    const points = [];

    for (const v of groundTruth) {
      const spec = VEHICLE_SPECS[v.vehicleClass] || VEHICLE_SPECS.sedan;
      const n = spec.pointCount;
      const halfL = v.length * 0.48;
      const halfW = v.width * 0.4;

      for (let i = 0; i < n; i++) {
        // Uniformly span vehicle length so long trucks stay below DBSCAN longitudinal epsilon.
        const frac = n > 1 ? i / (n - 1) - 0.5 : 0;
        const dy = frac * 2.0 * halfL + clamp(gaussianNoise(this._rand, 0, 0.14), -0.35, 0.35);
        const dx = clamp(gaussianNoise(this._rand, 0, halfW * 0.45), -halfW, halfW);
        const dz = 0.28 + (i % 3) * (v.height * 0.28) + this._rand() * 0.15;

        const pxRoad = v.x + dx;
        const pyRoad = clamp(v.y + dy, 1.0, this.config.roadMaxY + 10.0);
        const pzRoad = clamp(dz, 0.2, v.height);

        const s = this._roadToSensorPoint(pxRoad, pyRoad, pzRoad, v.vx, v.vy, 0);
        const microDoppler = clamp(gaussianNoise(this._rand, 0, 0.08), -0.2, 0.2);

        const rangeAtten = Math.max(0, (Math.hypot(s.x, s.y, s.z) - 25.0) * 0.06);
        const snrDb = clamp(
          spec.snrDb - rangeAtten + gaussianNoise(this._rand, 0, 1.4),
          10.0,
          55.0
        );
        const noiseDb = 84.0 + gaussianNoise(this._rand, 0, 0.8);

        points.push({
          x: s.x,
          y: s.y,
          z: s.z,
          velocity: s.vr + microDoppler,
          snrDb,
          noiseDb,
        });
      }
    }

    // Add realistic stationary roadside clutter (guardrails/posts) for clutter-rejection testing.
    const halfRoad =
      this.config.highwayMode === 'bidirectional'
        ? this.config.medianWidth * 0.5 + 2.0 * this.config.laneWidth
        : 2.0 * this.config.laneWidth;
    const clutterAnchors = [
      { x: -(halfRoad + 1.15), y: 24.0, z: 0.9 },
      { x: halfRoad + 1.15, y: 48.0, z: 0.95 },
      { x: -(halfRoad + 1.2), y: 82.0, z: 1.05 },
      { x: halfRoad + 1.1, y: 112.0, z: 0.85 },
    ];
    if (this.config.highwayMode === 'bidirectional') {
      clutterAnchors.push({ x: 0.0, y: 36.0, z: 0.75 });
      clutterAnchors.push({ x: 0.0, y: 96.0, z: 0.75 });
    }

    for (const c of clutterAnchors) {
      const s = this._roadToSensorPoint(
        c.x + gaussianNoise(this._rand, 0, 0.04),
        c.y + gaussianNoise(this._rand, 0, 0.06),
        c.z,
        0,
        0,
        0
      );
      points.push({
        x: s.x,
        y: s.y,
        z: s.z,
        velocity: clamp(gaussianNoise(this._rand, 0, 0.04), -0.1, 0.1),
        snrDb: 13.5 + this._rand() * 3.0,
        noiseDb: 84.5 + gaussianNoise(this._rand, 0, 0.6),
      });
    }

    return points;
  }

  _encodeTlv(type, payloadBytes) {
    const tlv = new Uint8Array(TLV_HEADER_SIZE + payloadBytes.byteLength);
    const view = new DataView(tlv.buffer);
    view.setUint32(0, type, true);
    view.setUint32(4, payloadBytes.byteLength, true);
    tlv.set(payloadBytes, TLV_HEADER_SIZE);
    return tlv;
  }

  _buildPacketBytes(points, groundTruth) {
    const tlvs = [];

    if (points.length > 0) {
      // TLV 1: DPIF_PointCloudCartesian (16B/point)
      const ptPayload = new Uint8Array(points.length * 16);
      const pView = new DataView(ptPayload.buffer);
      const sidePayload = new Uint8Array(points.length * 4);
      const sView = new DataView(sidePayload.buffer);

      for (let i = 0; i < points.length; i++) {
        const pt = points[i];
        const pOff = i * 16;
        pView.setFloat32(pOff + 0, pt.x, true);
        pView.setFloat32(pOff + 4, pt.y, true);
        pView.setFloat32(pOff + 8, pt.z, true);
        pView.setFloat32(pOff + 12, pt.velocity, true);

        const sOff = i * 4;
        sView.setInt16(sOff + 0, Math.round(pt.snrDb * 10.0), true);
        sView.setInt16(sOff + 2, Math.round(pt.noiseDb * 10.0), true);
      }

      tlvs.push(this._encodeTlv(TLV_TYPES.DETECTED_POINTS, ptPayload));
      tlvs.push(this._encodeTlv(TLV_TYPES.DETECTED_POINTS_SIDE_INFO, sidePayload));
    }

    if (this.includeProfiles) {
      const numBins = 256;
      const rangePayload = new Uint8Array(numBins * 2);
      const noisePayload = new Uint8Array(numBins * 2);
      const rView = new DataView(rangePayload.buffer);
      const nView = new DataView(noisePayload.buffer);

      for (let b = 0; b < numBins; b++) {
        const binRange = (b / (numBins - 1)) * this.config.roadMaxY;
        const noiseDb = 24.0 + 1.2 * Math.sin(b * 0.25 + this.time * 1.5);
        let sigDb = noiseDb + 2.5;
        for (const v of groundTruth) {
          const r = Math.hypot(v.x, v.y, v.z);
          const dr = binRange - r;
          sigDb += 26.0 * Math.exp(-(dr * dr) / 3.5);
        }
        const q9Factor = 512.0 / (20.0 * Math.log10(2.0));
        rView.setUint16(b * 2, clamp(Math.round(sigDb * q9Factor), 0, 65535), true);
        nView.setUint16(b * 2, clamp(Math.round(noiseDb * q9Factor), 0, 65535), true);
      }

      tlvs.push(this._encodeTlv(TLV_TYPES.RANGE_PROFILE, rangePayload));
      tlvs.push(this._encodeTlv(TLV_TYPES.NOISE_PROFILE, noisePayload));
    }

    // TLV 6: MmwDemo_output_message_stats (24 bytes)
    const statsPayload = new Uint8Array(24);
    const stView = new DataView(statsPayload.buffer);
    const framePeriodUs = Math.round(1_000_000 / this.fps);
    const procUs = 4150 + Math.round(points.length * 14);
    const txUs = 820 + Math.round(points.length * 6);
    stView.setUint32(0, procUs, true);
    stView.setUint32(4, txUs, true);
    stView.setUint32(8, Math.max(0, framePeriodUs - procUs - txUs), true);
    stView.setUint32(12, 120, true);
    stView.setUint32(16, 22 + (points.length % 7), true);
    stView.setUint32(20, 10 + (this.frameNumber % 4), true);
    tlvs.push(this._encodeTlv(TLV_TYPES.STATS, statsPayload));

    // TLV 9: MmwDemo_temperatureStats (28 bytes = int32 tempReportValid + 24B rlRfTempData_t)
    const tempPayload = new Uint8Array(28);
    const tpView = new DataView(tempPayload.buffer);
    tpView.setInt32(0, 0, true); // 0 = valid
    tpView.setUint32(4, Math.round(this.time * 1000) >>> 0, true);
    const baseTemps = [46, 47, 46, 48, 51, 52, 50, 49, 51, 0];
    for (let i = 0; i < 10; i++) {
      const drift = i === 9 ? 0 : Math.round(Math.sin(this.time * 0.2 + i) * 1);
      tpView.setInt16(8 + i * 2, baseTemps[i] + drift, true);
    }
    tlvs.push(this._encodeTlv(TLV_TYPES.TEMPERATURE_STATS, tempPayload));

    if (this.includeHardwareTrackerTlv && groundTruth.length > 0) {
      // TLV 10: HECR MmwDemo_tracker_out (40 bytes per track in sensor frame)
      const trkPayload = new Uint8Array(groundTruth.length * 40);
      const trkView = new DataView(trkPayload.buffer);
      for (let i = 0; i < groundTruth.length; i++) {
        const v = groundTruth[i];
        const s = this._roadToSensorPoint(v.x, v.y, v.z, v.vx, v.vy, 0);
        const off = i * 40;
        trkView.setFloat32(off + 0, s.x, true);
        trkView.setFloat32(off + 4, s.y, true);
        trkView.setFloat32(off + 8, s.z, true);
        trkView.setFloat32(off + 12, s.vx, true);
        trkView.setFloat32(off + 16, s.vy, true);
        trkView.setFloat32(off + 20, s.vz, true);
        trkView.setFloat32(off + 24, 0.0, true);
        trkView.setFloat32(off + 28, 0.0, true);
        trkView.setFloat32(off + 32, 0.0, true);
        trkView.setUint32(off + 36, 3, true); // TRACK_STATE_ACTIVE
      }
      tlvs.push(this._encodeTlv(TLV_TYPES.RADAR_CUBE_OR_HECR_TRACKER, trkPayload));
    }

    let tlvBytesTotal = 0;
    for (const tlv of tlvs) {
      tlvBytesTotal += tlv.byteLength;
    }
    const unpaddedLen = HEADER_SIZE + tlvBytesTotal;
    const totalPacketLen = Math.ceil(unpaddedLen / SEGMENT_LEN) * SEGMENT_LEN;
    const packet = new Uint8Array(totalPacketLen);

    // 40-byte MmwDemo_output_message_header
    packet.set(MAGIC_WORD, 0);
    const hView = new DataView(packet.buffer);
    hView.setUint32(8, AWR2944_SDK_VERSION, true);
    hView.setUint32(12, totalPacketLen, true);
    hView.setUint32(16, AWR2944_PLATFORM, true);
    hView.setUint32(20, this.frameNumber, true);
    hView.setUint32(24, Math.round(this.time * 1_000_000) >>> 0, true);
    hView.setUint32(28, points.length, true);
    hView.setUint32(32, tlvs.length, true);
    hView.setUint32(36, 0, true);

    let writePos = HEADER_SIZE;
    for (const tlv of tlvs) {
      packet.set(tlv, writePos);
      writePos += tlv.byteLength;
    }

    return packet;
  }

  /**
   * Advance the traffic simulation by `dt` seconds and return raw AWR2944P UART
   * bytes alongside road-frame vehicle ground truth.
   *
   * @param {number} [dt=0.05]
   * @returns {{ bytes: Uint8Array, groundTruth: Array<Object> }}
   */
  stepPacket(dt = 0.05) {
    this._advanceVehicles(dt);
    this.frameNumber += 1;

    const groundTruth = this._vehicles.map(v => ({
      id: v.id,
      laneId: v.laneId,
      vehicleClass: v.vehicleClass,
      x: v.x,
      y: v.y,
      z: v.z,
      vx: v.vx,
      vy: v.vy,
      speedKmh: v.speedKmh,
      width: v.width,
      length: v.length,
      height: v.height,
    }));

    const points = this._generateRadarPoints(groundTruth);
    const bytes = this._buildPacketBytes(points, groundTruth);
    return { bytes, groundTruth };
  }

  start(onBytes) {
    if (typeof onBytes === 'function') {
      this._onBytes = onBytes;
    }
    if (this._isRunning) return;
    this._isRunning = true;

    const intervalMs = Math.max(10, Math.round(1000.0 / this.fps));
    this._timerId = setInterval(() => {
      const { bytes, groundTruth } = this.stepPacket(1.0 / this.fps);
      if (this._onBytes) {
        this._onBytes(bytes, groundTruth);
      }
    }, intervalMs);
  }

  stop() {
    this._isRunning = false;
    if (this._timerId !== null) {
      clearInterval(this._timerId);
      this._timerId = null;
    }
  }
}

export default AWR2944HighwayMock;
