/**
 * HighwayGeometry.js
 *
 * Radar-to-road coordinate transformation, 4-lane highway geometry model
 * (2+2 bidirectional or 4-lane one-way), and radial Doppler speed correction
 * for AWR2944P overhead/gantry highway deployments.
 *
 * Radar frame convention (TI AWR2944P OOB):
 *   +X right (m), +Y forward along road (m), +Z up (m)
 *   vr < 0 approaching (-Y), vr > 0 receding (+Y)
 *
 * Road frame convention:
 *   +X right across lanes (m), +Y forward downrange (m), +Z up from asphalt (z=0)
 */

export const DEFAULT_HIGHWAY_CONFIG = Object.freeze({
  mode: 'bidirectional', // 'bidirectional' | 'oneway'
  oneWayDirection: 'approaching', // 'approaching' | 'receding'
  laneWidth: 3.75,
  medianWidth: 1.5,
  radarMountHeight: 5.5,
  radarMountX: 0.0,
  radarPitchDeg: 0.0, // downward tilt in degrees (+ tilts boresight toward road)
  roadMinY: 5.0,
  roadMaxY: 160.0,
  speedLimitKmh: 100,
});

const MIN_LOS_COSINE = 0.25; // ~75.5 deg off-boresight guard against division-by-zero

export class HighwayGeometry {
  /**
   * @param {Object} [config]
   */
  constructor(config = {}) {
    this._config = { ...DEFAULT_HIGHWAY_CONFIG };
    this._cosPitch = 1.0;
    this._sinPitch = 0.0;
    this._lanes = [];
    this.updateConfig(config);
  }

  /**
   * Update highway geometry parameters and recompute cached lane definitions.
   * @param {Object} [partial]
   * @returns {Object} Updated config snapshot
   */
  updateConfig(partial = {}) {
    if (!partial || typeof partial !== 'object') {
      return this.getConfig();
    }

    const cfg = this._config;

    if (partial.mode === 'bidirectional' || partial.mode === 'oneway') {
      cfg.mode = partial.mode;
    }
    if (partial.oneWayDirection === 'approaching' || partial.oneWayDirection === 'receding') {
      cfg.oneWayDirection = partial.oneWayDirection;
    }

    if (Number.isFinite(partial.laneWidth) && partial.laneWidth >= 0.5) {
      cfg.laneWidth = Number(partial.laneWidth);
    }
    if (Number.isFinite(partial.medianWidth) && partial.medianWidth >= 0) {
      cfg.medianWidth = Number(partial.medianWidth);
    }
    if (Number.isFinite(partial.radarMountHeight)) {
      cfg.radarMountHeight = Number(partial.radarMountHeight);
    }
    if (Number.isFinite(partial.radarMountX)) {
      cfg.radarMountX = Number(partial.radarMountX);
    }
    if (Number.isFinite(partial.radarPitchDeg)) {
      cfg.radarPitchDeg = Math.max(-89, Math.min(89, Number(partial.radarPitchDeg)));
    }
    if (Number.isFinite(partial.roadMinY)) {
      cfg.roadMinY = Number(partial.roadMinY);
    }
    if (Number.isFinite(partial.roadMaxY)) {
      cfg.roadMaxY = Number(partial.roadMaxY);
    }
    if (cfg.roadMaxY <= cfg.roadMinY) {
      cfg.roadMaxY = cfg.roadMinY + 10.0;
    }
    if (Number.isFinite(partial.speedLimitKmh) && partial.speedLimitKmh > 0) {
      cfg.speedLimitKmh = Number(partial.speedLimitKmh);
    }

    const pitchRad = (cfg.radarPitchDeg * Math.PI) / 180.0;
    this._cosPitch = Math.cos(pitchRad);
    this._sinPitch = Math.sin(pitchRad);
    this._lanes = this._buildLanes();

    return this.getConfig();
  }

  /**
   * @returns {Object} Shallow copy of current configuration
   */
  getConfig() {
    return { ...this._config };
  }

  /**
   * Effective median width: 0 in 'oneway' mode so lanes 1..4 are contiguous.
   * @returns {number}
   */
  getEffectiveMedianWidth() {
    return this._config.mode === 'oneway' ? 0 : this._config.medianWidth;
  }

  _buildLanes() {
    const { mode, oneWayDirection, laneWidth } = this._config;
    const effectiveMedian = this.getEffectiveMedianWidth();
    const halfMedian = effectiveMedian * 0.5;

    const leftDir = mode === 'bidirectional' ? 'approaching' : oneWayDirection;
    const rightDir = mode === 'bidirectional' ? 'receding' : oneWayDirection;

    const specs = [
      {
        laneId: 1,
        minX: -(halfMedian + 2 * laneWidth),
        maxX: -(halfMedian + laneWidth),
        direction: leftDir,
      },
      {
        laneId: 2,
        minX: -(halfMedian + laneWidth),
        maxX: -halfMedian,
        direction: leftDir,
      },
      {
        laneId: 3,
        minX: halfMedian,
        maxX: halfMedian + laneWidth,
        direction: rightDir,
      },
      {
        laneId: 4,
        minX: halfMedian + laneWidth,
        maxX: halfMedian + 2 * laneWidth,
        direction: rightDir,
      },
    ];

    const cleanZero = (v) => (v === 0 ? 0 : v);
    return specs.map((lane) => {
      const minX = cleanZero(lane.minX);
      const maxX = cleanZero(lane.maxX);
      const centerX = cleanZero((minX + maxX) * 0.5);
      return {
        laneId: lane.laneId,
        label: `L${lane.laneId}`,
        centerX,
        minX,
        maxX,
        width: laneWidth,
        direction: lane.direction,
      };
    });
  }

  /**
   * Return 4 lanes ordered left-to-right (laneId: 1..4).
   * @returns {Array<{laneId: number, label: string, centerX: number, minX: number, maxX: number, width: number, direction: string}>}
   */
  getLanes() {
    return this._lanes.map((lane) => ({ ...lane }));
  }

  /**
   * Map a road-frame X coordinate to a laneId (1..4) or null if outside lanes / in median.
   * @param {number} xRoad
   * @returns {1|2|3|4|null}
   */
  getLaneForX(xRoad) {
    if (!Number.isFinite(xRoad)) return null;
    const effectiveMedian = this.getEffectiveMedianWidth();
    const [l1, l2, l3, l4] = this._lanes;

    if (effectiveMedian > 0) {
      if (xRoad >= l1.minX && xRoad < l1.maxX) return 1;
      if (xRoad >= l2.minX && xRoad < l2.maxX) return 2;
      if (xRoad > l3.minX && xRoad < l3.maxX) return 3;
      if (xRoad >= l4.minX && xRoad <= l4.maxX) return 4;
      return null;
    }

    // Contiguous 4 lanes (one-way or zero-median)
    if (xRoad >= l1.minX && xRoad < l1.maxX) return 1;
    if (xRoad >= l2.minX && xRoad < l2.maxX) return 2;
    if (xRoad >= l3.minX && xRoad < l3.maxX) return 3;
    if (xRoad >= l4.minX && xRoad <= l4.maxX) return 4;
    return null;
  }

  /**
   * Find the nearest lane to a road-frame X coordinate (useful for coasting near boundaries).
   * @param {number} xRoad
   * @returns {Object|null}
   */
  getNearestLane(xRoad) {
    if (!Number.isFinite(xRoad) || this._lanes.length === 0) return null;
    let best = this._lanes[0];
    let bestDist = Math.abs(xRoad - best.centerX);
    for (let i = 1; i < this._lanes.length; i++) {
      const dist = Math.abs(xRoad - this._lanes[i].centerX);
      if (dist < bestDist) {
        bestDist = dist;
        best = this._lanes[i];
      }
    }
    return { ...best };
  }

  /**
   * Transform a point from radar sensor coordinates to road coordinates (z=0 asphalt).
   * Positive radarPitchDeg pitches the radar downward toward the road surface.
   *
   * @param {number} x - Radar lateral X (m)
   * @param {number} y - Radar boresight Y (m)
   * @param {number} z - Radar elevation Z (m)
   * @returns {{x: number, y: number, z: number, laneId: 1|2|3|4|null, inRoad: boolean}}
   */
  radarToRoad(x, y, z) {
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) {
      return { x: NaN, y: NaN, z: NaN, laneId: null, inRoad: false };
    }

    const { radarMountX, radarMountHeight, roadMinY, roadMaxY } = this._config;
    const xRoad = x + radarMountX;
    const yRoad = y * this._cosPitch + z * this._sinPitch;
    const zRoad = radarMountHeight - y * this._sinPitch + z * this._cosPitch;

    const laneId = this.getLaneForX(xRoad);
    const inRoad = laneId !== null && yRoad >= roadMinY && yRoad <= roadMaxY;

    return {
      x: xRoad,
      y: yRoad,
      z: zRoad,
      laneId,
      inRoad,
    };
  }

  /**
   * Inverse transform from road coordinates to radar sensor coordinates.
   * @param {number} xRoad
   * @param {number} yRoad
   * @param {number} zRoad
   * @returns {{x: number, y: number, z: number}}
   */
  roadToRadar(xRoad, yRoad, zRoad) {
    const { radarMountX, radarMountHeight } = this._config;
    const dx = xRoad - radarMountX;
    const dy = yRoad;
    const dz = zRoad - radarMountHeight;

    return {
      x: dx,
      y: dy * this._cosPitch - dz * this._sinPitch,
      z: dy * this._sinPitch + dz * this._cosPitch,
    };
  }

  /**
   * Convert radial Doppler velocity vr (m/s) measured at radar-frame point (x, y, z)
   * into road-parallel signed velocity along +Y (negative = approaching, positive = receding),
   * applying safe azimuth/elevation cosine compensation clamped against division-by-zero.
   *
   * @param {number} vr - Radial Doppler velocity (m/s)
   * @param {number} x - Radar sensor X (m)
   * @param {number} y - Radar sensor Y (m)
   * @param {number} z - Radar sensor Z (m)
   * @returns {number} Signed velocity along road +Y axis (m/s)
   */
  radialToRoadSpeed(vr, x, y, z) {
    if (!Number.isFinite(vr)) return 0;
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) return vr;

    const range = Math.hypot(x, y, z);
    if (range < 1e-4) {
      return vr === 0 ? 0 : vr;
    }

    const yRoad = y * this._cosPitch + z * this._sinPitch;
    const cosFactor = yRoad / range;
    const safeCos =
      Math.abs(cosFactor) < MIN_LOS_COSINE
        ? cosFactor >= 0
          ? MIN_LOS_COSINE
          : -MIN_LOS_COSINE
        : cosFactor;

    const vRoad = vr / safeCos;
    return vRoad === 0 ? 0 : vRoad;
  }

  /**
   * Get overall road bounding box in road coordinates.
   * @returns {{minX: number, maxX: number, minY: number, maxY: number, medianWidth: number}}
   */
  getRoadBounds() {
    return {
      minX: this._lanes[0].minX,
      maxX: this._lanes[3].maxX,
      minY: this._config.roadMinY,
      maxY: this._config.roadMaxY,
      medianWidth: this.getEffectiveMedianWidth(),
    };
  }
}

export default HighwayGeometry;
