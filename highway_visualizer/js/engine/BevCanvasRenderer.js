/**
 * BevCanvasRenderer.js - High-DPI 2D Top-Down Bird's-Eye-View Highway Renderer
 *
 * Renders the 4 highway lanes (L1..L4), median in 2+2 bidirectional mode,
 * range gridlines (20m..160m), FOV wedge, TLV 1 points, rotated vehicles with
 * headlights, velocity arrows, #ID, and km/h badges. Supports click hitTest.
 */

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

const CLASS_DIMS = Object.freeze({
  sedan: { width: 1.85, length: 4.5 },
  suv: { width: 2.02, length: 4.8 },
  truck: { width: 2.46, length: 10.2 },
  motorcycle: { width: 0.82, length: 2.2 },
});

const COLORS = Object.freeze({
  ground: '#111111',
  asphalt: '#181b20',
  shell: '#191919',
  borderSubtle: '#3a3a3a',
  borderStrong: '#484848',
  ink: '#eeeeee',
  muted: '#b4b4b4',
  dim: '#7b7b7b',
  blue: '#4589ff',
  blueHighlight: '#78a9ff',
  green: '#42be65',
  amber: '#f1c21b',
  red: '#fa4d56',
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

export class BevCanvasRenderer {
  /**
   * @param {HTMLCanvasElement} canvas
   * @param {Object} geometry - HighwayGeometry-like object { getConfig(), getLanes() }
   */
  constructor(canvas, geometry) {
    if (!canvas || typeof canvas.getContext !== 'function') {
      throw new TypeError('BevCanvasRenderer requires a valid HTMLCanvasElement.');
    }
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.geometry = geometry || null;

    this.width = 480;
    this.height = 640;
    this.dpr = 1;
    this._hitBoxes = [];
    this._transform = null;
    this._lastArgs = null;
    this._disposed = false;

    this.resizeObserver = null;
    this.resize();
    this._initResizeObserver();
  }

  _initResizeObserver() {
    if (typeof ResizeObserver === 'undefined' || !this.canvas) return;
    const target = this.canvas.parentElement || this.canvas;
    this.resizeObserver = new ResizeObserver(() => {
      if (this._disposed) return;
      this.resize();
      if (this._lastArgs) {
        this.render(...this._lastArgs);
      }
    });
    this.resizeObserver.observe(target);
  }

  _extractGeometryData() {
    const rawCfg =
      this.geometry && typeof this.geometry.getConfig === 'function'
        ? this.geometry.getConfig()
        : this.geometry || {};
    const cfg = { ...DEFAULT_CONFIG, ...rawCfg };
    const lanes =
      this.geometry && typeof this.geometry.getLanes === 'function'
        ? this.geometry.getLanes()
        : buildDefaultLanes(cfg);
    return { cfg, lanes };
  }

  updateGeometry(geometry) {
    if (geometry) {
      this.geometry = geometry;
    }
    if (this._lastArgs) {
      this.render(...this._lastArgs);
    } else {
      this.render(null, null, null, { showPoints: true });
    }
  }

  resize() {
    if (this._disposed || !this.canvas) return;
    const sysDpr = typeof window !== 'undefined' ? window.devicePixelRatio || 1 : 1;
    this.dpr = Math.min(sysDpr, 2.0);

    const w = this.canvas.clientWidth || this.canvas.parentElement?.clientWidth || this.width || 480;
    const h = this.canvas.clientHeight || this.canvas.parentElement?.clientHeight || this.height || 640;
    this.width = Math.max(100, Math.floor(w));
    this.height = Math.max(120, Math.floor(h));

    const targetW = Math.round(this.width * this.dpr);
    const targetH = Math.round(this.height * this.dpr);
    if (this.canvas.width !== targetW || this.canvas.height !== targetH) {
      this.canvas.width = targetW;
      this.canvas.height = targetH;
    }
    if (this.ctx && typeof this.ctx.setTransform === 'function') {
      this.ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
    }
  }

  _computeTransform(cfg, lanes) {
    const minLaneX = Math.min(...lanes.map((l) => l.minX));
    const maxLaneX = Math.max(...lanes.map((l) => l.maxX));
    const shoulder = 1.6;
    const roadLeftX = minLaneX - shoulder;
    const roadRightX = maxLaneX + shoulder;
    const roadCenterX = (roadLeftX + roadRightX) * 0.5;
    const roadWidthMeters = roadRightX - roadLeftX;

    const maxY = Math.max(40, Number(cfg.roadMaxY) || 160);
    const yTop = maxY + 4;
    const yBottom = 0;

    const padLeft = 40;
    const padRight = 18;
    const padTop = 28;
    const padBottom = 26;

    const availW = Math.max(60, this.width - padLeft - padRight);
    const availH = Math.max(80, this.height - padTop - padBottom);

    const scaleY = availH / (yTop - yBottom);
    const scaleX = Math.min(availW / (roadWidthMeters + 2.5), scaleY * 4.4);
    const centerScreenX = padLeft + availW * 0.5;

    return {
      roadLeftX,
      roadRightX,
      roadCenterX,
      yBottom,
      yTop,
      scaleX,
      scaleY,
      centerScreenX,
      padBottom,
      toScreenX: (wx) => centerScreenX + (wx - roadCenterX) * scaleX,
      toScreenY: (wy) => this.height - padBottom - (wy - yBottom) * scaleY,
    };
  }

  /**
   * Render top-down 2D BEV of highway lanes, points, and tracked vehicles.
   * @param {Object|null} trackingOutput
   * @param {Array<Object>|null} rawPoints
   * @param {number|string|null} selectedTrackId
   * @param {Object} [options]
   * @param {boolean} [options.showPoints=true]
   */
  render(trackingOutput, rawPoints, selectedTrackId = null, options = {}) {
    if (this._disposed || !this.ctx) return;

    this._lastArgs = [trackingOutput, rawPoints, selectedTrackId, options];
    const cw = this.canvas.clientWidth;
    const ch = this.canvas.clientHeight;
    if (cw > 0 && ch > 0 && (Math.floor(cw) !== this.width || Math.floor(ch) !== this.height)) {
      this.resize();
    }

    const ctx = this.ctx;
    if (typeof ctx.setTransform === 'function') {
      ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
    }

    const { cfg, lanes } = this._extractGeometryData();
    const tr = this._computeTransform(cfg, lanes);
    this._transform = tr;
    this._hitBoxes.length = 0;

    const showPoints = options?.showPoints !== false;
    const speedLimitKmh = Number.isFinite(options?.speedLimitKmh)
      ? options.speedLimitKmh
      : Number(cfg.speedLimitKmh) || 100;

    // 1. Background
    ctx.fillStyle = COLORS.ground;
    ctx.fillRect(0, 0, this.width, this.height);

    // 2. Roadbed asphalt
    const roadX0 = tr.toScreenX(tr.roadLeftX);
    const roadX1 = tr.toScreenX(tr.roadRightX);
    const roadYTop = tr.toScreenY(cfg.roadMaxY);
    const roadYBot = tr.toScreenY(0);

    ctx.fillStyle = COLORS.asphalt;
    ctx.fillRect(roadX0, roadYTop, roadX1 - roadX0, roadYBot - roadYTop);

    // 3. Lane occupancy & overspeed shading + directional arrows
    const laneStatsMap = new Map();
    if (Array.isArray(trackingOutput?.laneStats)) {
      for (const ls of trackingOutput.laneStats) {
        if (ls && ls.laneId !== undefined) laneStatsMap.set(Number(ls.laneId), ls);
      }
    }

    const zoneTopY = tr.toScreenY(cfg.roadMaxY);
    const zoneBotY = tr.toScreenY(cfg.roadMinY);
    for (const lane of lanes) {
      const lx0 = tr.toScreenX(lane.minX);
      const lx1 = tr.toScreenX(lane.maxX);
      const lw = lx1 - lx0;
      const st = laneStatsMap.get(lane.laneId);
      const count = st ? Number(st.count) || 0 : 0;
      const overspeed = st ? Number(st.overspeedCount) || 0 : 0;

      if (overspeed > 0) {
        ctx.fillStyle = 'rgba(250, 77, 86, 0.16)';
        ctx.fillRect(lx0, zoneTopY, lw, zoneBotY - zoneTopY);
      } else if (count > 0) {
        ctx.fillStyle = 'rgba(69, 137, 255, 0.10)';
        ctx.fillRect(lx0, zoneTopY, lw, zoneBotY - zoneTopY);
      }

      // Top lane header pill (L1 ↓ .. L4 ↑)
      const arrow = lane.direction === 'approaching' ? '↓' : '↑';
      ctx.font = '600 10px "IBM Plex Mono", Consolas, monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillStyle = overspeed > 0 ? COLORS.red : count > 0 ? COLORS.blueHighlight : COLORS.muted;
      ctx.fillText(`${lane.label || `L${lane.laneId}`} ${arrow}`, (lx0 + lx1) * 0.5, Math.max(13, zoneTopY - 11));
    }

    // 4. Range gridlines (20m..160m)
    ctx.lineWidth = 1;
    ctx.font = '10px "IBM Plex Mono", Consolas, monospace';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';

    for (let r = 20; r <= cfg.roadMaxY; r += 20) {
      const sy = tr.toScreenY(r);
      ctx.strokeStyle = r % 40 === 0 ? COLORS.borderStrong : COLORS.borderSubtle;
      ctx.beginPath();
      ctx.moveTo(roadX0, sy);
      ctx.lineTo(roadX1, sy);
      ctx.stroke();

      ctx.fillStyle = COLORS.dim;
      ctx.fillText(`${r}m`, roadX0 - 6, sy);
    }

    // 5. Outer shoulder lines, lane dividers, and 2+2 median barrier
    ctx.strokeStyle = '#d4d9e2';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(tr.toScreenX(lanes[0].minX), roadYBot);
    ctx.lineTo(tr.toScreenX(lanes[0].minX), roadYTop);
    ctx.moveTo(tr.toScreenX(lanes[lanes.length - 1].maxX), roadYBot);
    ctx.lineTo(tr.toScreenX(lanes[lanes.length - 1].maxX), roadYTop);
    ctx.stroke();

    for (let i = 0; i < lanes.length - 1; i++) {
      const l = lanes[i];
      const r = lanes[i + 1];
      const gap = r.minX - l.maxX;
      if (gap > 0.4 && cfg.mode === 'bidirectional') {
        // Median barrier in 2+2 mode
        const mx0 = tr.toScreenX(l.maxX);
        const mx1 = tr.toScreenX(r.minX);
        ctx.fillStyle = '#2d323b';
        ctx.fillRect(mx0, roadYTop, mx1 - mx0, roadYBot - roadYTop);

        ctx.strokeStyle = COLORS.amber;
        ctx.lineWidth = 1.2;
        ctx.beginPath();
        ctx.moveTo(mx0, roadYBot);
        ctx.lineTo(mx0, roadYTop);
        ctx.moveTo(mx1, roadYBot);
        ctx.lineTo(mx1, roadYTop);
        ctx.stroke();
      } else {
        const divX = tr.toScreenX((l.maxX + r.minX) * 0.5);
        ctx.save();
        ctx.strokeStyle = '#9aa3b2';
        ctx.lineWidth = 1.2;
        ctx.setLineDash([7, 7]);
        ctx.beginPath();
        ctx.moveTo(divX, roadYBot);
        ctx.lineTo(divX, roadYTop);
        ctx.stroke();
        ctx.restore();
      }
    }

    // 6. Subtle radar FOV wedge from gantry origin
    const rx0 = tr.toScreenX(Number(cfg.radarMountX) || 0);
    const ry0 = tr.toScreenY(0);
    const fovX = Math.tan((52 * Math.PI) / 180) * cfg.roadMaxY;
    ctx.save();
    ctx.beginPath();
    ctx.rect(roadX0 - 4, roadYTop, roadX1 - roadX0 + 8, roadYBot - roadYTop);
    ctx.clip();
    ctx.strokeStyle = 'rgba(69, 137, 255, 0.25)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(rx0, ry0);
    ctx.lineTo(tr.toScreenX((Number(cfg.radarMountX) || 0) - fovX), roadYTop);
    ctx.moveTo(rx0, ry0);
    ctx.lineTo(tr.toScreenX((Number(cfg.radarMountX) || 0) + fovX), roadYTop);
    ctx.stroke();
    ctx.restore();

    // Radar gantry dot at (radarMountX, 0)
    ctx.fillStyle = COLORS.blue;
    ctx.beginPath();
    ctx.arc(rx0, ry0, 4.2, 0, Math.PI * 2);
    ctx.fill();
    ctx.font = '600 9px "IBM Plex Mono", Consolas, monospace';
    ctx.textAlign = 'center';
    ctx.fillStyle = COLORS.blueHighlight;
    ctx.fillText('AWR2944P', rx0, ry0 + 13);

    // 7. TLV 1 radar points
    const pts = Array.isArray(rawPoints) && rawPoints.length > 0
      ? rawPoints
      : trackingOutput?.classifiedPoints;
    if (showPoints && Array.isArray(pts) && pts.length > 0) {
      for (let i = 0; i < pts.length; i++) {
        const pt = pts[i];
        if (!pt || !Number.isFinite(pt.x) || !Number.isFinite(pt.y)) continue;
        const sx = tr.toScreenX(pt.x);
        const sy = tr.toScreenY(pt.y);
        if (sy < roadYTop - 6 || sy > roadYBot + 6) continue;

        const vel = Number.isFinite(pt.vy) ? pt.vy : (Number.isFinite(pt.velocity) ? pt.velocity : 0);
        const isStatic = pt.isMoving === false || (pt.isMoving === undefined && Math.abs(vel) < 1.0);
        if (isStatic) {
          ctx.fillStyle = 'rgba(110, 118, 129, 0.45)';
        } else if (vel < 0) {
          ctx.fillStyle = 'rgba(250, 77, 86, 0.85)';
        } else {
          ctx.fillStyle = 'rgba(69, 137, 255, 0.85)';
        }
        ctx.beginPath();
        ctx.arc(sx, sy, isStatic ? 1.8 : 2.5, 0, Math.PI * 2);
        ctx.fill();
      }
    }

    // 8. Tracked vehicles
    const vehicles = Array.isArray(trackingOutput?.vehicles) ? trackingOutput.vehicles : [];
    for (const v of vehicles) {
      if (!v || !Number.isFinite(v.x) || !Number.isFinite(v.y)) continue;
      this._drawVehicle(ctx, tr, v, selectedTrackId, speedLimitKmh);
    }
  }

  _drawVehicle(ctx, tr, v, selectedTrackId, speedLimitKmh) {
    const cls = typeof v.vehicleClass === 'string' ? v.vehicleClass.toLowerCase() : 'sedan';
    const nom = CLASS_DIMS[cls] || CLASS_DIMS.sedan;
    const worldW = Number.isFinite(v.width) && v.width > 0.3 ? v.width : nom.width;
    const worldL = Number.isFinite(v.length) && v.length > 0.8 ? v.length : nom.length;

    const pxW = Math.max(8, worldW * tr.scaleX);
    const pxH = Math.max(12, worldL * tr.scaleY);

    const cx = tr.toScreenX(v.x);
    const cy = tr.toScreenY(v.y);

    const vx = Number(v.vx) || 0;
    const vy = Number(v.vy) || 0;
    const speedMs = Number.isFinite(v.speedMs) ? v.speedMs : Math.hypot(vx, vy);
    const speedKmh = Number.isFinite(v.speedKmh) ? v.speedKmh : speedMs * 3.6;

    // Heading in canvas coordinates: local UP (0, -1) rotates by angle = atan2(dsx, -dsy)
    let angle = v.direction === 'approaching' ? Math.PI : 0;
    if (vx * vx + vy * vy > 0.64) {
      const dsx = vx * tr.scaleX;
      const dsy = -vy * tr.scaleY;
      angle = Math.atan2(dsx, -dsy);
    } else if (vy < -0.5) {
      angle = Math.PI;
    }

    const isSelected =
      selectedTrackId !== null &&
      selectedTrackId !== undefined &&
      String(v.trackId) === String(selectedTrackId);

    let statusColor = COLORS.green;
    if (isSelected) {
      statusColor = COLORS.blue;
    } else if (v.isOverspeed || speedKmh > speedLimitKmh) {
      statusColor = COLORS.red;
    } else if (speedKmh > speedLimitKmh * 0.85) {
      statusColor = COLORS.amber;
    }

    this._hitBoxes.push({
      trackId: v.trackId,
      cx,
      cy,
      halfW: pxW * 0.5,
      halfH: pxH * 0.5,
      angle,
    });

    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate(angle);
    if (v.isCoasted) ctx.globalAlpha = 0.62;

    const hw = pxW * 0.5;
    const hh = pxH * 0.5;

    // Outer selection ring
    if (isSelected) {
      ctx.strokeStyle = COLORS.blue;
      ctx.lineWidth = 2;
      ctx.strokeRect(-hw - 4, -hh - 4, pxW + 8, pxH + 8);
    }

    // Vehicle body rectangle
    ctx.fillStyle = isSelected ? '#1a2c4a' : '#262d38';
    ctx.strokeStyle = statusColor;
    ctx.lineWidth = isSelected ? 2.0 : 1.5;
    ctx.fillRect(-hw, -hh, pxW, pxH);
    ctx.strokeRect(-hw, -hh, pxW, pxH);

    // Windshield band near front (-hh is nose)
    ctx.fillStyle = '#0e1520';
    ctx.fillRect(-hw + 2, -hh + pxH * 0.18, Math.max(2, pxW - 4), Math.max(2, pxH * 0.22));

    // Twin bright headlights at front (-hh)
    const lightW = Math.max(2, pxW * 0.22);
    ctx.fillStyle = '#f4f8ff';
    if (cls === 'motorcycle') {
      ctx.fillRect(-lightW * 0.5, -hh - 1.5, lightW, 2.5);
    } else {
      ctx.fillRect(-hw + 1.5, -hh - 1.5, lightW, 2.5);
      ctx.fillRect(hw - 1.5 - lightW, -hh - 1.5, lightW, 2.5);
    }

    // Twin red taillights at rear (+hh)
    ctx.fillStyle = COLORS.red;
    if (cls === 'motorcycle') {
      ctx.fillRect(-lightW * 0.5, hh - 1, lightW, 2);
    } else {
      ctx.fillRect(-hw + 1.5, hh - 1, lightW, 2);
      ctx.fillRect(hw - 1.5 - lightW, hh - 1, lightW, 2);
    }

    // Velocity arrow extending ahead from nose
    if (speedMs > 0.8) {
      const arrowLen = Math.min(28, Math.max(8, speedMs * 0.72));
      ctx.strokeStyle = statusColor;
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(0, -hh - 2);
      ctx.lineTo(0, -hh - arrowLen);
      ctx.lineTo(-3.5, -hh - arrowLen + 5);
      ctx.moveTo(0, -hh - arrowLen);
      ctx.lineTo(3.5, -hh - arrowLen + 5);
      ctx.stroke();
    }

    ctx.restore();

    // Upright #ID and km/h badge
    const badgeText = `#${v.trackId} ${Math.round(speedKmh)}km/h`;
    ctx.font = '600 10px "IBM Plex Mono", Consolas, monospace';
    const textW = ctx.measureText(badgeText).width;
    const bw = textW + 8;
    const bh = 15;
    let bx = cx - bw * 0.5;
    bx = Math.max(4, Math.min(this.width - bw - 4, bx));
    let by = cy - hh - bh - 5;
    if (by < 4) by = cy + hh + 5;

    ctx.fillStyle = isSelected ? 'rgba(15, 36, 72, 0.94)' : 'rgba(17, 17, 17, 0.90)';
    ctx.fillRect(bx, by, bw, bh);
    ctx.strokeStyle = statusColor;
    ctx.lineWidth = 1;
    ctx.strokeRect(bx, by, bw, bh);

    ctx.fillStyle = COLORS.ink;
    ctx.textAlign = 'left';
    ctx.textBaseline = 'middle';
    ctx.fillText(badgeText, bx + 4, by + bh * 0.5 + 0.5);
  }

  /**
   * Hit-test CSS pixel coordinates (offsetX, offsetY) against rendered vehicles.
   * @param {number} px
   * @param {number} py
   * @returns {number|string|null}
   */
  hitTest(px, py) {
    if (!Number.isFinite(px) || !Number.isFinite(py) || this._hitBoxes.length === 0) {
      return null;
    }

    const pad = 8;
    let bestId = null;
    let bestDistSq = Infinity;

    for (let i = this._hitBoxes.length - 1; i >= 0; i--) {
      const box = this._hitBoxes[i];
      const dx = px - box.cx;
      const dy = py - box.cy;
      const cosA = Math.cos(-box.angle);
      const sinA = Math.sin(-box.angle);
      const lx = dx * cosA - dy * sinA;
      const ly = dx * sinA + dy * cosA;

      if (Math.abs(lx) <= box.halfW + pad && Math.abs(ly) <= box.halfH + pad) {
        const dSq = dx * dx + dy * dy;
        if (dSq < bestDistSq) {
          bestDistSq = dSq;
          bestId = box.trackId;
        }
      }
    }

    return bestId;
  }

  dispose() {
    if (this._disposed) return;
    this._disposed = true;
    if (this.resizeObserver) {
      this.resizeObserver.disconnect();
      this.resizeObserver = null;
    }
    this._hitBoxes.length = 0;
    this._lastArgs = null;
  }
}

export default BevCanvasRenderer;
