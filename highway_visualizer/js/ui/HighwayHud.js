/**
 * HighwayHud.js - Top Highway Traffic KPI Strip & 4 Interactive Lane Cards
 *
 * Displays live vehicle count, average/max speed (km/h), overspeed alerts,
 * stream FPS/frame health, and 4 interactive lane cards (L1..L4) supporting
 * click-to-filter across both 2+2 Bidirectional and 4-Lane One-Way geometries.
 */

const DEFAULT_THROTTLE_MS = 100;

export class HighwayHud {
  /**
   * @param {HTMLElement|null} container
   * @param {Object} [options={}]
   * @param {Array<Object>} [options.lanes] - Initial lanes from HighwayGeometry.getLanes()
   * @param {number} [options.speedLimitKmh=100]
   * @param {string} [options.highwayMode='bidirectional']
   * @param {Function} [options.onSelectLane] - Callback (laneId: number|null) => void
   * @param {Document} [options.document]
   */
  constructor(container, options = {}) {
    this.container = container || null;
    this.doc =
      options.document ||
      (container && container.ownerDocument) ||
      (typeof document !== 'undefined' ? document : null);

    this.speedLimitKmh = Number.isFinite(options.speedLimitKmh) ? options.speedLimitKmh : 100;
    this.highwayMode = options.highwayMode || 'bidirectional';
    this.lanes = Array.isArray(options.lanes) ? options.lanes : [];
    this.onSelectLane = typeof options.onSelectLane === 'function' ? options.onSelectLane : null;
    this.throttleMs = Number.isFinite(options.throttleMs) ? options.throttleMs : DEFAULT_THROTTLE_MS;

    this.selectedLaneId = null;
    this._lastRenderAt = 0;
    this._pendingArgs = null;
    this._trailingTimer = null;

    this._kpiEls = {};
    this._laneEls = new Map();

    if (this.container && this.doc) {
      this._buildDOM();
      this.updateLanes(this.lanes, this.highwayMode);
    }
  }

  _el(tag, className = '', text = '') {
    const node = this.doc.createElement(tag);
    if (className) node.className = className;
    if (text !== undefined && text !== null && text !== '') node.textContent = text;
    return node;
  }

  _buildDOM() {
    this.container.replaceChildren();

    // 1. Left KPI Summary Strip
    const kpiStrip = this._el('div', 'hud-kpi-strip');

    const createKpi = (key, label, initialVal, unit = '', extraClass = '') => {
      const tile = this._el('div', `kpi-tile ${extraClass}`.trim());
      const lbl = this._el('span', 'kpi-label', label);
      const val = this._el('span', 'kpi-value tabular-nums', initialVal);
      let unitEl = null;
      if (unit) {
        unitEl = this._el('span', 'kpi-unit', unit);
        val.appendChild(unitEl);
      }
      tile.appendChild(lbl);
      tile.appendChild(val);
      kpiStrip.appendChild(tile);
      this._kpiEls[key] = { tile, val, numberNode: val.firstChild, unitEl };
      return tile;
    };

    createKpi('active', 'ACTIVE VEHICLES', '0');
    createKpi('avgSpeed', 'AVG SPEED', '0.0', 'km/h');
    createKpi('maxSpeed', 'MAX SPEED', '0.0', 'km/h');
    createKpi('overspeed', 'OVERSPEED', '0', '', 'kpi-tile-alert');

    // Frame & FPS health tile
    const healthTile = this._el('div', 'kpi-tile kpi-health-tile');
    const healthLbl = this._el('span', 'kpi-label', 'FRAME / FPS');
    const healthRow = this._el('div', 'kpi-health-row');
    const healthDot = this._el('span', 'health-dot');
    const healthText = this._el('span', 'tabular-nums', 'F0 · 0.0 Hz');
    healthRow.appendChild(healthDot);
    healthRow.appendChild(healthText);
    healthTile.appendChild(healthLbl);
    healthTile.appendChild(healthRow);
    kpiStrip.appendChild(healthTile);
    this._kpiEls.health = { tile: healthTile, dot: healthDot, text: healthText };

    this.container.appendChild(kpiStrip);

    // 2. Right 4-Lane Interactive Cards Grid
    this._laneGrid = this._el('div', 'lane-cards-grid');
    this.container.appendChild(this._laneGrid);
  }

  /**
   * Rebuild or refresh lane definitions when highway mode or lane geometry changes.
   * @param {Array<Object>} lanes
   * @param {string} [highwayMode]
   */
  updateLanes(lanes, highwayMode = this.highwayMode) {
    this.lanes = Array.isArray(lanes) ? lanes : [];
    this.highwayMode = highwayMode;
    if (!this._laneGrid || !this.doc) return;

    this._laneGrid.replaceChildren();
    this._laneEls.clear();

    const ordered = this.lanes.length
      ? this.lanes
      : [1, 2, 3, 4].map(id => ({
          laneId: id,
          label: `L${id}`,
          direction: highwayMode === 'bidirectional' ? (id <= 2 ? 'approaching' : 'receding') : 'approaching',
        }));

    for (const lane of ordered) {
      const laneId = Number(lane.laneId);
      const isApproaching = lane.direction !== 'receding';
      const card = this._el('button', 'lane-card');
      card.type = 'button';
      card.dataset.laneId = String(laneId);
      card.setAttribute('aria-pressed', String(this.selectedLaneId === laneId));
      card.title = `Filter vehicles in Lane ${laneId} (${isApproaching ? 'Approaching' : 'Receding'})`;

      const topRow = this._el('div', 'lane-card-top');
      const titleGroup = this._el('div', 'lane-title-group');
      const badge = this._el('span', 'lane-badge', lane.label || `L${laneId}`);
      const dirBadge = this._el(
        'span',
        `lane-dir ${isApproaching ? 'dir-approaching' : 'dir-receding'}`,
        isApproaching ? '↓ Approaching' : '↑ Receding'
      );
      titleGroup.appendChild(badge);
      titleGroup.appendChild(dirBadge);

      const countPill = this._el('span', 'lane-count-pill', '0 veh');
      topRow.appendChild(titleGroup);
      topRow.appendChild(countPill);

      const metricsRow = this._el('div', 'lane-card-metrics');
      const speedVal = this._el('span', 'lane-speed-readout', '— km/h');
      const speedSub = this._el('span', 'lane-speed-sub', 'Max —');
      metricsRow.appendChild(speedVal);
      metricsRow.appendChild(speedSub);

      card.appendChild(topRow);
      card.appendChild(metricsRow);

      card.addEventListener('click', () => {
        const next = this.selectedLaneId === laneId ? null : laneId;
        this.setSelectedLane(next);
        if (this.onSelectLane) this.onSelectLane(next);
      });

      this._laneGrid.appendChild(card);
      this._laneEls.set(laneId, {
        card,
        dirBadge,
        countPill,
        speedVal,
        speedSub,
      });
    }

    this._syncSelectedClasses();
  }

  /**
   * Highlight the selected lane card programmatically.
   * @param {number|null} laneId
   */
  setSelectedLane(laneId) {
    this.selectedLaneId = Number.isInteger(laneId) ? laneId : null;
    this._syncSelectedClasses();
  }

  _syncSelectedClasses() {
    for (const [laneId, els] of this._laneEls.entries()) {
      const selected = this.selectedLaneId === laneId;
      els.card.classList.toggle('lane-selected', selected);
      els.card.setAttribute('aria-pressed', String(selected));
    }
  }

  /**
   * Update KPI strip and 4-lane telemetry cards (throttled to ~10 Hz).
   * @param {Object|null} trackingOutput
   * @param {Object} [meta={}]
   */
  update(trackingOutput, meta = {}) {
    if (!this.container || !this.doc) return;
    this._pendingArgs = { trackingOutput, meta };

    const now = typeof performance !== 'undefined' && performance.now ? performance.now() : Date.now();
    const elapsed = now - this._lastRenderAt;

    if (!meta.immediate && elapsed < this.throttleMs) {
      if (!this._trailingTimer) {
        this._trailingTimer = setTimeout(() => {
          this._trailingTimer = null;
          this._lastRenderAt =
            typeof performance !== 'undefined' && performance.now ? performance.now() : Date.now();
          if (this._pendingArgs) {
            this._renderNow(this._pendingArgs.trackingOutput, this._pendingArgs.meta);
          }
        }, Math.max(1, this.throttleMs - elapsed));
      }
      return;
    }

    if (this._trailingTimer) {
      clearTimeout(this._trailingTimer);
      this._trailingTimer = null;
    }
    this._lastRenderAt = now;
    this._renderNow(trackingOutput, meta);
  }

  _setKpiNumber(key, text) {
    const entry = this._kpiEls[key];
    if (!entry) return;
    if (entry.numberNode) entry.numberNode.nodeValue = text;
    else entry.val.textContent = text;
  }

  _renderNow(trackingOutput, meta = {}) {
    const summary = trackingOutput?.summary || {};
    const laneStats = Array.isArray(trackingOutput?.laneStats) ? trackingOutput.laneStats : [];

    const activeCount = Number.isFinite(summary.activeCount) ? summary.activeCount : 0;
    const avgSpeed = Number.isFinite(summary.avgSpeedKmh) ? summary.avgSpeedKmh : 0;
    const maxSpeed = Number.isFinite(summary.maxSpeedKmh) ? summary.maxSpeedKmh : 0;
    const overspeedCount = Number.isFinite(summary.overspeedCount) ? summary.overspeedCount : 0;

    this._setKpiNumber('active', String(activeCount));
    this._setKpiNumber('avgSpeed', avgSpeed.toFixed(1));
    this._setKpiNumber('maxSpeed', maxSpeed.toFixed(1));
    this._setKpiNumber('overspeed', String(overspeedCount));

    if (this._kpiEls.overspeed?.tile) {
      this._kpiEls.overspeed.tile.classList.toggle('has-alerts', overspeedCount > 0);
    }

    // Frame / FPS health
    if (this._kpiEls.health) {
      const frameNum = trackingOutput?.frameNumber ?? meta.frameCount ?? 0;
      const fps = Number.isFinite(meta.fps) ? meta.fps : 0;
      const modeLabel = meta.highwayMode === 'oneway' ? '4-Way' : '2+2';
      this._kpiEls.health.text.textContent = `F${frameNum} · ${fps.toFixed(1)} Hz · ${modeLabel}`;

      const dot = this._kpiEls.health.dot;
      dot.classList.remove('health-warn', 'health-error');
      if (meta.paused) {
        dot.classList.add('health-warn');
      } else if (meta.linkError) {
        dot.classList.add('health-error');
      }
    }

    // Update each of the 4 lane cards
    const statsById = new Map(laneStats.map(s => [Number(s.laneId), s]));
    for (const [laneId, els] of this._laneEls.entries()) {
      const st = statsById.get(laneId);
      const count = st && Number.isFinite(st.count) ? st.count : 0;
      const laneAvg = st && Number.isFinite(st.avgSpeedKmh) ? st.avgSpeedKmh : 0;
      const laneMax = st && Number.isFinite(st.maxSpeedKmh) ? st.maxSpeedKmh : 0;
      const laneAlerts = st && Number.isFinite(st.overspeedCount) ? st.overspeedCount : 0;

      if (st?.direction) {
        const isApproaching = st.direction !== 'receding';
        els.dirBadge.textContent = isApproaching ? '↓ Approaching' : '↑ Receding';
        els.dirBadge.className = `lane-dir ${isApproaching ? 'dir-approaching' : 'dir-receding'}`;
      }

      els.countPill.textContent = `${count} veh`;
      els.speedVal.textContent = count > 0 ? `${laneAvg.toFixed(1)} km/h` : '— km/h';
      els.speedSub.textContent =
        laneAlerts > 0
          ? `Max ${laneMax.toFixed(0)} · ${laneAlerts} ALERT`
          : count > 0
            ? `Max ${laneMax.toFixed(0)} km/h`
            : 'Clear';

      els.card.classList.toggle('lane-occupied', count > 0);
      els.card.classList.toggle('lane-alert', laneAlerts > 0);
    }
  }

  dispose() {
    if (this._trailingTimer) {
      clearTimeout(this._trailingTimer);
      this._trailingTimer = null;
    }
  }
}

export default HighwayHud;
