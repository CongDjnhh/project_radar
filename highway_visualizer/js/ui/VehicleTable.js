/**
 * VehicleTable.js - High-Performance Active Highway Vehicles Telemetry Table
 *
 * Pre-allocates 64 pooled <tr> rows updated in-place at 10 Hz to avoid layout thrashing.
 * Columns: [ID | Lane | Class | Speed (km/h) | Vr (m/s) | Range (m) | Status]
 * Supports row click-to-focus, lane filtering, and CSV/JSON snapshot export.
 */

export const MAX_VEHICLE_ROWS = 64;
export const DEFAULT_TABLE_THROTTLE_MS = 100;

const CLASS_LABELS = Object.freeze({
  sedan: 'Sedan',
  suv: 'SUV',
  truck: 'Truck',
  motorcycle: 'Moto',
});

function formatClassName(rawClass) {
  const key = String(rawClass || 'sedan').toLowerCase();
  return CLASS_LABELS[key] || (key.charAt(0).toUpperCase() + key.slice(1));
}

export function classifySpeedStatus(vehicle, speedLimitKmh = 100) {
  const speed = Number(vehicle?.speedKmh) || 0;
  const limit = Number.isFinite(speedLimitKmh) && speedLimitKmh > 0 ? speedLimitKmh : 100;
  if (vehicle?.isOverspeed || speed > limit) {
    return { label: 'Overspeed', className: 'status-overspeed' };
  }
  if (speed >= limit * 0.85) {
    return { label: 'Fast', className: 'status-fast' };
  }
  return { label: 'Normal', className: 'status-normal' };
}

export class VehicleTable {
  /**
   * @param {HTMLElement|null} container
   * @param {Object} [options={}]
   * @param {number} [options.maxRows=64]
   * @param {number} [options.throttleMs=100]
   * @param {number} [options.speedLimitKmh=100]
   * @param {Function} [options.onSelectVehicle] - Callback (vehicle|null, trackId|null) => void
   * @param {Function} [options.onClearLaneFilter] - Callback () => void
   * @param {Document} [options.document]
   */
  constructor(container, options = {}) {
    this.container = container || null;
    this.doc =
      options.document ||
      (container && container.ownerDocument) ||
      (typeof document !== 'undefined' ? document : null);

    this.maxRows = Number.isInteger(options.maxRows) && options.maxRows > 0 ? options.maxRows : MAX_VEHICLE_ROWS;
    this.throttleMs = Number.isFinite(options.throttleMs) ? options.throttleMs : DEFAULT_TABLE_THROTTLE_MS;
    this.speedLimitKmh = Number.isFinite(options.speedLimitKmh) ? options.speedLimitKmh : 100;

    this.onSelectVehicle = typeof options.onSelectVehicle === 'function' ? options.onSelectVehicle : null;
    this.onClearLaneFilter =
      typeof options.onClearLaneFilter === 'function' ? options.onClearLaneFilter : null;

    this.allVehicles = [];
    this.visibleVehicles = [];
    this.selectedTrackId = null;
    this.laneFilter = null;

    this._lastRenderAt = 0;
    this._trailingTimer = null;
    this._pendingVehicles = null;
    this.rowPool = [];

    if (this.container && this.doc) {
      this._buildDOM();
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

    // Header bar
    const header = this._el('div', 'vehicle-panel-header');
    const titleGroup = this._el('div', 'vehicle-title-group');
    const title = this._el('span', 'vehicle-panel-title', 'ACTIVE VEHICLES');
    this.countBadge = this._el('span', 'telemetry-count-badge', '0 ACTIVE');

    this.laneFilterChip = this._el('button', 'lane-filter-chip', '');
    this.laneFilterChip.type = 'button';
    this.laneFilterChip.hidden = true;
    this.laneFilterChip.title = 'Click to clear lane filter';
    this.laneFilterChip.addEventListener('click', () => {
      this.setLaneFilter(null);
      if (this.onClearLaneFilter) this.onClearLaneFilter();
    });

    titleGroup.appendChild(title);
    titleGroup.appendChild(this.countBadge);
    titleGroup.appendChild(this.laneFilterChip);

    const btnGroup = this._el('div', 'telemetry-btn-group');
    this.btnCsv = this._el('button', 'btn btn-xs btn-secondary', 'CSV');
    this.btnCsv.type = 'button';
    this.btnCsv.title = 'Export active vehicles to CSV';
    this.btnCsv.addEventListener('click', () => this.exportCSV());

    this.btnJson = this._el('button', 'btn btn-xs btn-secondary', 'JSON');
    this.btnJson.type = 'button';
    this.btnJson.title = 'Export active vehicles to JSON';
    this.btnJson.addEventListener('click', () => this.exportJSON());

    this.btnClear = this._el('button', 'btn btn-xs btn-outline', 'Clear');
    this.btnClear.type = 'button';
    this.btnClear.title = 'Clear selected vehicle focus';
    this.btnClear.addEventListener('click', () => this.clearSelection());

    btnGroup.appendChild(this.btnCsv);
    btnGroup.appendChild(this.btnJson);
    btnGroup.appendChild(this.btnClear);

    header.appendChild(titleGroup);
    header.appendChild(btnGroup);
    this.container.appendChild(header);

    // Table
    const wrapper = this._el('div', 'telemetry-table-wrapper');
    const table = this._el('table', 'telemetry-table');
    const thead = this._el('thead');
    const headRow = this._el('tr');
    const cols = ['ID', 'Lane', 'Class', 'Speed (km/h)', 'Vr (m/s)', 'Range (m)', 'Status'];
    for (const label of cols) {
      headRow.appendChild(this._el('th', '', label));
    }
    thead.appendChild(headRow);
    table.appendChild(thead);

    const tbody = this._el('tbody');
    this.emptyRow = this._el('tr', 'telemetry-row-empty');
    const tdEmpty = this._el('td', '', 'No active vehicles detected in view');
    tdEmpty.setAttribute('colspan', '7');
    this.emptyRow.appendChild(tdEmpty);
    tbody.appendChild(this.emptyRow);

    for (let i = 0; i < this.maxRows; i++) {
      const tr = this._el('tr', 'telemetry-row');
      tr.hidden = true;
      tr.tabIndex = 0;

      const tdId = this._el('td');
      const spanId = this._el('span', 'badge-id');
      tdId.appendChild(spanId);

      const tdLane = this._el('td');
      const spanLane = this._el('span', 'badge-lane');
      tdLane.appendChild(spanLane);

      const tdClass = this._el('td', 'cell-class');
      const tdSpeed = this._el('td', 'cell-speed');
      const tdVr = this._el('td', 'cell-vr');
      const tdRange = this._el('td');

      const tdStatus = this._el('td');
      const spanStatus = this._el('span', 'badge-status');
      tdStatus.appendChild(spanStatus);

      tr.appendChild(tdId);
      tr.appendChild(tdLane);
      tr.appendChild(tdClass);
      tr.appendChild(tdSpeed);
      tr.appendChild(tdVr);
      tr.appendChild(tdRange);
      tr.appendChild(tdStatus);

      tr.addEventListener('click', () => this._handleRowActivate(i));
      tr.addEventListener('keydown', e => {
        if (e.key === 'Enter' || e.key === ' ') {
          e.preventDefault();
          this._handleRowActivate(i);
        }
      });

      tbody.appendChild(tr);
      this.rowPool.push({
        tr,
        spanId,
        spanLane,
        tdClass,
        tdSpeed,
        tdVr,
        tdRange,
        spanStatus,
        vehicle: null,
        trackId: null,
        active: false,
      });
    }

    table.appendChild(tbody);
    wrapper.appendChild(table);
    this.container.appendChild(wrapper);
  }

  /**
   * Update speed limit threshold for Normal/Fast/Overspeed badges.
   * @param {number} speedLimitKmh
   */
  setSpeedLimit(speedLimitKmh) {
    if (Number.isFinite(speedLimitKmh) && speedLimitKmh > 0) {
      this.speedLimitKmh = speedLimitKmh;
      this._renderNow(this.allVehicles);
    }
  }

  /**
   * Filter rows by highway lane (1..4) or null to show all lanes.
   * @param {number|null} laneId
   */
  setLaneFilter(laneId) {
    this.laneFilter = Number.isInteger(laneId) ? laneId : null;
    if (this.laneFilterChip) {
      if (this.laneFilter !== null) {
        this.laneFilterChip.textContent = `L${this.laneFilter} ✕`;
        this.laneFilterChip.hidden = false;
      } else {
        this.laneFilterChip.hidden = true;
      }
    }
    this._renderNow(this.allVehicles);
  }

  /**
   * Throttled update from HighwayTracker output.
   * @param {Array<Object>} vehicles
   * @param {boolean} [immediate=false]
   */
  update(vehicles, immediate = false) {
    const safeList = Array.isArray(vehicles) ? vehicles : [];
    this.allVehicles = safeList;
    this._pendingVehicles = safeList;

    if (!this.container || !this.doc) {
      this._renderNow(safeList);
      return;
    }

    const now = typeof performance !== 'undefined' && performance.now ? performance.now() : Date.now();
    const elapsed = now - this._lastRenderAt;

    if (!immediate && elapsed < this.throttleMs) {
      if (!this._trailingTimer) {
        this._trailingTimer = setTimeout(() => {
          this._trailingTimer = null;
          this._lastRenderAt =
            typeof performance !== 'undefined' && performance.now ? performance.now() : Date.now();
          if (this._pendingVehicles) {
            this._renderNow(this._pendingVehicles);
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
    this._renderNow(safeList);
  }

  _renderNow(vehicles) {
    const filtered =
      this.laneFilter !== null
        ? vehicles.filter(v => v && Number(v.laneId) === this.laneFilter)
        : vehicles;

    // Sort by trackId ascending for stable visual scanning
    const sorted = filtered.slice().sort((a, b) => (Number(a?.trackId) || 0) - (Number(b?.trackId) || 0));
    this.visibleVehicles = sorted;

    const count = Math.min(sorted.length, this.maxRows);

    if (this.countBadge) {
      this.countBadge.textContent =
        this.laneFilter !== null
          ? `${sorted.length} / ${vehicles.length}`
          : `${vehicles.length} ACTIVE`;
      this.countBadge.classList.toggle('active', vehicles.length > 0);
    }

    if (this.emptyRow) {
      this.emptyRow.hidden = count > 0;
    }

    for (let i = 0; i < this.maxRows; i++) {
      const row = this.rowPool[i];
      if (!row) continue;

      if (i < count) {
        const v = sorted[i];
        row.active = true;
        row.vehicle = v;
        row.trackId = v.trackId;
        row.tr.hidden = false;

        const isSelected = this.selectedTrackId !== null && v.trackId === this.selectedTrackId;
        row.tr.classList.toggle('row-selected', isSelected);

        row.spanId.textContent = v.isCoasted ? `#${v.trackId}*` : `#${v.trackId}`;
        row.spanLane.textContent = Number.isInteger(v.laneId) ? `L${v.laneId}` : '—';
        row.tdClass.textContent = formatClassName(v.vehicleClass);

        const speedKmh = Number.isFinite(v.speedKmh) ? v.speedKmh : 0;
        row.tdSpeed.textContent = speedKmh.toFixed(1);

        const vr = Number.isFinite(v.vr) ? v.vr : 0;
        row.tdVr.textContent = `${vr >= 0 ? '+' : ''}${vr.toFixed(1)}`;
        row.tdVr.className = `cell-vr ${vr < -0.2 ? 'vr-approaching' : vr > 0.2 ? 'vr-receding' : ''}`.trim();

        const range = Number.isFinite(v.range)
          ? v.range
          : Math.hypot(Number(v.x) || 0, Number(v.y) || 0, Number(v.z) || 0);
        row.tdRange.textContent = range.toFixed(1);

        const status = classifySpeedStatus(v, this.speedLimitKmh);
        row.spanStatus.textContent = status.label;
        row.spanStatus.className = `badge-status ${status.className}`;
      } else if (row.active) {
        row.active = false;
        row.vehicle = null;
        row.trackId = null;
        row.tr.hidden = true;
        row.tr.classList.remove('row-selected');
      }
    }
  }

  _handleRowActivate(index) {
    const row = this.rowPool[index];
    if (!row || !row.active || !row.vehicle) return;
    if (this.selectedTrackId === row.trackId) {
      this.clearSelection();
    } else {
      this.selectVehicle(row.trackId, row.vehicle, true);
    }
  }

  /**
   * Select a vehicle row and optionally fire selection callback.
   * @param {number|null} trackId
   * @param {Object|null} [vehicle=null]
   * @param {boolean} [emit=true]
   */
  selectVehicle(trackId, vehicle = null, emit = false) {
    this.selectedTrackId = trackId !== null && trackId !== undefined ? trackId : null;
    let matched = vehicle;

    for (const row of this.rowPool) {
      const isMatch = row.active && this.selectedTrackId !== null && row.trackId === this.selectedTrackId;
      row.tr.classList.toggle('row-selected', isMatch);
      if (isMatch && !matched) matched = row.vehicle;
    }

    if (emit && this.onSelectVehicle) {
      this.onSelectVehicle(matched || null, this.selectedTrackId);
    }
  }

  clearSelection(emit = true) {
    this.selectedTrackId = null;
    for (const row of this.rowPool) {
      row.tr.classList.remove('row-selected');
    }
    if (emit && this.onSelectVehicle) {
      this.onSelectVehicle(null, null);
    }
  }

  getSnapshot() {
    return this.visibleVehicles.map(v => {
      const status = classifySpeedStatus(v, this.speedLimitKmh);
      const range = Number.isFinite(v.range)
        ? v.range
        : Math.hypot(Number(v.x) || 0, Number(v.y) || 0, Number(v.z) || 0);
      return {
        trackId: v.trackId,
        laneId: v.laneId ?? null,
        vehicleClass: v.vehicleClass || 'sedan',
        speedKmh: Number((Number(v.speedKmh) || 0).toFixed(2)),
        vrMs: Number((Number(v.vr) || 0).toFixed(2)),
        rangeM: Number(range.toFixed(2)),
        xM: Number((Number(v.x) || 0).toFixed(2)),
        yM: Number((Number(v.y) || 0).toFixed(2)),
        direction: v.direction || '',
        status: status.label,
      };
    });
  }

  exportCSV(filename = null) {
    const snapshot = this.getSnapshot();
    const headers = ['ID', 'Lane', 'Class', 'Speed_kmh', 'Vr_mps', 'Range_m', 'X_m', 'Y_m', 'Direction', 'Status'];
    const lines = [headers.join(',')];
    for (const item of snapshot) {
      lines.push(
        [
          item.trackId,
          item.laneId ?? '',
          item.vehicleClass,
          item.speedKmh.toFixed(1),
          item.vrMs.toFixed(2),
          item.rangeM.toFixed(1),
          item.xM.toFixed(2),
          item.yM.toFixed(2),
          item.direction,
          item.status,
        ].join(',')
      );
    }
    const content = lines.join('\r\n');
    this._download(content, filename || `highway_vehicles_${Date.now()}.csv`, 'text/csv;charset=utf-8;');
    return content;
  }

  exportJSON(filename = null) {
    const snapshot = this.getSnapshot();
    const payload = {
      exportedAt: new Date().toISOString(),
      speedLimitKmh: this.speedLimitKmh,
      laneFilter: this.laneFilter,
      vehicleCount: snapshot.length,
      vehicles: snapshot,
    };
    const content = JSON.stringify(payload, null, 2);
    this._download(
      content,
      filename || `highway_vehicles_${Date.now()}.json`,
      'application/json;charset=utf-8;'
    );
    return content;
  }

  _download(content, filename, mimeType) {
    if (typeof Blob === 'undefined' || !this.doc?.createElement) return;
    const urlApi = (this.doc.defaultView || globalThis).URL || globalThis.URL;
    if (!urlApi?.createObjectURL) return;
    const blob = new Blob([content], { type: mimeType });
    const url = urlApi.createObjectURL(blob);
    const a = this.doc.createElement('a');
    a.href = url;
    a.download = filename;
    (this.doc.body || this.doc.documentElement)?.appendChild?.(a);
    a.click?.();
    a.remove?.();
    setTimeout(() => urlApi.revokeObjectURL?.(url), 0);
  }

  clear() {
    this.update([], true);
  }

  dispose() {
    if (this._trailingTimer) {
      clearTimeout(this._trailingTimer);
      this._trailingTimer = null;
    }
  }
}

export default VehicleTable;
