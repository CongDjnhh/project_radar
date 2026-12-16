/**
 * SettingsPanel.js - Collapsible Highway Geometry, Simulation & Hardware UART Drawer
 *
 * Houses highway lane configuration (2+2 Bidirectional vs 4-Lane One-Way,
 * lane width, radar mount height, speed limit), mock scenario selection,
 * point cloud / motion trail toggles, and real AWR2944PEVM UART (3.125M Data /
 * 115200 CLI) + .cfg profile upload controls without a bulky CLI REPL console.
 */

export const DEFAULT_SETTINGS = Object.freeze({
  mode: 'bidirectional',
  oneWayDirection: 'approaching',
  laneWidth: 3.75,
  radarMountHeight: 5.5,
  speedLimitKmh: 100,
  scenario: 'normal',
  showPoints: true,
  showTrails: true,
  dataBaud: 3125000,
});

export class SettingsPanel {
  /**
   * @param {HTMLElement|null} drawerEl
   * @param {Object} [options={}]
   * @param {HTMLElement|null} [options.backdropEl]
   * @param {HTMLElement|null} [options.toggleButtonEl]
   * @param {Object} [options.initialState]
   * @param {Function} [options.onGeometryChange] - (cfg) => void
   * @param {Function} [options.onScenarioChange] - (scenario) => void
   * @param {Function} [options.onDisplayChange] - ({ showPoints, showTrails }) => void
   * @param {Function} [options.onBaudChange] - (baud) => void
   * @param {Function} [options.onConnectData] - () => void
   * @param {Function} [options.onConnectCli] - () => void
   * @param {Function} [options.onRequestSendCfg] - () => void
   * @param {Document} [options.document]
   */
  constructor(drawerEl, options = {}) {
    this.drawerEl = drawerEl || null;
    this.backdropEl = options.backdropEl || null;
    this.toggleButtonEl = options.toggleButtonEl || null;
    this.doc =
      options.document ||
      (drawerEl && drawerEl.ownerDocument) ||
      (typeof document !== 'undefined' ? document : null);

    this.state = { ...DEFAULT_SETTINGS, ...(options.initialState || {}) };
    this._isOpen = false;

    this.onGeometryChange =
      typeof options.onGeometryChange === 'function' ? options.onGeometryChange : null;
    this.onScenarioChange =
      typeof options.onScenarioChange === 'function' ? options.onScenarioChange : null;
    this.onDisplayChange =
      typeof options.onDisplayChange === 'function' ? options.onDisplayChange : null;
    this.onBaudChange = typeof options.onBaudChange === 'function' ? options.onBaudChange : null;
    this.onConnectData = typeof options.onConnectData === 'function' ? options.onConnectData : null;
    this.onConnectCli = typeof options.onConnectCli === 'function' ? options.onConnectCli : null;
    this.onRequestSendCfg =
      typeof options.onRequestSendCfg === 'function' ? options.onRequestSendCfg : null;

    this.dom = {};

    if (this.drawerEl && this.doc) {
      this._buildDOM();
      this._syncControlsFromState();
      this.close();
    }
  }

  _el(tag, className = '', text = '') {
    const node = this.doc.createElement(tag);
    if (className) node.className = className;
    if (text !== undefined && text !== null && text !== '') node.textContent = text;
    return node;
  }

  _buildDOM() {
    this.drawerEl.replaceChildren();

    // Header
    const header = this._el('div', 'drawer-header');
    const title = this._el('span', 'drawer-title', 'HIGHWAY & RADAR SETTINGS');
    const closeBtn = this._el('button', 'btn btn-xs btn-outline', '✕ Close');
    closeBtn.type = 'button';
    closeBtn.setAttribute('aria-label', 'Close settings drawer');
    closeBtn.addEventListener('click', () => this.close());
    header.appendChild(title);
    header.appendChild(closeBtn);
    this.drawerEl.appendChild(header);

    const body = this._el('div', 'drawer-body');

    // Section 1: Highway Geometry
    const geoSec = this._el('section', 'settings-section');
    geoSec.appendChild(this._el('div', 'settings-section-title', 'HIGHWAY GEOMETRY'));

    const modeSelect = this._addSelectField(geoSec, 'set-highway-mode', 'Highway Mode', [
      { value: 'bidirectional', label: '2+2 Bidirectional' },
      { value: 'oneway', label: '4-Lane One-Way' },
    ]);

    const { row: dirRow, select: dirSelect } = this._addSelectFieldWithRow(
      geoSec,
      'set-oneway-dir',
      'One-Way Flow',
      [
        { value: 'approaching', label: 'Approaching (↓)' },
        { value: 'receding', label: 'Receding (↑)' },
      ]
    );

    const laneWidthInput = this._addNumberField(geoSec, 'set-lane-width', 'Lane Width (m)', {
      min: 2.5,
      max: 5.5,
      step: 0.05,
      value: this.state.laneWidth,
    });

    const mountHeightInput = this._addNumberField(
      geoSec,
      'set-mount-height',
      'Radar Height (m)',
      {
        min: 2.0,
        max: 15.0,
        step: 0.1,
        value: this.state.radarMountHeight,
      }
    );

    const speedLimitInput = this._addNumberField(
      geoSec,
      'set-speed-limit',
      'Speed Limit (km/h)',
      {
        min: 30,
        max: 200,
        step: 5,
        value: this.state.speedLimitKmh,
      }
    );

    body.appendChild(geoSec);

    // Section 2: Mock Traffic Scenario
    const simSec = this._el('section', 'settings-section');
    simSec.appendChild(this._el('div', 'settings-section-title', 'MOCK SIMULATION'));
    const scenarioSelect = this._addSelectField(simSec, 'set-mock-scenario', 'Mock Scenario', [
      { value: 'normal', label: 'Normal' },
      { value: 'rush_hour', label: 'Rush Hour' },
      { value: 'overspeed', label: 'Overspeed' },
      { value: 'mixed_vehicles', label: 'Mixed Vehicles' },
    ]);
    body.appendChild(simSec);

    // Section 3: Display Layers
    const dispSec = this._el('section', 'settings-section');
    dispSec.appendChild(this._el('div', 'settings-section-title', 'DISPLAY LAYERS'));
    const chkPoints = this._addCheckboxRow(dispSec, 'set-show-points', 'Show Point Cloud (TLV 1)', true);
    const chkTrails = this._addCheckboxRow(dispSec, 'set-show-trails', 'Show Motion Trails', true);
    body.appendChild(dispSec);

    // Section 4: AWR2944PEVM Hardware UART & .cfg
    const hwSec = this._el('section', 'settings-section');
    hwSec.appendChild(this._el('div', 'settings-section-title', 'AWR2944PEVM HARDWARE UART'));

    const baudInput = this._addNumberField(hwSec, 'set-data-baud', 'Data UART Baud', {
      min: 9600,
      max: 12000000,
      step: 1,
      value: this.state.dataBaud,
    });
    const datalist = this._el('datalist');
    datalist.id = 'highway-baud-presets';
    for (const [val, lbl] of [
      ['3125000', 'AWR2944P (3.125M)'],
      ['921600', 'Standard (921.6k)'],
    ]) {
      const opt = this._el('option');
      opt.value = val;
      opt.label = lbl;
      datalist.appendChild(opt);
    }
    baudInput.setAttribute('list', datalist.id);
    hwSec.appendChild(datalist);

    const uartBtnRow = this._el('div', 'settings-btn-row');
    const btnConnectData = this._el(
      'button',
      'btn btn-sm btn-primary',
      'Connect Data UART (3.125M)'
    );
    btnConnectData.id = 'drawer-btn-connect-data';
    btnConnectData.type = 'button';

    const btnConnectCli = this._el('button', 'btn btn-sm btn-secondary', 'Connect CLI (115.2k)');
    btnConnectCli.id = 'drawer-btn-connect-cli';
    btnConnectCli.type = 'button';

    uartBtnRow.appendChild(btnConnectData);
    uartBtnRow.appendChild(btnConnectCli);
    hwSec.appendChild(uartBtnRow);

    const cfgBtnRow = this._el('div', 'settings-btn-row');
    const btnSendCfg = this._el('button', 'btn btn-sm btn-secondary', 'Load & Send .cfg');
    btnSendCfg.id = 'drawer-btn-send-cfg';
    btnSendCfg.type = 'button';
    cfgBtnRow.appendChild(btnSendCfg);
    hwSec.appendChild(cfgBtnRow);

    const cfgStatus = this._el(
      'output',
      'cfg-status-readout',
      'UART idle · Data 3,125,000 / CLI 115,200'
    );
    cfgStatus.id = 'drawer-cfg-status';
    hwSec.appendChild(cfgStatus);

    body.appendChild(hwSec);
    this.drawerEl.appendChild(body);

    this.dom = {
      modeSelect,
      dirRow,
      dirSelect,
      laneWidthInput,
      mountHeightInput,
      speedLimitInput,
      scenarioSelect,
      chkPoints,
      chkTrails,
      baudInput,
      btnConnectData,
      btnConnectCli,
      btnSendCfg,
      cfgStatus,
    };

    // Event bindings
    const emitGeometry = () => {
      const mode = modeSelect.value === 'oneway' ? 'oneway' : 'bidirectional';
      const oneWayDirection = dirSelect.value === 'receding' ? 'receding' : 'approaching';
      const laneWidth = this._clampNumber(laneWidthInput.value, 2.5, 5.5, this.state.laneWidth);
      const radarMountHeight = this._clampNumber(
        mountHeightInput.value,
        2.0,
        15.0,
        this.state.radarMountHeight
      );
      const speedLimitKmh = this._clampNumber(
        speedLimitInput.value,
        30,
        200,
        this.state.speedLimitKmh
      );

      this.state.mode = mode;
      this.state.oneWayDirection = oneWayDirection;
      this.state.laneWidth = laneWidth;
      this.state.radarMountHeight = radarMountHeight;
      this.state.speedLimitKmh = speedLimitKmh;
      dirRow.hidden = mode !== 'oneway';

      if (this.onGeometryChange) {
        this.onGeometryChange({
          mode,
          oneWayDirection,
          laneWidth,
          medianWidth: mode === 'bidirectional' ? 1.5 : 0,
          radarMountHeight,
          speedLimitKmh,
        });
      }
    };

    modeSelect.addEventListener('change', emitGeometry);
    dirSelect.addEventListener('change', emitGeometry);
    laneWidthInput.addEventListener('change', () => {
      emitGeometry();
      laneWidthInput.value = String(this.state.laneWidth);
    });
    mountHeightInput.addEventListener('change', () => {
      emitGeometry();
      mountHeightInput.value = String(this.state.radarMountHeight);
    });
    speedLimitInput.addEventListener('change', () => {
      emitGeometry();
      speedLimitInput.value = String(this.state.speedLimitKmh);
    });

    scenarioSelect.addEventListener('change', () => {
      this.state.scenario = scenarioSelect.value;
      if (this.onScenarioChange) this.onScenarioChange(this.state.scenario);
    });

    const emitDisplay = () => {
      this.state.showPoints = chkPoints.checked;
      this.state.showTrails = chkTrails.checked;
      if (this.onDisplayChange) {
        this.onDisplayChange({
          showPoints: this.state.showPoints,
          showTrails: this.state.showTrails,
        });
      }
    };
    chkPoints.addEventListener('change', emitDisplay);
    chkTrails.addEventListener('change', emitDisplay);

    baudInput.addEventListener('change', () => {
      const parsed = Math.round(Number(baudInput.value));
      if (Number.isInteger(parsed) && parsed > 0) {
        this.state.dataBaud = parsed;
        if (this.onBaudChange) this.onBaudChange(parsed);
      } else {
        baudInput.value = String(this.state.dataBaud);
      }
    });

    btnConnectData.addEventListener('click', () => {
      if (this.onConnectData) this.onConnectData();
    });
    btnConnectCli.addEventListener('click', () => {
      if (this.onConnectCli) this.onConnectCli();
    });
    btnSendCfg.addEventListener('click', () => {
      if (this.onRequestSendCfg) this.onRequestSendCfg();
    });

    if (this.backdropEl) {
      this.backdropEl.addEventListener('click', () => this.close());
    }
    if (this.toggleButtonEl) {
      this.toggleButtonEl.addEventListener('click', () => this.toggle());
    }
  }

  _addSelectField(parent, id, labelText, options) {
    return this._addSelectFieldWithRow(parent, id, labelText, options).select;
  }

  _addSelectFieldWithRow(parent, id, labelText, options) {
    const row = this._el('div', 'settings-field');
    const lbl = this._el('label', '', labelText);
    lbl.htmlFor = id;
    const select = this._el('select', 'form-select-sm');
    select.id = id;
    for (const opt of options) {
      const o = this._el('option', '', opt.label);
      o.value = opt.value;
      select.appendChild(o);
    }
    row.appendChild(lbl);
    row.appendChild(select);
    parent.appendChild(row);
    return { row, select };
  }

  _addNumberField(parent, id, labelText, attrs) {
    const row = this._el('div', 'settings-field');
    const lbl = this._el('label', '', labelText);
    lbl.htmlFor = id;
    const input = this._el('input', 'form-input-sm settings-input-mono');
    input.id = id;
    input.type = 'number';
    if (attrs.min !== undefined) input.min = String(attrs.min);
    if (attrs.max !== undefined) input.max = String(attrs.max);
    if (attrs.step !== undefined) input.step = String(attrs.step);
    input.value = String(attrs.value);
    row.appendChild(lbl);
    row.appendChild(input);
    parent.appendChild(row);
    return input;
  }

  _addCheckboxRow(parent, id, labelText, checked) {
    const row = this._el('label', 'settings-toggle-row');
    row.htmlFor = id;
    const span = this._el('span', '', labelText);
    const input = this._el('input');
    input.id = id;
    input.type = 'checkbox';
    input.checked = Boolean(checked);
    row.appendChild(span);
    row.appendChild(input);
    parent.appendChild(row);
    return input;
  }

  _clampNumber(raw, min, max, fallback) {
    const num = Number(raw);
    if (!Number.isFinite(num)) return fallback;
    return Math.max(min, Math.min(max, num));
  }

  _syncControlsFromState() {
    if (!this.dom.modeSelect) return;
    this.dom.modeSelect.value = this.state.mode;
    this.dom.dirSelect.value = this.state.oneWayDirection;
    this.dom.dirRow.hidden = this.state.mode !== 'oneway';
    this.dom.laneWidthInput.value = String(this.state.laneWidth);
    this.dom.mountHeightInput.value = String(this.state.radarMountHeight);
    this.dom.speedLimitInput.value = String(this.state.speedLimitKmh);
    this.dom.scenarioSelect.value = this.state.scenario;
    this.dom.chkPoints.checked = Boolean(this.state.showPoints);
    this.dom.chkTrails.checked = Boolean(this.state.showTrails);
    this.dom.baudInput.value = String(this.state.dataBaud);
  }

  open() {
    this._isOpen = true;
    if (this.drawerEl) this.drawerEl.hidden = false;
    if (this.backdropEl) this.backdropEl.hidden = false;
    if (this.toggleButtonEl) {
      this.toggleButtonEl.setAttribute('aria-expanded', 'true');
      this.toggleButtonEl.classList.add('active');
    }
  }

  close() {
    this._isOpen = false;
    if (this.drawerEl) this.drawerEl.hidden = true;
    if (this.backdropEl) this.backdropEl.hidden = true;
    if (this.toggleButtonEl) {
      this.toggleButtonEl.setAttribute('aria-expanded', 'false');
      this.toggleButtonEl.classList.remove('active');
    }
  }

  toggle() {
    if (this._isOpen) this.close();
    else this.open();
  }

  isOpen() {
    return this._isOpen;
  }

  getState() {
    return { ...this.state };
  }

  setHardwareState({ dataConnected = false, cliConnected = false, dataBaud = this.state.dataBaud } = {}) {
    if (Number.isFinite(dataBaud) && dataBaud > 0) {
      this.state.dataBaud = dataBaud;
      if (this.dom.baudInput) this.dom.baudInput.value = String(dataBaud);
    }
    if (this.dom.btnConnectData) {
      this.dom.btnConnectData.textContent = dataConnected
        ? 'Disconnect Data UART'
        : `Connect Data UART (${(this.state.dataBaud / 1e6).toFixed(3).replace(/\.?0+$/, '')}M)`;
      this.dom.btnConnectData.className = dataConnected
        ? 'btn btn-sm btn-danger'
        : 'btn btn-sm btn-primary';
    }
    if (this.dom.btnConnectCli) {
      this.dom.btnConnectCli.textContent = cliConnected ? 'Disconnect CLI' : 'Connect CLI (115.2k)';
      this.dom.btnConnectCli.className = cliConnected
        ? 'btn btn-sm btn-danger'
        : 'btn btn-sm btn-secondary';
    }
  }

  setCfgStatus(message, tone = 'neutral') {
    const el = this.dom.cfgStatus;
    if (!el) return;
    el.textContent = message;
    el.classList.remove('status-ok', 'status-error');
    if (tone === 'ok') el.classList.add('status-ok');
    else if (tone === 'error') el.classList.add('status-error');
  }
}

export default SettingsPanel;
