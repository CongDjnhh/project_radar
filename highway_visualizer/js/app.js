/**
 * app.js - Highway Traffic Operations Radar Visualizer Orchestrator
 *
 * Streams binary AWR2944P UART frames (Mock, WebSerial 3.125M, WebSocket, or Replay)
 * through PacketSyncBuffer -> TLVParser.parseFrame -> HighwayTracker ->
 * 3D WebGL Highway (RendererEngine + HighwayScene + VehiclePool + LabelOverlay),
 * 2D BEV Top-Down Canvas (BevCanvasRenderer), KPI/Lane HUD (HighwayHud),
 * Active Vehicles Telemetry Table (VehicleTable), and Settings Drawer (SettingsPanel).
 */

import { PacketSyncBuffer } from './protocol/PacketSyncBuffer.js';
import { TLVParser } from './protocol/TLVParser.js';
import { AWR2944HighwayMock } from './protocol/AWR2944HighwayMock.js';
import { WebSerialManager } from './ingestion/WebSerialManager.js';
import { WebSocketManager } from './ingestion/WebSocketManager.js';
import { ReplayEngine } from './ingestion/ReplayEngine.js';
import { HighwayGeometry } from './tracking/HighwayGeometry.js';
import { HighwayTracker } from './tracking/HighwayTracker.js';
import { RendererEngine } from './engine/RendererEngine.js';
import { HighwayScene } from './engine/HighwayScene.js';
import { VehiclePool } from './engine/VehiclePool.js';
import { BevCanvasRenderer } from './engine/BevCanvasRenderer.js';
import { LabelOverlay } from './engine/LabelOverlay.js';
import { HighwayHud } from './ui/HighwayHud.js';
import { VehicleTable } from './ui/VehicleTable.js';
import { SettingsPanel, DEFAULT_SETTINGS } from './ui/SettingsPanel.js';

let THREE = globalThis.THREE || null;
if (!THREE) {
  try {
    const mod = await import('three');
    THREE = mod.default || mod;
  } catch {
    try {
      const mod = await import('../vendor/three.module.js');
      THREE = mod.default || mod;
    } catch {
      THREE = null;
    }
  }
}

export class HighwayVisualizerApp {
  /**
   * @param {Object} [options={}]
   * @param {Document} [options.document]
   */
  constructor(options = {}) {
    this.doc = options.document || (typeof document !== 'undefined' ? document : null);
    this.three = options.threeInstance || THREE;

    // Runtime state
    this.source = 'mock'; // 'mock' | 'serial' | 'ws' | 'replay'
    this.viewMode = 'split'; // 'split' | '3d' | 'bev'
    this.cameraPreset = 'iso'; // 'iso' | 'top' | 'gantry'
    this.isPaused = false;
    this.isRecording = false;
    this.selectedTrackId = null;
    this.selectedLaneId = null;

    this.displayOptions = {
      showPoints: DEFAULT_SETTINGS.showPoints,
      showTrails: DEFAULT_SETTINGS.showTrails,
    };
    this.dataBaud = DEFAULT_SETTINGS.dataBaud;
    this.cliBaud = 115200;
    this.scenario = DEFAULT_SETTINGS.scenario;

    // Frame & rate metrics
    this.frameCount = 0;
    this.fps = 0;
    this._fpsWindowFrames = 0;
    this._fpsWindowStart =
      typeof performance !== 'undefined' && performance.now ? performance.now() : Date.now();
    this._lastFramePerfMs = 0;
    this._lastRenderMs = 0;
    this._rafId = null;

    // Raw .bin capture chunks for mock/fallback recording
    this._captureChunks = [];
    this._captureBytes = 0;

    // Tracking state
    this.latestTrackingOutput = null;

    // Subsystems
    this.geometry = null;
    this.tracker = null;
    this.syncBuffer = null;
    this.mock = null;
    this.serialManager = null;
    this.wsManager = null;
    this.replayEngine = null;

    this.rendererEngine = null;
    this.highwayScene = null;
    this.vehiclePool = null;
    this.bevRenderer = null;
    this.labelOverlay = null;

    this.highwayHud = null;
    this.vehicleTable = null;
    this.settingsPanel = null;

    this.dom = {};
    this._raycaster = this.three ? new this.three.Raycaster() : null;
    this._ndcPointer = this.three ? new this.three.Vector2() : null;
  }

  /**
   * Initialize tracking, 3D/2D renderers, UI modules, ingestion sources, and auto-start Mock UART.
   */
  init() {
    this._cacheDOM();

    // 1. Shared highway geometry & Kalman tracker
    this.geometry = new HighwayGeometry({
      mode: DEFAULT_SETTINGS.mode,
      oneWayDirection: DEFAULT_SETTINGS.oneWayDirection,
      laneWidth: DEFAULT_SETTINGS.laneWidth,
      medianWidth: 1.5,
      radarMountHeight: DEFAULT_SETTINGS.radarMountHeight,
      speedLimitKmh: DEFAULT_SETTINGS.speedLimitKmh,
    });
    this.tracker = new HighwayTracker(this.geometry);

    // 2. Binary packet synchronizer
    this.syncBuffer = new PacketSyncBuffer();

    // 3. 3D WebGL Engine + Highway Scene + Vehicle Pool + Projected Labels + 2D BEV
    if (this.dom.highway3dContainer) {
      this.rendererEngine = new RendererEngine(this.dom.highway3dContainer, {
        performanceMode: 'balanced',
      });
      this.highwayScene = new HighwayScene(this.rendererEngine.getScene(), this.geometry);
      this.vehiclePool = new VehiclePool(this.rendererEngine.getScene());
      if (this.dom.labelOverlay) {
        this.labelOverlay = new LabelOverlay(
          this.dom.labelOverlay,
          this.rendererEngine.getCamera()
        );
      }
      this.rendererEngine.setCameraPreset(this.cameraPreset);
    }

    if (this.dom.bevCanvas) {
      this.bevRenderer = new BevCanvasRenderer(this.dom.bevCanvas, this.geometry);
    }

    // 4. UI Components
    this.highwayHud = new HighwayHud(this.dom.highwayHud, {
      lanes: this.geometry.getLanes(),
      highwayMode: this.geometry.getConfig().mode,
      speedLimitKmh: this.geometry.getConfig().speedLimitKmh,
      onSelectLane: laneId => this._onSelectLane(laneId),
    });

    this.vehicleTable = new VehicleTable(this.dom.vehiclePanel, {
      speedLimitKmh: this.geometry.getConfig().speedLimitKmh,
      onSelectVehicle: (vehicle, trackId) => this._onSelectVehicle(vehicle, trackId, true),
      onClearLaneFilter: () => {
        this.selectedLaneId = null;
        this.highwayHud?.setSelectedLane(null);
      },
    });

    this.settingsPanel = new SettingsPanel(this.dom.settingsDrawer, {
      backdropEl: this.dom.settingsBackdrop,
      toggleButtonEl: this.dom.btnSettingsToggle,
      initialState: {
        ...DEFAULT_SETTINGS,
        dataBaud: this.dataBaud,
      },
      onGeometryChange: cfg => this._applyGeometryConfig(cfg),
      onScenarioChange: scenario => this._applyMockScenario(scenario),
      onDisplayChange: opts => this._applyDisplayOptions(opts),
      onBaudChange: baud => this._applyDataBaud(baud),
      onConnectData: () => this._toggleSerialData(),
      onConnectCli: () => this._toggleSerialCli(),
      onRequestSendCfg: () => this.dom.cfgFileInput?.click(),
    });

    // 5. Ingestion Subsystems
    this.mock = new AWR2944HighwayMock({
      fps: 20,
      scenario: this.scenario,
      highwayMode: DEFAULT_SETTINGS.mode,
      oneWayDirection: DEFAULT_SETTINGS.oneWayDirection,
      laneWidth: DEFAULT_SETTINGS.laneWidth,
      medianWidth: 1.5,
      radarMountHeight: DEFAULT_SETTINGS.radarMountHeight,
      speedLimitKmh: DEFAULT_SETTINGS.speedLimitKmh,
    });

    this.serialManager = new WebSerialManager({
      dataBaud: this.dataBaud,
      dataBaudRate: this.dataBaud,
      cliBaud: this.cliBaud,
      cliBaudRate: this.cliBaud,
      onFrame: frame => {
        if (this.source === 'serial' && !this.isPaused) {
          this.dispatchFrame(frame);
        }
      },
      onRawData: chunk => {
        if (this.source === 'serial') {
          this._recordCaptureChunk(chunk);
        }
      },
      onStatusChange: status => this._onSerialStatusChange(status),
      onError: err => this._reportError('WebSerial', err),
      onDisconnect: info =>
        this._reportError(
          `${info?.portType === 'cli' ? 'CLI' : 'Data'} UART disconnected`,
          info?.error
        ),
    });

    this.wsManager = new WebSocketManager({
      url: this.dom.wsUrlInput?.value || 'ws://127.0.0.1:8081',
      onFrame: frame => {
        if (this.source === 'ws' && !this.isPaused) {
          this.dispatchFrame(frame);
        }
      },
      onData: chunk => {
        if (this.source === 'ws') {
          this._recordCaptureChunk(chunk);
        }
      },
      onStatusChange: state => this._onWsStatusChange(state),
      onError: err => this._reportError('WebSocket', err),
    });

    this.replayEngine = new ReplayEngine();
    this._bindReplayCallbacks();

    // 6. Bind DOM, canvas picking, split resize, and keyboard shortcuts
    this._bindEvents();
    this.setViewMode('split');
    this.setCameraPreset('iso');

    // 7. Start 60 FPS render loop and immediately launch Mock AWR2944P UART
    this._startRenderLoop();
    this.setSource('mock');
  }

  _cacheDOM() {
    const doc = this.doc;
    if (!doc || typeof doc.getElementById !== 'function') return;
    this.dom = {
      appRoot: doc.getElementById('app-root'),
      connectionStatus: doc.getElementById('connection-status'),
      sourceSelect: doc.getElementById('source-select'),
      serialGroup: doc.getElementById('serial-controls-group'),
      wsGroup: doc.getElementById('ws-controls-group'),
      replayGroup: doc.getElementById('replay-controls-group'),
      btnConnectData: doc.getElementById('btn-connect-data'),
      btnToolbarSendCfg: doc.getElementById('btn-toolbar-send-cfg'),
      cfgFileInput: doc.getElementById('cfg-file-input'),
      wsUrlInput: doc.getElementById('ws-url-input'),
      btnConnectWs: doc.getElementById('btn-connect-ws'),
      btnLoadReplay: doc.getElementById('btn-load-replay'),
      replayFileInput: doc.getElementById('replay-file-input'),
      btnReplayBack: doc.getElementById('btn-replay-back'),
      btnReplayStep: doc.getElementById('btn-replay-step'),
      replaySpeed: doc.getElementById('replay-speed'),
      replayTimeline: doc.getElementById('replay-timeline'),
      replayCounter: doc.getElementById('replay-frame-counter'),
      btnPlayPause: doc.getElementById('btn-play-pause'),
      btnRecordBin: doc.getElementById('btn-record-bin'),
      btnSettingsToggle: doc.getElementById('btn-settings-toggle'),
      viewModeButtons: doc.querySelectorAll('button[data-view-mode]'),
      cameraPresetButtons: doc.querySelectorAll('button[data-camera-preset]'),
      highwayHud: doc.getElementById('highway-hud'),
      viewportContainer: doc.getElementById('viewport-container'),
      pane3d: doc.getElementById('pane-3d'),
      paneBev: doc.getElementById('pane-bev'),
      splitDivider: doc.getElementById('split-divider'),
      highway3dContainer: doc.getElementById('highway-3d-container'),
      labelOverlay: doc.getElementById('label-overlay'),
      bevCanvas: doc.getElementById('bev-canvas'),
      vehiclePanel: doc.getElementById('vehicle-panel'),
      settingsDrawer: doc.getElementById('settings-drawer'),
      settingsBackdrop: doc.getElementById('settings-backdrop'),
    };
  }

  _bindReplayCallbacks() {
    if (!this.replayEngine) return;
    const onFrame = frame => {
      if (this.source === 'replay') {
        this.dispatchFrame(frame);
        this._updateReplayUi();
      }
    };
    const onState = () => this._updateReplayUi();
    const onLoaded = () => {
      this.tracker?.reset();
      this._updateReplayUi();
    };
    const onErr = err => this._reportError('Replay', err);

    if (typeof this.replayEngine.onFrame === 'function') this.replayEngine.onFrame(onFrame);
    else this.replayEngine.onFrameCallback = onFrame;

    if (typeof this.replayEngine.onStateChange === 'function')
      this.replayEngine.onStateChange(onState);
    else this.replayEngine.onStateChangeCallback = onState;

    if (typeof this.replayEngine.onLoaded === 'function') this.replayEngine.onLoaded(onLoaded);
    else this.replayEngine.onLoadedCallback = onLoaded;

    if (typeof this.replayEngine.onError === 'function') this.replayEngine.onError(onErr);
    else this.replayEngine.onErrorCallback = onErr;
  }

  _bindEvents() {
    const dom = this.dom;

    // Source selector
    dom.sourceSelect?.addEventListener('change', e => {
      this.setSource(e.target.value);
    });

    // Serial toolbar shortcuts
    dom.btnConnectData?.addEventListener('click', () => this._toggleSerialData());
    dom.btnToolbarSendCfg?.addEventListener('click', () => dom.cfgFileInput?.click());
    dom.cfgFileInput?.addEventListener('change', async e => {
      const file = e.target.files?.[0];
      if (!file) return;
      try {
        await this._handleSendCfgFile(file);
      } finally {
        e.target.value = '';
      }
    });

    // WebSocket toolbar controls
    dom.btnConnectWs?.addEventListener('click', () => this._toggleWebSocket());

    // Replay toolbar controls
    dom.btnLoadReplay?.addEventListener('click', () => dom.replayFileInput?.click());
    dom.replayFileInput?.addEventListener('change', async e => {
      const file = e.target.files?.[0];
      if (!file) return;
      try {
        await this._loadReplayFile(file);
      } catch (err) {
        this._reportError('Replay load', err);
      } finally {
        e.target.value = '';
      }
    });
    dom.btnReplayBack?.addEventListener('click', () => this._stepReplay(-1));
    dom.btnReplayStep?.addEventListener('click', () => this._stepReplay(1));
    dom.replaySpeed?.addEventListener('change', e => {
      this.replayEngine?.setSpeed?.(Number(e.target.value) || 1);
    });
    dom.replayTimeline?.addEventListener('input', e => {
      const idx = Number(e.target.value);
      if (!Number.isFinite(idx) || !this.replayEngine) return;
      this.replayEngine.pause?.();
      this.replayEngine.seek?.(idx);
      this._updateReplayUi();
    });

    // View mode buttons
    if (dom.viewModeButtons) {
      for (const btn of dom.viewModeButtons) {
        const mode = btn.getAttribute?.('data-view-mode');
        if (mode) {
          btn.addEventListener('click', () => this.setViewMode(mode));
        }
      }
    }

    // Camera preset buttons
    if (dom.cameraPresetButtons) {
      for (const btn of dom.cameraPresetButtons) {
        const preset = btn.getAttribute?.('data-camera-preset');
        if (preset) {
          btn.addEventListener('click', () => this.setCameraPreset(preset));
        }
      }
    }

    // Play / Pause & Record .bin
    dom.btnPlayPause?.addEventListener('click', () => this.togglePlayPause());
    dom.btnRecordBin?.addEventListener('click', () => this.toggleRecording());

    // Split divider drag & keyboard resize
    this._bindSplitDivider();

    // 3D WebGL picking (differentiate click vs OrbitControls drag)
    this._bind3DPicking();

    // 2D BEV picking
    dom.bevCanvas?.addEventListener('click', e => {
      if (!this.bevRenderer) return;
      const trackId = this.bevRenderer.hitTest(e.offsetX, e.offsetY);
      this.selectVehicleById(trackId, true);
    });

    // Window resize & keyboard shortcuts
    const win = this.doc?.defaultView || (typeof window !== 'undefined' ? window : null);
    if (win) {
      win.addEventListener('resize', () => this.resizeViewports());
      win.addEventListener('keydown', e => {
        const tag = e.target?.tagName;
        if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return;
        if (e.key === 'Escape' && this.settingsPanel?.isOpen()) {
          this.settingsPanel.close();
        } else if (e.key === ' ') {
          e.preventDefault();
          this.togglePlayPause();
        } else if (e.key === '1') {
          this.setCameraPreset('iso');
        } else if (e.key === '2') {
          this.setCameraPreset('top');
        } else if (e.key === '3') {
          this.setCameraPreset('gantry');
        }
      });
    }
  }

  _bindSplitDivider() {
    const { splitDivider, viewportContainer, pane3d, paneBev } = this.dom;
    if (!splitDivider || !viewportContainer || !pane3d || !paneBev) return;

    let dragging = false;
    let splitPct = 58;

    const applyRatio = pct => {
      splitPct = Math.max(22, Math.min(78, pct));
      pane3d.style.flex = `0 0 ${splitPct.toFixed(1)}%`;
      paneBev.style.flex = `1 1 ${(100 - splitPct).toFixed(1)}%`;
      this.resizeViewports();
    };

    splitDivider.addEventListener('pointerdown', e => {
      if (e.button !== 0 || this.viewMode !== 'split') return;
      dragging = true;
      splitDivider.classList.add('dragging');
      splitDivider.setPointerCapture?.(e.pointerId);
      e.preventDefault();
    });

    splitDivider.addEventListener('pointermove', e => {
      if (!dragging) return;
      const rect = viewportContainer.getBoundingClientRect();
      if (rect.width > 0) {
        applyRatio(((e.clientX - rect.left) / rect.width) * 100);
      }
    });

    const endDrag = e => {
      if (!dragging) return;
      dragging = false;
      splitDivider.classList.remove('dragging');
      if (splitDivider.hasPointerCapture?.(e.pointerId)) {
        splitDivider.releasePointerCapture(e.pointerId);
      }
    };
    splitDivider.addEventListener('pointerup', endDrag);
    splitDivider.addEventListener('pointercancel', endDrag);
    splitDivider.addEventListener('lostpointercapture', endDrag);

    splitDivider.addEventListener('keydown', e => {
      if (e.key === 'ArrowLeft') {
        e.preventDefault();
        applyRatio(splitPct - 4);
      } else if (e.key === 'ArrowRight') {
        e.preventDefault();
        applyRatio(splitPct + 4);
      }
    });
  }

  _bind3DPicking() {
    const targetEl = this.rendererEngine?.getDomElement?.() || this.dom.highway3dContainer;
    if (!targetEl) return;

    let downPos = null;
    targetEl.addEventListener('pointerdown', e => {
      if (e.button === 0) {
        downPos = { x: e.clientX, y: e.clientY };
      }
    });

    targetEl.addEventListener('pointerup', e => {
      if (!downPos || e.button !== 0) return;
      const dist = Math.hypot(e.clientX - downPos.x, e.clientY - downPos.y);
      downPos = null;
      if (dist > 5) return; // Ignore OrbitControls drag

      if (!this._raycaster || !this._ndcPointer || !this.rendererEngine || !this.vehiclePool) {
        return;
      }

      const rect = targetEl.getBoundingClientRect();
      if (rect.width <= 0 || rect.height <= 0) return;

      this._ndcPointer.x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
      this._ndcPointer.y = -((e.clientY - rect.top) / rect.height) * 2 + 1;

      this._raycaster.setFromCamera(this._ndcPointer, this.rendererEngine.getCamera());
      const pickables = this.vehiclePool.getPickables?.() || [];
      const hits = this._raycaster.intersectObjects(pickables, true);

      let hitTrackId = null;
      if (hits.length > 0) {
        let obj = hits[0].object;
        while (obj) {
          if (
            obj.userData &&
            obj.userData.trackId !== undefined &&
            obj.userData.trackId !== null &&
            obj.userData.trackId !== -1
          ) {
            hitTrackId = obj.userData.trackId;
            break;
          }
          obj = obj.parent;
        }
      }
      this.selectVehicleById(hitTrackId, false);
    });
  }

  // --------------------------------------------------------------------------
  // Ingestion Source Switching & Binary Framing Pipeline
  // --------------------------------------------------------------------------

  /**
   * Switch active radar ingestion source cleanly.
   * @param {'mock'|'serial'|'ws'|'replay'} source
   */
  setSource(source) {
    if (!['mock', 'serial', 'ws', 'replay'].includes(source)) {
      throw new Error(`Unsupported source: ${source}`);
    }

    // Stop active streams
    this.mock?.stop?.();
    if (this.source === 'replay' && source !== 'replay') {
      this.replayEngine?.pause?.();
    }
    if (this.source === 'ws' && source !== 'ws') {
      this.wsManager?.disconnect?.();
    }
    if (this.source === 'serial' && source !== 'serial') {
      this.serialManager?.disconnect?.().catch(err => this._reportError('UART disconnect', err));
    }

    if (this.isRecording) {
      this._stopAndDownloadRecording();
    }

    this.source = source;
    this.isPaused = false;
    this.frameCount = 0;
    this.fps = 0;
    this._fpsWindowFrames = 0;
    this._lastFramePerfMs = 0;
    this.latestTrackingOutput = null;
    this.selectedTrackId = null;

    this.syncBuffer?.reset();
    this.tracker?.reset();
    this.vehiclePool?.setSelectedTrackId(null);
    this.vehicleTable?.clearSelection(false);
    this.vehicleTable?.clear();
    this.highwayScene?.updatePointCloud([], this.displayOptions.showPoints);
    this.highwayScene?.updateLaneOccupancy([]);
    this.labelOverlay?.clear();

    if (this.dom.sourceSelect) this.dom.sourceSelect.value = source;
    if (this.dom.serialGroup) this.dom.serialGroup.hidden = source !== 'serial';
    if (this.dom.wsGroup) this.dom.wsGroup.hidden = source !== 'ws';
    if (this.dom.replayGroup) this.dom.replayGroup.hidden = source !== 'replay';

    this._updatePlayPauseButton();

    if (source === 'mock') {
      this._setStatus('MOCK ACTIVE · 20 Hz', 'live');
      this.mock?.reset?.();
      this.mock?.start(bytes => this._ingestRawBytes(bytes));
    } else if (source === 'serial') {
      const connected = Boolean(this.serialManager?.isDataConnected?.());
      this._setStatus(
        connected ? `UART LIVE · ${this.dataBaud} bps` : 'UART IDLE · CONNECT DATA PORT',
        connected ? 'live' : 'warn'
      );
    } else if (source === 'ws') {
      const connected = Boolean(this.wsManager?.isConnected?.());
      this._setStatus(
        connected ? 'WS BRIDGE CONNECTED' : 'WS IDLE · CONNECT BRIDGE',
        connected ? 'live' : 'warn'
      );
    } else if (source === 'replay') {
      this._updateReplayUi();
      const total = this.replayEngine?.frames?.length || 0;
      this._setStatus(total > 0 ? `REPLAY READY · ${total} FRAMES` : 'REPLAY · LOAD .BIN/.JSON', 'warn');
    }

    this.highwayHud?.update(null, {
      frameCount: 0,
      fps: 0,
      highwayMode: this.geometry.getConfig().mode,
      paused: false,
      immediate: true,
    });
    this._renderBevNow();
  }

  /**
   * Feed raw UART / mock bytes through PacketSyncBuffer -> TLVParser -> HighwayTracker.
   * @param {Uint8Array} bytes
   */
  _ingestRawBytes(bytes) {
    if (!bytes || bytes.byteLength === 0 || this.isPaused) return;

    this._recordCaptureChunk(bytes);
    this.syncBuffer.push(bytes);

    const packets =
      typeof this.syncBuffer.extractFrames === 'function'
        ? this.syncBuffer.extractFrames()
        : this._extractLegacyFrames();

    for (const packet of packets) {
      try {
        const frame = TLVParser.parseFrame(packet);
        this.dispatchFrame(frame);
      } catch (err) {
        this._reportError('TLV parse', err);
      }
    }
  }

  _extractLegacyFrames() {
    const out = [];
    let pkt = null;
    while (
      typeof this.syncBuffer.extractFrame === 'function' &&
      (pkt = this.syncBuffer.extractFrame()) !== null
    ) {
      out.push(pkt);
    }
    return out;
  }

  /**
   * Dispatch a parsed AWR2944P FrameObject into tracking, 3D scene, 2D BEV, HUD, and table.
   * @param {Object} frame
   */
  dispatchFrame(frame) {
    if (!frame || this.isPaused) return;

    this.frameCount++;
    const nowPerf =
      typeof performance !== 'undefined' && performance.now ? performance.now() : Date.now();
    const dt = this._lastFramePerfMs
      ? Math.max(0.01, Math.min(0.25, (nowPerf - this._lastFramePerfMs) / 1000))
      : 0.05;
    this._lastFramePerfMs = nowPerf;

    this._fpsWindowFrames++;
    const fpsElapsed = nowPerf - this._fpsWindowStart;
    if (fpsElapsed >= 500) {
      this.fps = (this._fpsWindowFrames * 1000) / fpsElapsed;
      this._fpsWindowFrames = 0;
      this._fpsWindowStart = nowPerf;
    }

    const trackingOutput = this.tracker.processFrame(frame, dt);
    this.latestTrackingOutput = trackingOutput;
    const vehicles = Array.isArray(trackingOutput?.vehicles) ? trackingOutput.vehicles : [];
    const laneStats = Array.isArray(trackingOutput?.laneStats) ? trackingOutput.laneStats : [];
    const classifiedPoints = Array.isArray(trackingOutput?.classifiedPoints)
      ? trackingOutput.classifiedPoints
      : [];

    // Clear selection if tracked vehicle exited road bounds
    if (
      this.selectedTrackId !== null &&
      !vehicles.some(v => v.trackId === this.selectedTrackId)
    ) {
      this.selectedTrackId = null;
      this.vehiclePool?.setSelectedTrackId(null);
      this.vehicleTable?.clearSelection(false);
    }

    // Update 3D scene occupancy & road-frame point cloud
    this.highwayScene?.updateLaneOccupancy(laneStats);
    this.highwayScene?.updatePointCloud(classifiedPoints, this.displayOptions.showPoints);

    // Update 2D BEV canvas
    this._renderBevNow();

    // Update KPI & 4-Lane Cards + Telemetry Table
    const cfg = this.geometry.getConfig();
    this.highwayHud?.update(trackingOutput, {
      frameCount: this.frameCount,
      fps: this.fps,
      highwayMode: cfg.mode,
      paused: this.isPaused,
    });
    this.vehicleTable?.update(vehicles);
  }

  _renderBevNow() {
    if (!this.bevRenderer || this.viewMode === '3d') return;
    const output = this.latestTrackingOutput || {
      vehicles: [],
      laneStats: [],
      classifiedPoints: [],
    };
    this.bevRenderer.render(
      output,
      output.classifiedPoints || [],
      this.selectedTrackId,
      {
        showPoints: this.displayOptions.showPoints,
        speedLimitKmh: this.geometry.getConfig().speedLimitKmh,
      }
    );
  }

  _startRenderLoop() {
    if (typeof requestAnimationFrame !== 'function') return;
    const tick = now => {
      this._rafId = requestAnimationFrame(tick);
      const renderDt = this._lastRenderMs
        ? Math.min(0.1, Math.max(0.001, (now - this._lastRenderMs) / 1000))
        : 1 / 60;
      this._lastRenderMs = now;

      if (this.viewMode !== 'bev' && this.rendererEngine && this.vehiclePool) {
        const vehicles = this.latestTrackingOutput?.vehicles || [];
        const speedLimitKmh = this.geometry.getConfig().speedLimitKmh;
        this.vehiclePool.updateVehicles(vehicles, this.isPaused ? 0 : renderDt, {
          showTrails: this.displayOptions.showTrails,
          speedLimitKmh,
        });
        this.rendererEngine.render();

        if (this.labelOverlay) {
          const labelVehicles =
            typeof this.vehiclePool.getRenderVehicles === 'function'
              ? this.vehiclePool.getRenderVehicles()
              : vehicles;
          this.labelOverlay.update(labelVehicles, this.selectedTrackId, speedLimitKmh);
        }
      }
    };
    this._rafId = requestAnimationFrame(tick);
  }

  // --------------------------------------------------------------------------
  // View Mode, Camera Presets, Selection & Settings Handlers
  // --------------------------------------------------------------------------

  setViewMode(mode) {
    if (!['split', '3d', 'bev'].includes(mode)) return;
    this.viewMode = mode;
    if (this.dom.appRoot) {
      this.dom.appRoot.setAttribute('data-view-mode', mode);
    }
    if (this.dom.viewModeButtons) {
      for (const btn of this.dom.viewModeButtons) {
        const active = btn.getAttribute?.('data-view-mode') === mode;
        btn.classList?.toggle('active', active);
        btn.setAttribute?.('aria-pressed', String(active));
      }
    }
    if (typeof requestAnimationFrame === 'function') {
      requestAnimationFrame(() => this.resizeViewports());
    } else {
      this.resizeViewports();
    }
  }

  setCameraPreset(preset) {
    if (!['iso', 'top', 'gantry', 'side'].includes(preset)) return;
    this.cameraPreset = preset;
    this.rendererEngine?.setCameraPreset(preset);
    if (this.dom.cameraPresetButtons) {
      for (const btn of this.dom.cameraPresetButtons) {
        const active = btn.getAttribute?.('data-camera-preset') === preset;
        btn.classList?.toggle('active', active);
        btn.setAttribute?.('aria-pressed', String(active));
      }
    }
  }

  resizeViewports() {
    if (this.viewMode !== 'bev') {
      this.rendererEngine?.resize();
    }
    if (this.viewMode !== '3d') {
      this.bevRenderer?.resize();
      this._renderBevNow();
    }
  }

  togglePlayPause() {
    if (this.source === 'replay' && this.replayEngine) {
      if (this.replayEngine.state === 'PLAYING') {
        this.replayEngine.pause?.();
        this.isPaused = true;
      } else {
        this.isPaused = false;
        this.replayEngine.play?.();
      }
    } else {
      this.isPaused = !this.isPaused;
      if (this.source === 'mock') {
        if (this.isPaused) {
          this.mock?.stop?.();
          this._setStatus('MOCK PAUSED', 'warn');
        } else {
          this.mock?.start(bytes => this._ingestRawBytes(bytes));
          this._setStatus('MOCK ACTIVE · 20 Hz', 'live');
        }
      }
    }
    this._updatePlayPauseButton();
    if (this.latestTrackingOutput) {
      this.highwayHud?.update(this.latestTrackingOutput, {
        frameCount: this.frameCount,
        fps: this.fps,
        highwayMode: this.geometry.getConfig().mode,
        paused: this.isPaused,
        immediate: true,
      });
    }
  }

  _updatePlayPauseButton() {
    const btn = this.dom.btnPlayPause;
    if (!btn) return;
    const playing =
      this.source === 'replay'
        ? this.replayEngine?.state === 'PLAYING'
        : !this.isPaused;
    btn.textContent = playing ? '⏸ Pause' : '▶ Play';
    btn.setAttribute('aria-pressed', String(playing));
    btn.classList.toggle('btn-primary', playing);
    btn.classList.toggle('btn-secondary', !playing);
  }

  _onSelectLane(laneId) {
    this.selectedLaneId = laneId;
    this.vehicleTable?.setLaneFilter(laneId);
  }

  selectVehicleById(trackId, focusCamera = false) {
    const targetId = trackId !== null && trackId !== undefined ? trackId : null;
    const vehicle =
      targetId !== null
        ? this.latestTrackingOutput?.vehicles?.find(v => v.trackId === targetId) || null
        : null;
    this._onSelectVehicle(vehicle, vehicle ? targetId : null, focusCamera);
  }

  _onSelectVehicle(vehicle, trackId, focusCamera = false) {
    this.selectedTrackId = trackId;
    this.vehiclePool?.setSelectedTrackId(trackId);
    this.vehicleTable?.selectVehicle(trackId, vehicle, false);
    if (focusCamera && vehicle && this.rendererEngine) {
      this.rendererEngine.focusTarget(vehicle.x, vehicle.y, vehicle.z);
    }
    this._renderBevNow();
  }

  _applyGeometryConfig(cfg) {
    this.geometry.updateConfig(cfg);
    this.tracker.updateConfig(cfg);
    this.mock?.setHighwayConfig?.({
      ...cfg,
      highwayMode: cfg.mode,
    });
    this.highwayScene?.updateGeometry(this.geometry);
    this.bevRenderer?.updateGeometry(this.geometry);
    this.highwayHud?.updateLanes(this.geometry.getLanes(), cfg.mode);
    if (Number.isFinite(cfg.speedLimitKmh)) {
      this.vehicleTable?.setSpeedLimit(cfg.speedLimitKmh);
    }
    this.highwayHud?.update(this.latestTrackingOutput, {
      frameCount: this.frameCount,
      fps: this.fps,
      highwayMode: cfg.mode,
      paused: this.isPaused,
      immediate: true,
    });
    this._renderBevNow();
  }

  _applyMockScenario(scenario) {
    this.scenario = scenario;
    this.tracker?.reset();
    this.selectedTrackId = null;
    this.vehiclePool?.setSelectedTrackId(null);
    this.vehicleTable?.clearSelection(false);
    this.mock?.setScenario?.(scenario);
    this.mock?.reset?.();
  }

  _applyDisplayOptions(opts) {
    this.displayOptions = { ...this.displayOptions, ...opts };
    const pts = this.latestTrackingOutput?.classifiedPoints || [];
    this.highwayScene?.updatePointCloud(pts, this.displayOptions.showPoints);
    this._renderBevNow();
  }

  _applyDataBaud(baud) {
    this.dataBaud = baud;
    if (typeof this.serialManager?.setDataBaudRate === 'function') {
      this.serialManager.setDataBaudRate(baud);
    } else if (this.serialManager) {
      this.serialManager.dataBaud = baud;
      this.serialManager.dataBaudRate = baud;
    }
    this.settingsPanel?.setHardwareState({
      dataConnected: Boolean(this.serialManager?.isDataConnected?.()),
      cliConnected: Boolean(this.serialManager?.isCliConnected?.()),
      dataBaud: baud,
    });
  }

  // --------------------------------------------------------------------------
  // Hardware WebSerial, .cfg Upload, WebSocket, Replay & Raw .bin Recording
  // --------------------------------------------------------------------------

  async _toggleSerialData() {
    if (!this.serialManager) return;
    try {
      if (this.serialManager.isDataConnected?.()) {
        await this.serialManager.disconnect?.();
      } else {
        if (this.source !== 'serial') {
          this.setSource('serial');
        }
        await this.serialManager.connectData(this.dataBaud);
      }
    } catch (err) {
      this._reportError('Data UART', err);
    }
  }

  async _toggleSerialCli() {
    if (!this.serialManager) return;
    try {
      if (this.serialManager.isCliConnected?.()) {
        await this.serialManager.closeCLIPort?.();
      } else {
        await this.serialManager.connectCli(this.cliBaud);
      }
    } catch (err) {
      this._reportError('CLI UART', err);
    }
  }

  async _handleSendCfgFile(file) {
    if (!this.serialManager) return;
    const text = await file.text();
    try {
      if (!this.serialManager.isCliConnected?.()) {
        this.settingsPanel?.setCfgStatus('Connecting CLI UART (115200)...');
        await this.serialManager.connectCli(this.cliBaud);
      }
      this.settingsPanel?.setCfgStatus(`Sending ${file.name}...`);
      const sent = await this.serialManager.sendCfg(text, (idx, total, cmd) => {
        this.settingsPanel?.setCfgStatus(`Sending ${idx}/${total}: ${cmd}`);
      });
      this.settingsPanel?.setCfgStatus(`Sent ${sent} commands (${file.name})`, 'ok');
      this._setStatus(`CFG SENT · ${file.name}`, 'live');
    } catch (err) {
      this.settingsPanel?.setCfgStatus(`CFG error: ${err.message}`, 'error');
      this._reportError('Send .cfg', err);
    }
  }

  _onSerialStatusChange(status) {
    const dataConnected = Boolean(
      status?.dataConnected ?? this.serialManager?.isDataConnected?.()
    );
    const cliConnected = Boolean(
      status?.cliConnected ?? this.serialManager?.isCliConnected?.()
    );

    if (this.dom.btnConnectData) {
      this.dom.btnConnectData.textContent = dataConnected
        ? 'Disconnect Data UART'
        : `Connect Data UART (${(this.dataBaud / 1e6).toFixed(3).replace(/\.?0+$/, '')}M)`;
      this.dom.btnConnectData.className = dataConnected
        ? 'btn btn-sm btn-danger'
        : 'btn btn-sm btn-primary';
    }

    this.settingsPanel?.setHardwareState({
      dataConnected,
      cliConnected,
      dataBaud: this.dataBaud,
    });

    if (dataConnected && this.source !== 'serial') {
      this.setSource('serial');
    } else if (this.source === 'serial') {
      this._setStatus(
        dataConnected ? `UART LIVE · ${this.dataBaud} bps` : 'UART IDLE · CONNECT DATA PORT',
        dataConnected ? 'live' : 'warn'
      );
    }
  }

  async _toggleWebSocket() {
    if (!this.wsManager) return;
    if (this.wsManager.isConnected?.()) {
      this.wsManager.disconnect?.();
    } else {
      const url = this.dom.wsUrlInput?.value?.trim() || 'ws://127.0.0.1:8081';
      await this.wsManager.connect(url);
    }
  }

  _onWsStatusChange(state) {
    const connected = state === 'CONNECTED';
    if (this.dom.btnConnectWs) {
      this.dom.btnConnectWs.textContent = connected ? 'Disconnect WS' : 'Connect WS';
      this.dom.btnConnectWs.className = connected
        ? 'btn btn-sm btn-danger'
        : 'btn btn-sm btn-primary';
    }
    if (this.source === 'ws') {
      this._setStatus(
        connected ? 'WS BRIDGE CONNECTED' : `WS ${state || 'DISCONNECTED'}`,
        connected ? 'live' : 'warn'
      );
    }
  }

  async _loadReplayFile(file) {
    if (!this.replayEngine) return;
    if (this.source !== 'replay') {
      this.setSource('replay');
    }
    this.tracker?.reset();
    if (typeof this.replayEngine.loadFile === 'function') {
      await this.replayEngine.loadFile(file);
    } else {
      const buf = await file.arrayBuffer();
      if (typeof this.replayEngine.load === 'function') {
        this.replayEngine.load(new Uint8Array(buf), file.name);
      } else if (typeof this.replayEngine.loadBuffer === 'function') {
        this.replayEngine.loadBuffer(buf, file.name);
      }
    }
    this.isPaused = false;
    this.replayEngine.setSpeed?.(Number(this.dom.replaySpeed?.value) || 1);
    this.replayEngine.play?.();
    this._updateReplayUi();
    this._setStatus(`REPLAY · ${file.name}`, 'live');
  }

  _stepReplay(delta) {
    if (!this.replayEngine || !this.replayEngine.frames?.length) return;
    this.replayEngine.pause?.();
    this.isPaused = false;
    if (typeof this.replayEngine.step === 'function') {
      this.replayEngine.step(delta);
    } else {
      const idx = (this.replayEngine.lastEmittedIndex ?? this.replayEngine.currentIndex ?? 0) + delta;
      const clamped = Math.max(0, Math.min(this.replayEngine.frames.length - 1, idx));
      this.replayEngine.seek?.(clamped);
    }
    this._updateReplayUi();
    this._updatePlayPauseButton();
  }

  _updateReplayUi() {
    const frames = this.replayEngine?.frames || [];
    const total = frames.length;
    const idx =
      total > 0
        ? Math.max(0, Math.min(total - 1, this.replayEngine.lastEmittedIndex ?? this.replayEngine.currentIndex ?? 0))
        : 0;
    if (this.dom.replayCounter) {
      this.dom.replayCounter.textContent = total > 0 ? `${idx + 1} / ${total}` : '0 / 0';
    }
    if (this.dom.replayTimeline) {
      this.dom.replayTimeline.max = String(Math.max(0, total - 1));
      this.dom.replayTimeline.value = String(idx);
      this.dom.replayTimeline.disabled = total === 0;
    }
    if (this.dom.btnReplayBack) this.dom.btnReplayBack.disabled = total === 0;
    if (this.dom.btnReplayStep) this.dom.btnReplayStep.disabled = total === 0;
    this._updatePlayPauseButton();
  }

  toggleRecording() {
    if (this.isRecording) {
      this._stopAndDownloadRecording();
      return;
    }

    this._captureChunks = [];
    this._captureBytes = 0;

    if (this.source === 'serial' && typeof this.serialManager?.startRecording === 'function') {
      this.serialManager.startRecording();
    } else if (this.source === 'ws' && typeof this.wsManager?.startRecording === 'function') {
      this.wsManager.startRecording();
    }

    this.isRecording = true;
    this._updateRecordButton();
  }

  _recordCaptureChunk(chunk) {
    if (!this.isRecording || !chunk || chunk.byteLength === 0) return;
    if (this.source === 'serial' && typeof this.serialManager?.startRecording === 'function') return;
    if (this.source === 'ws' && typeof this.wsManager?.startRecording === 'function') return;
    const copy = (chunk instanceof Uint8Array ? chunk : new Uint8Array(chunk)).slice();
    this._captureChunks.push(copy);
    this._captureBytes += copy.byteLength;
  }

  _stopAndDownloadRecording() {
    this.isRecording = false;
    let payload = null;

    if (this.source === 'serial' && typeof this.serialManager?.stopRecording === 'function') {
      payload = this.serialManager.stopRecording();
    } else if (this.source === 'ws' && typeof this.wsManager?.stopRecording === 'function') {
      payload = this.wsManager.stopRecording();
    }

    if (!payload && this._captureBytes > 0) {
      payload = new Uint8Array(this._captureBytes);
      let off = 0;
      for (const chunk of this._captureChunks) {
        payload.set(chunk, off);
        off += chunk.byteLength;
      }
    }

    this._captureChunks = [];
    this._captureBytes = 0;
    this._updateRecordButton();

    if (payload && payload.byteLength > 0) {
      this._downloadBinary(payload, `awr2944_highway_${this.source}_${Date.now()}.bin`);
    }
  }

  _updateRecordButton() {
    const btn = this.dom.btnRecordBin;
    if (!btn) return;
    btn.classList.toggle('btn-recording', this.isRecording);
    btn.setAttribute('aria-pressed', String(this.isRecording));
    btn.textContent = this.isRecording ? '■ Stop & Save .bin' : '● Record .bin';
  }

  _downloadBinary(bytes, filename) {
    if (typeof Blob === 'undefined' || !this.doc?.createElement) return;
    const urlApi = (this.doc.defaultView || globalThis).URL || globalThis.URL;
    if (!urlApi?.createObjectURL) return;
    const blob = new Blob([bytes], { type: 'application/octet-stream' });
    const url = urlApi.createObjectURL(blob);
    const a = this.doc.createElement('a');
    a.href = url;
    a.download = filename;
    (this.doc.body || this.doc.documentElement)?.appendChild?.(a);
    a.click?.();
    a.remove?.();
    setTimeout(() => urlApi.revokeObjectURL?.(url), 0);
  }

  _setStatus(message, tone = 'live') {
    const el = this.dom.connectionStatus;
    if (!el) return;
    el.textContent = message;
    el.classList.remove('status-live', 'status-warn', 'status-error');
    if (tone === 'live') el.classList.add('status-live');
    else if (tone === 'warn') el.classList.add('status-warn');
    else if (tone === 'error') el.classList.add('status-error');
  }

  _reportError(context, err) {
    const msg = err instanceof Error ? err.message : String(err || 'Unknown error');
    this._setStatus(`${context}: ${msg}`, 'error');
    console.error(`[HighwayVisualizerApp] ${context}:`, err);
  }

  dispose() {
    if (this._rafId !== null && typeof cancelAnimationFrame === 'function') {
      cancelAnimationFrame(this._rafId);
      this._rafId = null;
    }
    this.mock?.stop?.();
    this.replayEngine?.stop?.();
    this.wsManager?.disconnect?.();
    this.serialManager?.disconnect?.().catch(() => {});
    this.highwayHud?.dispose();
    this.vehicleTable?.dispose();
    this.labelOverlay?.dispose?.();
    this.vehiclePool?.dispose?.();
    this.highwayScene?.dispose?.();
    this.rendererEngine?.dispose?.();
  }
}

if (typeof window !== 'undefined' && typeof document !== 'undefined') {
  const boot = () => {
    const app = new HighwayVisualizerApp();
    app.init();
    window.__highwayApp = app;
  };
  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', boot, { once: true });
  } else {
    boot();
  }
}

export default HighwayVisualizerApp;
