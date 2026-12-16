/**
 * ReplayEngine.js
 *
 * Multi-format recording loader & playback controller for TI mmWave radar dumps:
 * - Binary UART captures (`.bin`, `.dat`, `.raw`, `.rfrm`) via PacketSyncBuffer + TLVParser
 * - JSON session captures (`.json`)
 * - CSV point-cloud / obstacle logs (`.csv`)
 *
 * Compatible with Browser ES Modules and Node 24+.
 */

import { PacketSyncBuffer, MAGIC_WORD } from '../protocol/PacketSyncBuffer.js';
import { TLVParser } from '../protocol/TLVParser.js';

export class ReplayEngine {
  /**
   * @param {Object} [options={}]
   */
  constructor(options = {}) {
    this.syncBuffer = options.syncBuffer || null;
    this.tlvParser = options.tlvParser || TLVParser;

    this.frames = [];
    this.format = null;
    this.metadata = {};

    this.currentIndex = 0;
    this.lastEmittedIndex = null;
    this.state = 'STOPPED';
    this.speed = 1.0;
    this.isLooping = false;
    this.defaultFps = options.defaultFps || 20.0;

    this.timerId = null;

    this.onFrameCallback = null;
    this.onStateChangeCallback = null;
    this.onLoadedCallback = null;
    this.onErrorCallback = null;
  }

  get currentIdx() {
    return this.currentIndex;
  }
  set currentIdx(val) {
    this.currentIndex = val;
  }

  get loop() {
    return this.isLooping;
  }
  set loop(val) {
    this.isLooping = Boolean(val);
  }

  get playbackRate() {
    return this.speed;
  }
  set playbackRate(val) {
    this.setSpeed(val);
  }

  /**
   * Load a browser File / Blob or Buffer-backed recording asynchronously.
   * @param {File|Blob|Uint8Array|ArrayBuffer|string|Object} fileOrData
   * @param {string} [filenameHint='']
   * @returns {Promise<number>}
   */
  async loadFile(fileOrData, filenameHint = '') {
    if (fileOrData && typeof fileOrData.arrayBuffer === 'function') {
      const name = filenameHint || fileOrData.name || '';
      const buf = await fileOrData.arrayBuffer();
      return this.load(new Uint8Array(buf), name);
    }
    return this.load(fileOrData, filenameHint);
  }

  /**
   * Load a raw binary ArrayBuffer or Uint8Array recording synchronously.
   * @param {Uint8Array|ArrayBuffer} buffer
   * @param {string} [filenameHint='capture.bin']
   * @returns {number}
   */
  loadBuffer(buffer, filenameHint = 'capture.bin') {
    return this.load(buffer, filenameHint);
  }

  load(data, filenameHint = '') {
    this.reset();
    const hint = String(filenameHint || '').toLowerCase();

    try {
      if (
        data instanceof Uint8Array ||
        data instanceof ArrayBuffer ||
        ArrayBuffer.isView(data)
      ) {
        const uint8 =
          data instanceof Uint8Array
            ? data
            : ArrayBuffer.isView(data)
              ? new Uint8Array(data.buffer, data.byteOffset, data.byteLength)
              : new Uint8Array(data);
        const isRawBinaryHint = ['.bin', '.raw', '.uart', '.dat', '.rfrm'].some(suffix =>
          hint.endsWith(suffix)
        );
        if (TLVParser.isMagicWord(uint8, 0) || TLVParser.isRFRM(uint8, 0) || isRawBinaryHint) {
          return this.loadBinary(uint8);
        }
        const text = new TextDecoder('utf-8').decode(uint8);
        return this._loadText(text, hint);
      }

      if (typeof data === 'string') {
        return this._loadText(data, hint);
      }

      if (typeof data === 'object' && data !== null) {
        return this.loadJSON(data);
      }

      throw new Error('Unsupported data format for ReplayEngine.load');
    } catch (err) {
      if (this.onErrorCallback) this.onErrorCallback(err);
      throw err;
    }
  }

  loadBinary(buffer) {
    this.reset();
    this.frames = [];
    this.currentIndex = 0;

    const uint8 =
      buffer instanceof Uint8Array
        ? buffer
        : ArrayBuffer.isView(buffer)
          ? new Uint8Array(buffer.buffer, buffer.byteOffset, buffer.byteLength)
          : new Uint8Array(buffer);

    if (uint8.length >= 20 && TLVParser.isRFRM(uint8, 0)) {
      let offset = 0;
      while (offset + 20 <= uint8.length) {
        if (!TLVParser.isRFRM(uint8, offset)) {
          offset++;
          continue;
        }
        const view = new DataView(
          uint8.buffer,
          uint8.byteOffset + offset,
          Math.min(20, uint8.byteLength - offset)
        );
        const numPoints = view.getUint32(16, true);
        const frameLength = 20 + numPoints * 20;
        if (frameLength < 20 || offset + frameLength > uint8.length) break;
        try {
          this.frames.push(this.tlvParser.parseRFRM(uint8, offset));
        } catch (error) {
          if (this.onErrorCallback) this.onErrorCallback(error);
        }
        offset += frameLength;
      }
    } else {
      const sb = this.syncBuffer || new PacketSyncBuffer(Math.max(2 * 1024 * 1024, uint8.length + 65536));
      sb.reset();
      sb.push(uint8);

      const frameBytesList = sb.extractFrames();
      const stepMs = 1000.0 / this.defaultFps;
      for (let i = 0; i < frameBytesList.length; i++) {
        try {
          const frame = this.tlvParser.parseFrame(frameBytesList[i]);
          if (frame.timestampMs === undefined) {
            frame.timestampMs = i * stepMs;
          }
          this.frames.push(frame);
        } catch (error) {
          if (this.onErrorCallback) this.onErrorCallback(error);
        }
      }
    }

    this.format = 'bin';
    this.metadata = { totalBytes: uint8.length, totalFrames: this.frames.length };
    this._emitLoaded();
    return this.frames.length;
  }

  loadJSON(jsonTextOrObj) {
    this.reset();
    const obj = typeof jsonTextOrObj === 'string' ? JSON.parse(jsonTextOrObj) : jsonTextOrObj;
    const rawFrames = Array.isArray(obj.data) ? obj.data : Array.isArray(obj) ? obj : [];
    if (rawFrames.length === 0) {
      throw new Error('No frame data array found in JSON replay');
    }

    const frames = [];
    for (let i = 0; i < rawFrames.length; i++) {
      const item = rawFrames[i];
      const fd = item.frameData || item;
      const timestamp = item.timestamp || i * 50;

      if (fd.header && Array.isArray(fd.points)) {
        frames.push({
          ...fd,
          hardwareTracks: Array.isArray(fd.hardwareTracks) ? fd.hardwareTracks : [],
          timestampMs: fd.timestampMs ?? timestamp,
        });
        continue;
      }

      const rawObs = fd.customObstacles || fd.customObjects || [];
      const obstacles = [];
      for (let j = 0; j < rawObs.length; j++) {
        const o = rawObs[j];
        if (Array.isArray(o)) {
          const x = o[0] || 0;
          const y = o[1] || 0;
          const z = o[2] || 0;
          const distance = o.length > 9 ? o[9] : Math.hypot(x, y, z);
          obstacles.push({
            boxId: o[8] || j + 1,
            x,
            y,
            z,
            width: o[3] || 0.5,
            depth: o[4] || 0.5,
            height: o[5] || 0.5,
            velocity: o[6] || 0.0,
            snr: o[7] || 0.0,
            snr_db: o[7] || 0.0,
            distance,
            azimuth: o.length > 10 ? o[10] : Math.atan2(x, y) * (180.0 / Math.PI),
            elevation:
              o.length > 11
                ? o[11]
                : distance > 0
                  ? Math.asin(Math.max(-1, Math.min(1, z / distance))) * (180.0 / Math.PI)
                  : 0,
          });
        } else if (typeof o === 'object' && o !== null) {
          const x = o.x || o.x_m || 0;
          const y = o.y || o.y_m || 0;
          const z = o.z || o.z_m || 0;
          const dist = o.distance || o.distance_m || Math.hypot(x, y, z);
          obstacles.push({
            boxId: o.boxId || o.box_id || j + 1,
            x,
            y,
            z,
            width: o.width || o.width_m || 0.5,
            depth: o.depth || o.depth_m || 0.5,
            height: o.height || o.height_m || 0.5,
            velocity: o.velocity || o.velocity_mps || 0.0,
            snr: o.snr || o.snr_db || o.power_db || 0.0,
            snr_db: o.snr || o.snr_db || o.power_db || 0.0,
            distance: dist,
            azimuth: o.azimuth || o.azimuth_deg || Math.atan2(x, y) * (180.0 / Math.PI),
            elevation:
              o.elevation ||
              o.elevation_deg ||
              (dist > 0 ? Math.asin(Math.max(-1, Math.min(1, z / dist))) * (180.0 / Math.PI) : 0),
          });
        }
      }

      const rawPts = fd.pointCloud || [];
      const points = [];
      for (let k = 0; k < rawPts.length; k++) {
        const p = rawPts[k];
        if (Array.isArray(p)) {
          const x = p[0] || 0;
          const y = p[1] || 0;
          const z = p[2] || 0;
          const range = Math.hypot(x, y, z);
          points.push({
            x,
            y,
            z,
            velocity: p[3] || 0.0,
            snr_db: p[4] ?? null,
            noise_db: p[5] ?? null,
            range,
            azimuth: Math.atan2(x, y) * (180.0 / Math.PI),
            elevation: range > 0 ? Math.asin(Math.max(-1, Math.min(1, z / range))) * (180.0 / Math.PI) : 0,
          });
        } else if (typeof p === 'object' && p !== null) {
          const x = p.x || p.x_m || 0;
          const y = p.y || p.y_m || 0;
          const z = p.z || p.z_m || 0;
          const range = Math.hypot(x, y, z);
          points.push({
            x,
            y,
            z,
            velocity: p.velocity || p.velocity_mps || 0.0,
            snr_db: p.snr_db ?? p.snr ?? null,
            noise_db: p.noise_db ?? p.noise ?? null,
            range,
            azimuth: Math.atan2(x, y) * (180.0 / Math.PI),
            elevation: range > 0 ? Math.asin(Math.max(-1, Math.min(1, z / range))) * (180.0 / Math.PI) : 0,
          });
        }
      }

      frames.push({
        header: {
          version: 0x04070201,
          versionString: '4.7.2.1',
          totalPacketLen: 0,
          platform: 0x2944,
          platformName: 'AWR2944',
          frameNumber: fd.frameNum || i + 1,
          timeCpuCycles: 0,
          numDetectedObj: points.length,
          numTLVs: 1,
          subFrameNumber: 0,
        },
        timestamp,
        timestampMs: timestamp,
        points,
        hardwareTracks: [],
        ransacMask: null,
        compactPoints: [],
        obstacles,
        rangeProfile: null,
        noiseProfile: null,
        stats: null,
        temperatureStats: null,
        tlvCounts: {},
      });
    }

    this.frames = frames;
    this.format = 'json';
    this.metadata = {
      device: obj.device || 'AWR2944P',
      totalFrames: frames.length,
      cfg: obj.cfg || [],
    };
    this._emitLoaded();
    return this.frames.length;
  }

  loadCSV(csvText) {
    this.reset();
    if (typeof csvText !== 'string') return 0;
    const lines = csvText
      .split(/\r?\n/)
      .map(l => l.trim())
      .filter(l => l.length > 0);
    if (lines.length <= 1) return 0;

    const ptMap = this._parsePointCloudCSV(csvText);
    for (const [frameNum, pts] of ptMap.entries()) {
      this.frames.push({
        header: {
          version: 0x04070201,
          versionString: '4.7.2.1',
          totalPacketLen: 0,
          platform: 0x2944,
          platformName: 'AWR2944',
          frameNumber: frameNum,
          timeCpuCycles: 0,
          numDetectedObj: pts.length,
          numTLVs: 1,
          subFrameNumber: 0,
        },
        timestamp: pts[0]?._timestamp || frameNum * 50,
        timestampMs: pts[0]?._timestamp || frameNum * 50,
        points: pts.map(({ _timestamp, ...rest }) => rest),
        hardwareTracks: [],
        ransacMask: null,
        compactPoints: [],
        obstacles: [],
        rangeProfile: null,
        noiseProfile: null,
        stats: null,
        temperatureStats: null,
        tlvCounts: {},
      });
    }

    this.format = 'csv';
    this.metadata = { totalFrames: this.frames.length };
    this._emitLoaded();
    return this.frames.length;
  }

  _loadText(text, hint) {
    const trimmed = text.trim();
    if (trimmed.startsWith('{') || trimmed.startsWith('[') || hint.endsWith('.json')) {
      return this.loadJSON(trimmed);
    }
    return this.loadCSV(trimmed);
  }

  // --------------------------------------------------------------------------
  // VCR Playback Controls
  // --------------------------------------------------------------------------

  step(direction = 1) {
    if (this.frames.length === 0) return null;
    if (direction < 0) {
      const referenceIndex = this.lastEmittedIndex ?? this.currentIndex;
      const previousIndex =
        referenceIndex > 0
          ? referenceIndex - 1
          : this.isLooping
            ? this.frames.length - 1
            : 0;
      const previousFrame = this.frames[previousIndex];
      this.currentIndex = Math.min(previousIndex + 1, this.frames.length - 1);
      this._emitFrame(previousFrame, previousIndex);
      return previousFrame;
    }

    const emittedIndex = this.currentIndex;
    const frame = this.frames[emittedIndex];
    let next = emittedIndex + direction;
    if (next >= this.frames.length) {
      next = this.isLooping ? 0 : this.frames.length - 1;
    } else if (next < 0) {
      next = this.isLooping ? this.frames.length - 1 : 0;
    }

    this.currentIndex = next;
    this._emitFrame(frame, emittedIndex);
    return frame;
  }

  seek(index) {
    if (this.frames.length === 0) return null;
    if (index === -Infinity) index = 0;
    else if (index === Infinity) index = this.frames.length - 1;
    else if (typeof index !== 'number' || !Number.isFinite(index)) return null;

    this.currentIndex = Math.max(0, Math.min(this.frames.length - 1, Math.floor(index)));
    const frame = this.frames[this.currentIndex];
    this._emitFrame(frame, this.currentIndex);
    this._emitStateChange();
    return frame;
  }

  seekFrame(index) {
    return this.seek(index);
  }

  seekPercent(fraction) {
    if (this.frames.length === 0 || typeof fraction !== 'number' || !Number.isFinite(fraction)) {
      return null;
    }
    const clamped = Math.max(0.0, Math.min(1.0, fraction));
    return this.seek(Math.round(clamped * (this.frames.length - 1)));
  }

  play() {
    if (this.frames.length === 0 || this.state === 'PLAYING') return;
    if (this.currentIndex >= this.frames.length - 1 && !this.isLooping) {
      this.currentIndex = 0;
    }
    this.state = 'PLAYING';
    this._emitStateChange();
    this._scheduleNextTick();
  }

  pause() {
    if (this.state !== 'PLAYING') return;
    this.state = 'PAUSED';
    this._clearTimer();
    this._emitStateChange();
  }

  stop() {
    this.reset();
  }

  reset() {
    this._clearTimer();
    this.state = 'STOPPED';
    this.currentIndex = 0;
    this.lastEmittedIndex = null;
    this._emitStateChange();
  }

  setSpeed(speed) {
    const numericSpeed = Number(speed);
    if (!Number.isFinite(numericSpeed) || numericSpeed <= 0) return;
    this.speed = Math.max(0.1, Math.min(20.0, numericSpeed));
    if (this.state === 'PLAYING') {
      this._clearTimer();
      this._scheduleNextTick();
    }
    this._emitStateChange();
  }

  setLoop(enabled) {
    this.isLooping = Boolean(enabled);
    this._emitStateChange();
  }

  onFrame(cb) {
    this.onFrameCallback = cb;
    return this;
  }

  onStateChange(cb) {
    this.onStateChangeCallback = cb;
    return this;
  }

  onLoaded(cb) {
    this.onLoadedCallback = cb;
    return this;
  }

  onError(cb) {
    this.onErrorCallback = cb;
    return this;
  }

  _scheduleNextTick() {
    if (this.state !== 'PLAYING' || this.frames.length === 0) return;

    if (this.currentIndex >= this.frames.length) {
      if (this.isLooping) {
        this.currentIndex = 0;
      } else {
        this.pause();
        return;
      }
    }

    let deltaMs = 1000.0 / this.defaultFps;
    if (this.currentIndex < this.frames.length - 1) {
      const curFrame = this.frames[this.currentIndex];
      const nextFrame = this.frames[this.currentIndex + 1];
      if (curFrame?.timestampMs !== undefined && nextFrame?.timestampMs !== undefined) {
        const recDelta = nextFrame.timestampMs - curFrame.timestampMs;
        if (recDelta > 0 && recDelta < 500) {
          deltaMs = recDelta;
        }
      }
    }

    const delay = Math.max(1, Math.round(deltaMs / this.speed));
    this.timerId = setTimeout(() => {
      if (this.state !== 'PLAYING') return;
      const isLastFrame = this.currentIndex >= this.frames.length - 1;
      this.step();
      if (isLastFrame && !this.isLooping) {
        this.pause();
      } else {
        this._scheduleNextTick();
      }
    }, delay);
  }

  _clearTimer() {
    if (this.timerId !== null) {
      clearTimeout(this.timerId);
      this.timerId = null;
    }
  }

  _emitFrame(frame, frameIndex = this.currentIndex) {
    if (!frame) return;
    this.lastEmittedIndex = frameIndex;
    if (this.onFrameCallback) {
      const progress = this.frames.length > 1 ? frameIndex / (this.frames.length - 1) : 1.0;
      this.onFrameCallback(frame, {
        frameIndex,
        totalFrames: this.frames.length,
        progressPercent: progress * 100.0,
        timestampMs: frame.timestampMs || 0,
        speed: this.speed,
        isLooping: this.isLooping,
      });
    }
  }

  _emitStateChange() {
    if (this.onStateChangeCallback) {
      this.onStateChangeCallback({
        state: this.state,
        currentIndex: this.currentIndex,
        totalFrames: this.frames.length,
        speed: this.speed,
        isLooping: this.isLooping,
      });
    }
  }

  _emitLoaded() {
    if (this.onLoadedCallback) {
      this.onLoadedCallback({
        format: this.format,
        totalFrames: this.frames.length,
        metadata: this.metadata,
      });
    }
  }

  _parsePointCloudCSV(csvText) {
    const map = new Map();
    const lines = csvText
      .split(/\r?\n/)
      .map(l => l.trim())
      .filter(l => l.length > 0);
    for (let i = 0; i < lines.length; i++) {
      const p = lines[i].split(',').map(s => s.trim());
      if (p.length < 9) continue;

      const frameNum = parseInt(p[1], 10);
      const x = parseFloat(p[3]);
      const y = parseFloat(p[4]);
      const z = parseFloat(p[5]);
      if (!Number.isFinite(frameNum) || !Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) {
        continue;
      }

      const timestamp = Number.isFinite(parseFloat(p[0])) ? parseFloat(p[0]) : frameNum * 50;
      const velocity = Number.isFinite(parseFloat(p[6])) ? parseFloat(p[6]) : 0.0;
      const snr = Number.isFinite(parseFloat(p[7])) ? parseFloat(p[7]) : 20.0;
      const noise = Number.isFinite(parseFloat(p[8])) ? parseFloat(p[8]) : 85.0;
      const range = Math.hypot(x, y, z);

      if (!map.has(frameNum)) map.set(frameNum, []);
      map.get(frameNum).push({
        x,
        y,
        z,
        velocity,
        snr_db: snr,
        noise_db: noise,
        range,
        azimuth: Math.atan2(x, y) * (180.0 / Math.PI),
        elevation: range > 0 ? Math.asin(Math.max(-1, Math.min(1, z / range))) * (180.0 / Math.PI) : 0.0,
        _timestamp: timestamp,
      });
    }
    return map;
  }
}

export { MAGIC_WORD };
export default ReplayEngine;
