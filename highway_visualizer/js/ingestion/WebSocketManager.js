/**
 * WebSocketManager.js
 *
 * WebSocket binary client for network-bridged TI AWR2944P radar streams
 * (e.g., Raspberry Pi / Python serial-to-WS bridge), with exponential backoff
 * reconnect, raw `.bin` capture, and optional Web Worker TLV decoding.
 *
 * Compatible with Browser ES Modules and Node 24+.
 */

import { PacketSyncBuffer } from '../protocol/PacketSyncBuffer.js';
import { TLVParser } from '../protocol/TLVParser.js';

export const WS_STATES = Object.freeze({
  DISCONNECTED: 'DISCONNECTED',
  CONNECTING: 'CONNECTING',
  CONNECTED: 'CONNECTED',
  RECONNECTING: 'RECONNECTING',
});

export const DEFAULT_WS_URL = 'ws://localhost:8081';
export const DEFAULT_INITIAL_DELAY_MS = 1000;
export const DEFAULT_MAX_DELAY_MS = 16000;
export const DEFAULT_BACKOFF_MULTIPLIER = 1.5;
export const DEFAULT_JITTER = 0.2;

export class WebSocketManager {
  /**
   * @param {Object} [options={}]
   */
  constructor(options = {}) {
    this.url = options.url || DEFAULT_WS_URL;
    const hasCustomSyncBuffer = Boolean(options.packetSyncBuffer);
    this.packetSyncBuffer = options.packetSyncBuffer || new PacketSyncBuffer();

    this.onFrame = options.onFrame || null;
    this.onStatusChange = options.onStatusChange || null;
    this.onError = options.onError || null;
    this.onOpen = options.onOpen || null;
    this.onClose = options.onClose || null;
    this.onData = options.onData || options.onRawData || options.onBytes || null;

    this.autoReconnect = options.autoReconnect !== undefined ? options.autoReconnect : true;
    this.initialDelayMs = options.initialDelayMs || DEFAULT_INITIAL_DELAY_MS;
    this.maxDelayMs = options.maxDelayMs || DEFAULT_MAX_DELAY_MS;
    this.backoffMultiplier = options.backoffMultiplier || DEFAULT_BACKOFF_MULTIPLIER;
    this.jitter = options.jitter !== undefined ? options.jitter : DEFAULT_JITTER;

    this.state = WS_STATES.DISCONNECTED;
    this.reconnectAttempts = 0;
    this._reconnectTimer = null;
    this._intentionalClose = false;
    this.ws = null;

    this._listeners = new Map();

    this._rawCaptureChunks = [];
    this._rawCaptureBytes = 0;
    this._rawCaptureStartedAt = 0;
    this._isRecordingRaw = false;

    this._stats = {
      bytesReceived: 0,
      framesExtracted: 0,
      reconnectAttempts: 0,
      lastMessageTime: 0,
    };

    const wantsWorker = options.useWorker !== undefined ? Boolean(options.useWorker) : false;
    this.useWorker = Boolean(wantsWorker && !hasCustomSyncBuffer && typeof Worker !== 'undefined');
    this._worker = null;
    if (this.useWorker) {
      this._initWorker();
    }
  }

  _initWorker() {
    try {
      const workerUrl = new URL('./IngestionWorker.js', import.meta.url);
      this._worker = new Worker(workerUrl, { type: 'module' });
      this._worker.addEventListener('message', e => {
        const msg = e.data;
        if (!msg) return;
        if (msg.type === 'frame' && msg.frame) {
          this._stats.framesExtracted++;
          if (this.onFrame) this.onFrame(msg.frame);
          this._emit('frame', msg.frame);
        } else if (msg.type === 'error') {
          this._handleError(new Error(msg.message || 'Worker parse error'));
        }
      });
      this._worker.addEventListener('error', () => {
        try {
          this._worker?.terminate();
        } catch (_e) {}
        this._worker = null;
        this.useWorker = false;
      });
    } catch (_e) {
      this._worker = null;
      this.useWorker = false;
    }
  }

  static downloadBinary(bytes, filename = `awr2944_ws_capture_${Date.now()}.bin`) {
    if (!bytes || bytes.byteLength === 0) return false;
    if (typeof document === 'undefined' || typeof Blob === 'undefined' || typeof URL === 'undefined') {
      return false;
    }
    const blob = new Blob([bytes], { type: 'application/octet-stream' });
    const url = URL.createObjectURL(blob);
    const link = document.createElement('a');
    link.href = url;
    link.download = filename;
    document.body.appendChild(link);
    link.click();
    link.remove();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
    return true;
  }

  connect(url = null, mockWsInstance = null) {
    if (url) this.url = url;
    this._intentionalClose = false;

    if (this._reconnectTimer) {
      clearTimeout(this._reconnectTimer);
      this._reconnectTimer = null;
    }

    if (this.ws && (this.ws.readyState === 0 || this.ws.readyState === 1)) {
      return Promise.resolve(true);
    }

    this._setState(this.reconnectAttempts > 0 ? WS_STATES.RECONNECTING : WS_STATES.CONNECTING);

    return new Promise(resolve => {
      try {
        if (mockWsInstance) {
          this.ws = mockWsInstance;
        } else if (typeof WebSocket !== 'undefined') {
          this.ws = new WebSocket(this.url);
        } else {
          const err = new Error(
            'WebSocket is not defined in this environment. Pass mockWsInstance for testing.'
          );
          this._handleError(err);
          resolve(false);
          return;
        }

        this.ws.binaryType = 'arraybuffer';
        let resolved = false;

        const onOpen = event => {
          this.reconnectAttempts = 0;
          this._setState(WS_STATES.CONNECTED);
          if (this.onOpen) this.onOpen(event);
          this._emit('open', event);
          if (!resolved) {
            resolved = true;
            resolve(true);
          }
        };

        const onMessage = event => {
          this._handleIncomingMessage(event);
        };

        const onClose = event => {
          this._handleClose(event);
          if (!resolved) {
            resolved = true;
            resolve(false);
          }
        };

        const onError = event => {
          if (!this._intentionalClose) this._handleError(event);
        };

        if (typeof this.ws.addEventListener === 'function') {
          this.ws.addEventListener('open', onOpen);
          this.ws.addEventListener('message', onMessage);
          this.ws.addEventListener('close', onClose);
          this.ws.addEventListener('error', onError);
        } else {
          this.ws.onopen = onOpen;
          this.ws.onmessage = onMessage;
          this.ws.onclose = onClose;
          this.ws.onerror = onError;
        }
      } catch (err) {
        this._handleError(err);
        this._setState(WS_STATES.DISCONNECTED);
        resolve(false);
      }
    });
  }

  disconnect() {
    this._intentionalClose = true;

    if (this._reconnectTimer) {
      clearTimeout(this._reconnectTimer);
      this._reconnectTimer = null;
    }

    if (this.ws) {
      try {
        this.ws.close(1000, 'Normal manual closure');
      } catch (_e) {}
      this.ws = null;
    }

    if (this._worker) {
      try {
        this._worker.terminate();
      } catch (_e) {}
      this._worker = null;
    }

    this._setState(WS_STATES.DISCONNECTED);
  }

  isConnected() {
    return this.state === WS_STATES.CONNECTED;
  }

  getConnectionState() {
    return this.state;
  }

  send(data) {
    if (!this.isConnected() || !this.ws) {
      throw new Error('WebSocket is not connected');
    }
    this.ws.send(data);
  }

  sendCLICommand(command) {
    this.send(
      JSON.stringify({
        action: 'command',
        cmd: String(command || '').trim(),
      })
    );
  }

  computeBackoffDelay(
    attempt,
    baseDelay = this.initialDelayMs,
    multiplier = this.backoffMultiplier,
    maxDelay = this.maxDelayMs,
    withJitter = false
  ) {
    const raw = Math.min(maxDelay, baseDelay * Math.pow(multiplier, attempt));
    if (!withJitter) return raw;
    const factor = 1.0 + (Math.random() * 2 - 1) * this.jitter;
    return Math.min(maxDelay, Math.max(0, raw * factor));
  }

  setPacketSyncBuffer(buffer) {
    this.packetSyncBuffer = buffer;
  }

  getStats() {
    return {
      bytesReceived: this._stats.bytesReceived,
      framesExtracted: this._stats.framesExtracted,
      reconnectAttempts: this.reconnectAttempts,
      state: this.state,
      url: this.url,
    };
  }

  resetStats() {
    this._stats.bytesReceived = 0;
    this._stats.framesExtracted = 0;
    this._stats.reconnectAttempts = 0;
    this._stats.lastMessageTime = 0;
    if (this.packetSyncBuffer && typeof this.packetSyncBuffer.resetCounters === 'function') {
      this.packetSyncBuffer.resetCounters();
    }
    if (this._worker) {
      this._worker.postMessage({ type: 'reset' });
    }
  }

  on(event, callback) {
    if (!this._listeners.has(event)) this._listeners.set(event, new Set());
    this._listeners.get(event).add(callback);
    return this;
  }

  off(event, callback) {
    if (this._listeners.has(event)) {
      this._listeners.get(event).delete(callback);
    }
    return this;
  }

  _emit(event, ...args) {
    if (this._listeners.has(event)) {
      for (const cb of this._listeners.get(event)) {
        try {
          cb(...args);
        } catch (_e) {}
      }
    }
  }

  _handleIncomingMessage(event) {
    this._stats.lastMessageTime = Date.now();

    if (typeof Blob !== 'undefined' && event.data instanceof Blob) {
      event.data
        .arrayBuffer()
        .then(buffer => this._handleIncomingMessage({ data: buffer }))
        .catch(err => this._handleError(err));
      return;
    }

    if (
      event.data instanceof ArrayBuffer ||
      event.data instanceof Uint8Array ||
      ArrayBuffer.isView(event.data)
    ) {
      this.feedDataChunk(event.data);
      return;
    }

    if (typeof event.data === 'string') {
      this._emit('text', event.data);
      try {
        this._emit('json', JSON.parse(event.data));
      } catch (_e) {}
    }
  }

  _handleClose(event) {
    this.ws = null;
    if (this.onClose) this.onClose(event);
    this._emit('close', event);

    if (!this._intentionalClose && this.autoReconnect) {
      this._setState(WS_STATES.RECONNECTING);
      const delay = this.computeBackoffDelay(
        this.reconnectAttempts,
        this.initialDelayMs,
        this.backoffMultiplier,
        this.maxDelayMs,
        true
      );
      this.reconnectAttempts++;
      this._stats.reconnectAttempts = this.reconnectAttempts;
      this._emit('reconnecting', { attempt: this.reconnectAttempts, delay });

      this._reconnectTimer = setTimeout(() => {
        this._reconnectTimer = null;
        this.connect();
      }, delay);
    } else {
      this._setState(WS_STATES.DISCONNECTED);
    }
  }

  _handleError(error) {
    const err =
      error instanceof Error ? error : new Error(String(error?.message || 'WebSocket Error'));
    if (this.onError) this.onError(err);
    this._emit('error', err);
  }

  _setState(newState) {
    if (this.state !== newState) {
      this.state = newState;
      if (this.onStatusChange) this.onStatusChange(newState);
      this._emit('status', newState);
    }
  }

  startRecording() {
    return this.startRawCapture();
  }

  stopRecording() {
    const bytes = this.stopRawCapture();
    return bytes.byteLength > 0 ? bytes : null;
  }

  downloadRecording(filename) {
    const bytes = this.stopRecording();
    if (!bytes) return null;
    WebSocketManager.downloadBinary(bytes, filename);
    return bytes;
  }

  startRawCapture() {
    this._rawCaptureChunks = [];
    this._rawCaptureBytes = 0;
    this._rawCaptureStartedAt = typeof performance !== 'undefined' ? performance.now() : Date.now();
    this._isRecordingRaw = true;
    return true;
  }

  _recordRawChunk(chunk) {
    if (!this._isRecordingRaw || !chunk || chunk.byteLength === 0) return;
    const source =
      chunk instanceof Uint8Array
        ? chunk
        : ArrayBuffer.isView(chunk)
          ? new Uint8Array(chunk.buffer, chunk.byteOffset, chunk.byteLength)
          : new Uint8Array(chunk);
    const copy = source.slice();
    this._rawCaptureChunks.push(copy);
    this._rawCaptureBytes += copy.byteLength;
  }

  get isRecordingRaw() {
    return this._isRecordingRaw;
  }

  getRawCaptureStats() {
    return {
      recording: this._isRecordingRaw,
      bytes: this._rawCaptureBytes,
      chunks: this._rawCaptureChunks.length,
      elapsedMs:
        this._isRecordingRaw || this._rawCaptureStartedAt
          ? Math.max(
              0,
              (typeof performance !== 'undefined' ? performance.now() : Date.now()) -
                this._rawCaptureStartedAt
            )
          : 0,
    };
  }

  stopRawCapture() {
    this._isRecordingRaw = false;
    const output = new Uint8Array(this._rawCaptureBytes);
    let offset = 0;
    for (const chunk of this._rawCaptureChunks) {
      output.set(chunk, offset);
      offset += chunk.byteLength;
    }
    this._rawCaptureChunks = [];
    this._rawCaptureBytes = 0;
    return output;
  }

  feedDataChunk(chunk) {
    if (!chunk || chunk.byteLength === 0) return;
    const u8 =
      chunk instanceof Uint8Array
        ? chunk
        : ArrayBuffer.isView(chunk)
          ? new Uint8Array(chunk.buffer, chunk.byteOffset, chunk.byteLength)
          : new Uint8Array(chunk);

    this._recordRawChunk(u8);
    this._stats.bytesReceived += u8.length;
    if (this.onData) this.onData(u8);
    this._emit('data', u8);

    if (TLVParser.isRFRM(u8)) {
      this._stats.framesExtracted++;
      try {
        const frame = TLVParser.parseRFRM(u8);
        if (this.onFrame) this.onFrame(frame);
        this._emit('frame', frame);
      } catch (parseErr) {
        this._handleError(parseErr);
      }
      return;
    }

    if (this._worker) {
      try {
        const copy = u8.slice();
        this._worker.postMessage({ type: 'chunk', buffer: copy.buffer }, [copy.buffer]);
        return;
      } catch (_e) {
        this._worker = null;
        this.useWorker = false;
      }
    }

    if (this.packetSyncBuffer) {
      this.packetSyncBuffer.push(u8);
      const rawFrames = this.packetSyncBuffer.extractFrames();
      for (let i = 0; i < rawFrames.length; i++) {
        this._stats.framesExtracted++;
        try {
          const frame = TLVParser.parseFrame(rawFrames[i]);
          if (this.onFrame) this.onFrame(frame);
          this._emit('frame', frame);
        } catch (parseErr) {
          this._handleError(parseErr);
        }
      }
    }
  }
}

export default WebSocketManager;
