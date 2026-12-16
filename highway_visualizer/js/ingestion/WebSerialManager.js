/**
 * WebSerialManager.js
 *
 * Dual-port Web Serial driver for TI AWR2944PEVM (and compatible mmWave EVMs):
 * - Data UART (UARTB): defaults to 3,125,000 baud, continuous binary TLV stream
 * - CLI UART (UARTA): defaults to 115,200 baud, prompt-synchronized .cfg uploader
 * - Raw `.bin` capture + download and Web Worker off-thread parsing with main-thread fallback
 *
 * Compatible with Browser ES Modules and Node 24+.
 */

import { PacketSyncBuffer } from '../protocol/PacketSyncBuffer.js';
import { TLVParser } from '../protocol/TLVParser.js';

export const DEFAULT_CLI_BAUD = 115200;
export const DEFAULT_DATA_BAUD_2944 = 3125000;
export const DEFAULT_DATA_BAUD_1843 = 921600;
export const DEFAULT_DATA_BAUD = DEFAULT_DATA_BAUD_2944;
export const AUTO_DATA_BAUD_RATES = Object.freeze([DEFAULT_DATA_BAUD_2944, DEFAULT_DATA_BAUD_1843]);
export const DEFAULT_PROMPT_TOKEN = 'mmwDemo:/>';

const SUPPORTED_PLATFORMS = new Set([0x2944, 0xa2944, 0x1843, 0xa1843, 0x6843, 0xa6843]);

export class WebSerialManager {
  /**
   * @param {Object} [options={}]
   */
  constructor(options = {}) {
    const hasCustomSyncBuffer = Boolean(options.packetSyncBuffer);
    this.packetSyncBuffer = options.packetSyncBuffer || new PacketSyncBuffer();

    this.onFrame = options.onFrame || null;
    this.onRawData = options.onRawData || options.onBytes || null;
    this.onCLILine = options.onCLILine || null;
    this.onError = options.onError || null;
    this.onStatusChange = options.onStatusChange || null;
    this.onDisconnect = options.onDisconnect || null;

    this.dataBaudRate = options.dataBaud ?? options.dataBaudRate ?? DEFAULT_DATA_BAUD_2944;
    this.autoDetectBaudRates = options.autoDetectBaudRates || AUTO_DATA_BAUD_RATES;
    this.autoDetectTimeoutMs = options.autoDetectTimeoutMs || 1500;
    this.cliBaudRate = options.cliBaud ?? options.cliBaudRate ?? DEFAULT_CLI_BAUD;
    this.promptToken = options.promptToken || DEFAULT_PROMPT_TOKEN;

    // CLI port state
    this.cliPort = null;
    this.isCLIConnectedState = false;
    this._cliReader = null;
    this._cliWriter = null;
    this._cliRunning = false;
    this._cliLoopPromise = null;
    this._cliAccumulator = '';
    this._pendingCLICommand = null;

    // Data port state
    this.dataPort = null;
    this.isDataConnectedState = false;
    this._dataReader = null;
    this._dataRunning = false;
    this._dataLoopPromise = null;

    this._listeners = new Map();

    // Raw binary Data-UART capture
    this._isRecordingRaw = false;
    this._rawCaptureChunks = [];
    this._rawCaptureBytes = 0;
    this._rawCaptureStartedAt = 0;

    this._stats = {
      bytesReceived: 0,
      framesExtracted: 0,
      falseMagicWords: 0,
      fps: 0,
      frameCountForFps: 0,
      fpsTimer: typeof performance !== 'undefined' ? performance.now() : Date.now(),
    };

    const wantsWorker = options.useWorker !== undefined ? Boolean(options.useWorker) : !hasCustomSyncBuffer;
    this.useWorker = Boolean(wantsWorker && typeof Worker !== 'undefined');
    this._worker = null;
    if (this.useWorker) {
      this._initWorker();
    }

    this._browserDisconnectHandler = null;
    this._initBrowserListeners();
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
          if (msg.stats) {
            this._stats.falseMagicWords = msg.stats.falseMagicWords || 0;
          }
          this._updateFps();
          this._dispatchFrame(msg.frame);
        } else if (msg.type === 'error') {
          this._dispatchError(new Error(msg.message || 'Worker parse error'));
        }
      });
      this._worker.addEventListener('error', () => {
        // Fallback cleanly to main-thread parsing if module worker cannot load.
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

  static isSupported() {
    return typeof navigator !== 'undefined' && 'serial' in navigator;
  }

  static downloadBinary(bytes, filename = `awr2944_capture_${Date.now()}.bin`) {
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

  async getAuthorizedPorts() {
    if (!WebSerialManager.isSupported()) return [];
    try {
      return await navigator.serial.getPorts();
    } catch (_e) {
      return [];
    }
  }

  // --------------------------------------------------------------------------
  // CLI Port (115200 baud)
  // --------------------------------------------------------------------------

  async connectCli(portOrBaud = null) {
    if (portOrBaud && typeof portOrBaud === 'object') {
      return this.openCLIPort(portOrBaud);
    }
    if (typeof portOrBaud === 'number') {
      this.setCLIBaudRate(portOrBaud);
    }
    return this.requestCLIPort();
  }

  async requestCLIPort() {
    if (!WebSerialManager.isSupported()) {
      throw new Error('Web Serial API is not supported in this browser environment.');
    }
    const port = await navigator.serial.requestPort();
    await this.openCLIPort(port);
    return port;
  }

  async openCLIPort(port) {
    if (!port) throw new Error('Port instance is required');
    if (this.cliPort) {
      await this.closeCLIPort();
    }

    this.cliPort = port;
    if (typeof port.open === 'function') {
      await port.open({
        baudRate: this.cliBaudRate,
        dataBits: 8,
        stopBits: 1,
        parity: 'none',
      });
    }

    this.isCLIConnectedState = true;
    this._cliAccumulator = '';

    if (port.readable && typeof port.readable.getReader === 'function') {
      this._cliReader = port.readable.getReader();
      this._cliRunning = true;
      this._cliLoopPromise = this._runCLILoop();
    }

    if (port.writable && typeof port.writable.getWriter === 'function') {
      this._cliWriter = port.writable.getWriter();
    }

    this._notifyStatus('cli', true);
    return true;
  }

  async closeCLIPort(reason = null) {
    if (!this.cliPort && !this.isCLIConnectedState) return;

    this._cliRunning = false;

    if (this._pendingCLICommand) {
      clearTimeout(this._pendingCLICommand.timer);
      const detail = reason ? `: ${reason.message || String(reason)}` : '';
      this._pendingCLICommand.reject(new Error(`CLI Port closed while command in flight${detail}`));
      this._pendingCLICommand = null;
    }

    if (this._cliReader) {
      try {
        await this._cliReader.cancel();
      } catch (_e) {}
    }
    if (this._cliLoopPromise) {
      try {
        await this._cliLoopPromise;
      } catch (_e) {}
      this._cliLoopPromise = null;
    }
    if (this._cliReader) {
      try {
        this._cliReader.releaseLock();
      } catch (_e) {}
      this._cliReader = null;
    }

    if (this._cliWriter) {
      try {
        await this._cliWriter.ready;
        this._cliWriter.releaseLock();
      } catch (_e) {}
      this._cliWriter = null;
    }

    if (this.cliPort && typeof this.cliPort.close === 'function') {
      try {
        await this.cliPort.close();
      } catch (_e) {}
    }

    this.cliPort = null;
    this.isCLIConnectedState = false;
    this._notifyStatus('cli', false);
  }

  isCLIConnected() {
    return this.isCLIConnectedState;
  }

  isCliConnected() {
    return this.isCLIConnectedState;
  }

  async sendCLICommand(command, timeoutMs = 2000) {
    if (!this.isCLIConnectedState) {
      throw new Error('CLI port not connected');
    }
    if (this._pendingCLICommand) {
      throw new Error(`CLI command "${this._pendingCLICommand.command}" is still awaiting prompt`);
    }

    const trimmed = String(command || '').trim();
    if (!trimmed) return '';

    if (this.onCLILine) this.onCLILine(`TX: ${trimmed}`);
    this._emit('cliLine', `TX: ${trimmed}`);

    const cmdBytes = new TextEncoder().encode(`${trimmed}\n`);

    if (!this._cliReader) {
      if (this._cliWriter) {
        await this._cliWriter.write(cmdBytes);
      }
      return `${trimmed}\nDone\n${this.promptToken}`;
    }

    return new Promise((resolve, reject) => {
      this._cliAccumulator = '';

      const timer = setTimeout(() => {
        if (this._pendingCLICommand === pending) {
          this._pendingCLICommand = null;
          reject(new Error(`CLI Command timeout (${timeoutMs}ms) waiting for prompt: "${trimmed}"`));
        }
      }, timeoutMs);

      const pending = {
        command: trimmed,
        resolve: resp => {
          clearTimeout(timer);
          resolve(resp);
        },
        reject: err => {
          clearTimeout(timer);
          reject(err);
        },
        timer,
      };

      this._pendingCLICommand = pending;

      if (this._cliWriter) {
        this._cliWriter.write(cmdBytes).catch(err => {
          clearTimeout(timer);
          if (this._pendingCLICommand === pending) {
            this._pendingCLICommand = null;
          }
          reject(err);
        });
      }
    });
  }

  /**
   * Parse and transmit an AWR2944P `.cfg` file line-by-line over the CLI UART.
   *
   * @param {string} text
   * @param {Function|null} [onProgress=null] - Callback `(current, total, cmd)`
   * @param {Object} [options={}]
   * @returns {Promise<number>}
   */
  async sendCfg(text, onProgress = null, options = {}) {
    const delayMs = options.lineDelayMs !== undefined ? options.lineDelayMs : 25;
    return this.uploadConfig(text, onProgress, delayMs, options);
  }

  async uploadConfig(configText, onProgress = null, lineDelayMs = 25, options = {}) {
    if (typeof configText !== 'string') {
      throw new TypeError('Config text must be a string');
    }
    if (!this.isCLIConnectedState) {
      throw new Error('CLI port not connected');
    }

    const rawLines = configText.split(/\r?\n/);
    const executableCommands = [];
    for (let i = 0; i < rawLines.length; i++) {
      const line = rawLines[i].trim();
      if (line.length > 0 && !line.startsWith('%') && !line.startsWith('#')) {
        executableCommands.push(line);
      }
    }

    if (executableCommands.length === 0) return 0;

    const stopOnError = options.stopOnError !== undefined ? options.stopOnError : true;
    const timeoutMs = options.timeoutMs || 2000;
    let sentCount = 0;

    for (let i = 0; i < executableCommands.length; i++) {
      const cmd = executableCommands[i];
      if (onProgress) {
        onProgress(i + 1, executableCommands.length, cmd);
      }

      const response = await this.sendCLICommand(cmd, timeoutMs);
      sentCount++;

      if (stopOnError && response.includes('Error')) {
        throw new Error(`Command failed with error response: "${cmd}" -> ${response}`);
      }

      if (lineDelayMs > 0 && i < executableCommands.length - 1) {
        await new Promise(r => setTimeout(r, lineDelayMs));
      }
    }

    return sentCount;
  }

  async sensorStart() {
    return this.sendCLICommand('sensorStart');
  }

  async sensorStop() {
    return this.sendCLICommand('sensorStop');
  }

  async queryVersion() {
    return this.sendCLICommand('version');
  }

  // --------------------------------------------------------------------------
  // Data Port (3,125,000 baud for AWR2944PEVM)
  // --------------------------------------------------------------------------

  async connectData(portOrBaud = null, baudRate = null) {
    if (portOrBaud && typeof portOrBaud === 'object') {
      return this.openDataPort(portOrBaud, baudRate);
    }
    const resolvedBaud =
      typeof portOrBaud === 'number' || portOrBaud === 'auto' ? portOrBaud : baudRate;
    return this.requestDataPort(resolvedBaud);
  }

  async requestDataPort(baudRate = null) {
    if (!WebSerialManager.isSupported()) {
      throw new Error('Web Serial API is not supported in this browser environment.');
    }
    const port = await navigator.serial.requestPort();
    await this.openDataPort(port, baudRate);
    return port;
  }

  async openDataPort(port, baudRate = null) {
    if (!port) throw new Error('Port instance is required');
    if (this.dataPort) {
      await this.closeDataPort();
    }

    if (baudRate === 'auto') {
      return this._openDataPortWithAutoBaud(port);
    }

    const rate = baudRate || this.dataBaudRate;
    this.dataBaudRate = rate;
    this.dataPort = port;

    if (typeof port.open === 'function') {
      await port.open({
        baudRate: rate,
        dataBits: 8,
        stopBits: 1,
        parity: 'none',
      });
    }

    this.isDataConnectedState = true;

    if (port.readable && typeof port.readable.getReader === 'function') {
      this._dataReader = port.readable.getReader();
      this._dataRunning = true;
      this._dataLoopPromise = this._runDataLoop();
    }

    this._notifyStatus('data', true, { baudRate: rate });
    return true;
  }

  async _openDataPortWithAutoBaud(port) {
    const attempts = [];
    for (const rate of this.autoDetectBaudRates) {
      let reader = null;
      let portOpened = false;
      try {
        await port.open({
          baudRate: rate,
          dataBits: 8,
          stopBits: 1,
          parity: 'none',
        });
        portOpened = true;
        if (!port.readable || typeof port.readable.getReader !== 'function') {
          throw new Error('Data port does not provide a readable stream');
        }

        reader = port.readable.getReader();
        const probeBuffer = new PacketSyncBuffer();
        let validatedFrame = null;
        let validatedPacket = null;
        const deadline = Date.now() + this.autoDetectTimeoutMs;

        while (!validatedFrame && Date.now() < deadline) {
          const timeoutMs = Math.max(1, deadline - Date.now());
          let timeoutId;
          const result = await Promise.race([
            reader.read().then(readResult => ({ readResult })),
            new Promise(resolve => {
              timeoutId = setTimeout(() => resolve({ timedOut: true }), timeoutMs);
            }),
          ]).finally(() => clearTimeout(timeoutId));

          if (result.timedOut) break;
          const { value, done } = result.readResult;
          if (done) throw new Error('Data stream closed before a valid radar frame arrived');
          if (!value || value.byteLength === 0) continue;

          this._recordRawChunk(value);
          this._emitRawChunk(value);
          this._stats.bytesReceived += value.byteLength;
          probeBuffer.push(value);

          const rawFrames = probeBuffer.extractFrames();
          for (let i = 0; i < rawFrames.length; i++) {
            try {
              const candidate = TLVParser.parseFrame(rawFrames[i]);
              if (!SUPPORTED_PLATFORMS.has(candidate.header.platform)) {
                throw new Error(`Unsupported radar platform 0x${candidate.header.platform.toString(16)}`);
              }
              validatedFrame = candidate;
              validatedPacket = rawFrames[i];
              break;
            } catch (error) {
              attempts.push(`${rate}: rejected frame (${error.message})`);
            }
          }
        }

        if (!validatedFrame) {
          throw new Error(
            `No complete valid radar frame received within ${this.autoDetectTimeoutMs} ms`
          );
        }

        this.dataBaudRate = rate;
        this.dataPort = port;
        this._dataReader = reader;
        this._dataRunning = true;
        this.packetSyncBuffer = probeBuffer;
        this.isDataConnectedState = true;
        this._notifyStatus('data', true, {
          baudRate: rate,
          autoDetected: true,
          firstFrameBytes: validatedPacket.byteLength,
        });
        this._stats.framesExtracted++;
        this._updateFps();
        this._dispatchFrame(validatedFrame);
        this._dataLoopPromise = this._runDataLoop();
        return true;
      } catch (error) {
        attempts.push(`${rate}: ${error.message}`);
        if (reader) {
          try {
            await reader.cancel();
          } catch (_e) {}
          try {
            reader.releaseLock();
          } catch (_e) {}
        }
        if (portOpened && typeof port.close === 'function') {
          try {
            await port.close();
          } catch (_e) {}
        }
      }
    }

    throw new Error(
      `Unable to detect Data UART baud rate (${this.autoDetectBaudRates.join(', ')}). ${attempts.join('; ')}`
    );
  }

  async closeDataPort() {
    if (!this.dataPort && !this.isDataConnectedState) return;

    this._dataRunning = false;

    if (this._dataReader) {
      try {
        await this._dataReader.cancel();
      } catch (_e) {}
    }
    if (this._dataLoopPromise) {
      try {
        await this._dataLoopPromise;
      } catch (_e) {}
      this._dataLoopPromise = null;
    }
    if (this._dataReader) {
      try {
        this._dataReader.releaseLock();
      } catch (_e) {}
      this._dataReader = null;
    }

    if (this.dataPort && typeof this.dataPort.close === 'function') {
      try {
        await this.dataPort.close();
      } catch (_e) {}
    }

    this.dataPort = null;
    this.isDataConnectedState = false;
    this._notifyStatus('data', false);
  }

  isDataConnected() {
    return this.isDataConnectedState;
  }

  setDataBaudRate(baudRate) {
    const rate = Number(baudRate);
    if (!Number.isInteger(rate) || rate <= 0) {
      throw new Error(`Invalid Data UART baud rate: ${baudRate}`);
    }
    this.dataBaudRate = rate;
  }

  setCLIBaudRate(baudRate) {
    const rate = Number(baudRate);
    if (!Number.isInteger(rate) || rate <= 0) {
      throw new Error(`Invalid CLI UART baud rate: ${baudRate}`);
    }
    this.cliBaudRate = rate;
  }

  // --------------------------------------------------------------------------
  // Raw Binary Capture & Ingestion
  // --------------------------------------------------------------------------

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
    WebSerialManager.downloadBinary(bytes, filename);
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

  _emitRawChunk(chunk) {
    if (!chunk || chunk.byteLength === 0) return;
    if (!this.onRawData && !this._listeners.has('rawData')) return;
    const u8 =
      chunk instanceof Uint8Array
        ? chunk
        : ArrayBuffer.isView(chunk)
          ? new Uint8Array(chunk.buffer, chunk.byteOffset, chunk.byteLength)
          : new Uint8Array(chunk);
    if (this.onRawData) {
      try {
        this.onRawData(u8);
      } catch (_e) {}
    }
    this._emit('rawData', u8);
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
    this._emitRawChunk(u8);

    this._stats.bytesReceived += u8.length;
    this.packetSyncBuffer.push(u8);

    const rawFrames = this.packetSyncBuffer.extractFrames();
    for (let i = 0; i < rawFrames.length; i++) {
      this._stats.framesExtracted++;
      this._updateFps();
      try {
        const frame = TLVParser.parseFrame(rawFrames[i]);
        this._dispatchFrame(frame);
      } catch (parseErr) {
        this._dispatchError(parseErr);
      }
    }
  }

  async disconnect() {
    return this.disconnectAll();
  }

  async disconnectAll() {
    await Promise.all([this.closeCLIPort(), this.closeDataPort()]);
    if (this._worker) {
      try {
        this._worker.terminate();
      } catch (_e) {}
      this._worker = null;
    }
  }

  getStats() {
    return {
      bytesReceived: this._stats.bytesReceived,
      framesExtracted: this._stats.framesExtracted,
      falseMagicWords:
        (this.packetSyncBuffer ? this.packetSyncBuffer.falseMagicWords : 0) +
        (this._stats.falseMagicWords || 0),
      fps: parseFloat(this._stats.fps.toFixed(1)),
      cliConnected: this.isCLIConnectedState,
      dataConnected: this.isDataConnectedState,
      dataBaudRate: this.dataBaudRate,
      cliBaudRate: this.cliBaudRate,
      recordingRaw: this._isRecordingRaw,
      rawCaptureBytes: this._rawCaptureBytes,
    };
  }

  resetStats() {
    this._stats.bytesReceived = 0;
    this._stats.framesExtracted = 0;
    this._stats.falseMagicWords = 0;
    this._stats.fps = 0;
    this._stats.frameCountForFps = 0;
    this._stats.fpsTimer = typeof performance !== 'undefined' ? performance.now() : Date.now();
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

  _dispatchFrame(frame) {
    try {
      if (this.onFrame) this.onFrame(frame);
    } catch (err) {
      this._dispatchError(err);
    }
    this._emit('frame', frame);
  }

  _dispatchError(err) {
    this._emit('error', err);
    if (this.onError) this.onError(err);
  }

  async _runDataLoop() {
    try {
      while (this._dataRunning && this._dataReader) {
        const { value, done } = await this._dataReader.read();
        if (done) break;
        if (value && value.length > 0) {
          if (this._worker) {
            this._recordRawChunk(value);
            this._emitRawChunk(value);
            this._stats.bytesReceived += value.byteLength;
            try {
              const transferable =
                value.byteOffset === 0 && value.byteLength === value.buffer.byteLength
                  ? value.buffer
                  : value.slice().buffer;
              this._worker.postMessage({ type: 'chunk', buffer: transferable }, [transferable]);
            } catch (_e) {
              this._worker = null;
              this.useWorker = false;
              this.feedDataChunk(value);
            }
          } else {
            this.feedDataChunk(value);
          }
        }
      }
    } catch (err) {
      if (this._dataRunning) {
        if (
          err.name === 'NetworkError' ||
          String(err).includes('lost') ||
          String(err).includes('device')
        ) {
          this._handlePhysicalDisconnect('data', err);
        } else {
          this._dispatchError(err);
        }
      }
    }
  }

  async _runCLILoop() {
    const decoder = new TextDecoder();
    try {
      while (this._cliRunning && this._cliReader) {
        const { value, done } = await this._cliReader.read();
        if (done) {
          if (this._cliRunning) {
            void this._handlePhysicalDisconnect(
              'cli',
              new Error('CLI readable stream ended unexpectedly')
            );
          }
          break;
        }
        if (value) {
          const text = typeof value === 'string' ? value : decoder.decode(value, { stream: true });
          this._handleIncomingCLIText(text);
        }
      }
    } catch (err) {
      if (this._cliRunning) {
        if (
          err.name === 'NetworkError' ||
          String(err).includes('lost') ||
          String(err).includes('device')
        ) {
          this._handlePhysicalDisconnect('cli', err);
        } else {
          this._dispatchError(err);
        }
      }
    }
  }

  _handleIncomingCLIText(text) {
    this._cliAccumulator += text;

    if (this._cliAccumulator.includes(this.promptToken)) {
      const fullResponse = this._cliAccumulator;
      this._cliAccumulator = '';

      if (this._pendingCLICommand) {
        const pending = this._pendingCLICommand;
        this._pendingCLICommand = null;

        let cleaned = fullResponse;
        if (cleaned.startsWith(pending.command)) {
          cleaned = cleaned.substring(pending.command.length).replace(/^[\r\n]+/, '');
        }
        const trimmedResp = cleaned.trim();
        if (this.onCLILine) this.onCLILine(`RX: ${trimmedResp}`);
        this._emit('cliLine', `RX: ${trimmedResp}`);
        pending.resolve(trimmedResp);
      } else {
        const trimmedResp = fullResponse.trim();
        if (this.onCLILine) this.onCLILine(`RX: ${trimmedResp}`);
        this._emit('cliLine', `RX: ${trimmedResp}`);
      }
    }
  }

  _notifyStatus(portType, connected, details = {}) {
    const statusObj = {
      type: portType,
      portType,
      connected,
      cliConnected: this.isCLIConnectedState,
      dataConnected: this.isDataConnectedState,
      ...(connected
        ? { baudRate: portType === 'data' ? this.dataBaudRate : this.cliBaudRate }
        : {}),
      ...details,
    };
    if (this.onStatusChange) this.onStatusChange(statusObj);
    this._emit('status', statusObj);
  }

  async _handlePhysicalDisconnect(portType, error) {
    const err = error || new Error(`Physical disconnect on ${portType} port`);
    if (portType === 'cli') {
      await this.closeCLIPort(err);
    } else if (portType === 'data') {
      await this.closeDataPort();
    }
    const info = { portType, error: err };
    if (this.onDisconnect) this.onDisconnect(info);
    this._emit('disconnect', info);
  }

  _updateFps() {
    const now = typeof performance !== 'undefined' && performance.now ? performance.now() : Date.now();
    this._stats.frameCountForFps++;
    const elapsed = now - this._stats.fpsTimer;
    if (elapsed >= 1000) {
      this._stats.fps = (this._stats.frameCountForFps * 1000) / elapsed;
      this._stats.frameCountForFps = 0;
      this._stats.fpsTimer = now;
    }
  }

  _initBrowserListeners() {
    if (
      typeof navigator !== 'undefined' &&
      navigator.serial &&
      typeof navigator.serial.addEventListener === 'function'
    ) {
      this._browserDisconnectHandler = event => {
        if (event.port === this.cliPort) {
          this._handlePhysicalDisconnect('cli', new Error('Device unplugged'));
        } else if (event.port === this.dataPort) {
          this._handlePhysicalDisconnect('data', new Error('Device unplugged'));
        }
      };
      navigator.serial.addEventListener('disconnect', this._browserDisconnectHandler);
    }
  }
}

export default WebSerialManager;
