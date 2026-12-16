/**
 * PacketSyncBuffer.js
 *
 * Binary synchronization buffer for TI mmWave Radar UART/WebSocket streams.
 * Synchronizes on the 8-byte TI magic word, validates 40-byte frame headers,
 * handles fragmented chunks and 32-byte segment-aligned packets, and slices
 * complete validated frames cleanly.
 *
 * Compatible with Browser ES Modules and Node 24+.
 */

export const MAGIC_WORD = new Uint8Array([0x02, 0x01, 0x04, 0x03, 0x06, 0x05, 0x08, 0x07]);
export const MAGIC_WORD_BYTES = MAGIC_WORD;
export const HEADER_SIZE = 40;
export const SEGMENT_LEN = 32;
export const DEFAULT_MAX_BYTES = 2 * 1024 * 1024;
export const DEFAULT_INITIAL_CAPACITY = 262144;
export const MAX_PACKET_LEN = 65536;
export const MAX_TLVS = 32;

export class PacketSyncBuffer {
  /**
   * @param {number|Object} [maxBytesOrOptions=2*1024*1024]
   * @param {Object} [options={}]
   * @param {boolean} [options.alignToSegment=false]
   * @param {number} [options.maxPacketLen=65536]
   * @param {number} [options.maxTlvs=32]
   */
  constructor(maxBytesOrOptions = DEFAULT_MAX_BYTES, options = {}) {
    let maxBytes = DEFAULT_MAX_BYTES;
    let opts = options;

    if (typeof maxBytesOrOptions === 'number') {
      maxBytes = maxBytesOrOptions;
    } else if (typeof maxBytesOrOptions === 'object' && maxBytesOrOptions !== null) {
      opts = maxBytesOrOptions;
      if (typeof opts.maxBytes === 'number') {
        maxBytes = opts.maxBytes;
      } else if (typeof opts.capacity === 'number') {
        maxBytes = opts.capacity;
      }
    }

    this.maxBytes = Number.isFinite(maxBytes) && maxBytes > 0 ? Math.floor(maxBytes) : DEFAULT_MAX_BYTES;
    this.capacity = Math.min(this.maxBytes, DEFAULT_INITIAL_CAPACITY);
    this.buffer = new Uint8Array(this.capacity);
    this.readOffset = 0;
    this.writeOffset = 0;

    this.alignToSegment = Boolean(opts.alignToSegment);
    this.maxPacketLen = Number.isFinite(opts.maxPacketLen) && opts.maxPacketLen >= HEADER_SIZE
      ? opts.maxPacketLen
      : MAX_PACKET_LEN;
    this.maxTlvs = Number.isFinite(opts.maxTlvs) && opts.maxTlvs > 0 ? opts.maxTlvs : MAX_TLVS;

    this.framesExtracted = 0;
    this.bytesIngested = 0;
    this.compactions = 0;
    this.falseMagicWords = 0;
    this.droppedGarbageBytes = 0;
  }

  getBufferedCount() {
    return this.writeOffset - this.readOffset;
  }

  get unreadLength() {
    return this.writeOffset - this.readOffset;
  }

  get currentCapacity() {
    return this.capacity;
  }

  reset() {
    this.readOffset = 0;
    this.writeOffset = 0;
  }

  resetCounters() {
    this.framesExtracted = 0;
    this.bytesIngested = 0;
    this.compactions = 0;
    this.falseMagicWords = 0;
    this.droppedGarbageBytes = 0;
  }

  getStats() {
    return {
      bufferedBytes: this.writeOffset - this.readOffset,
      maxBytes: this.maxBytes,
      capacity: this.capacity,
      framesExtracted: this.framesExtracted,
      bytesIngested: this.bytesIngested,
      compactions: this.compactions,
      falseMagicWords: this.falseMagicWords,
      droppedGarbageBytes: this.droppedGarbageBytes,
    };
  }

  /**
   * Append a binary chunk into the synchronization buffer.
   * Compacts or grows up to `maxBytes`; if exceeded, drops oldest unread bytes.
   *
   * @param {Uint8Array|ArrayBuffer|ArrayBufferView} chunk
   */
  push(chunk) {
    if (!chunk) return;
    let u8;
    if (chunk instanceof Uint8Array) {
      u8 = chunk;
    } else if (ArrayBuffer.isView(chunk)) {
      u8 = new Uint8Array(chunk.buffer, chunk.byteOffset, chunk.byteLength);
    } else if (chunk instanceof ArrayBuffer) {
      u8 = new Uint8Array(chunk);
    } else {
      return;
    }

    const chunkLen = u8.byteLength;
    if (chunkLen === 0) return;

    this.bytesIngested += chunkLen;
    const unread = this.writeOffset - this.readOffset;

    if (this.writeOffset + chunkLen > this.capacity) {
      if (unread + chunkLen <= this.capacity) {
        if (unread > 0) {
          this.buffer.copyWithin(0, this.readOffset, this.writeOffset);
        }
        this.readOffset = 0;
        this.writeOffset = unread;
        this.compactions++;
      } else if (unread + chunkLen <= this.maxBytes) {
        const newCapacity = Math.min(this.maxBytes, Math.max(this.capacity * 2, unread + chunkLen));
        const newBuffer = new Uint8Array(newCapacity);
        if (unread > 0) {
          newBuffer.set(this.buffer.subarray(this.readOffset, this.writeOffset), 0);
        }
        this.buffer = newBuffer;
        this.capacity = newCapacity;
        this.readOffset = 0;
        this.writeOffset = unread;
        this.compactions++;
      } else {
        // Hard cap at maxBytes: keep the newest bytes so live sync recovers cleanly.
        if (this.capacity < this.maxBytes) {
          const newBuffer = new Uint8Array(this.maxBytes);
          const keepUnread = Math.max(0, this.maxBytes - chunkLen);
          if (keepUnread > 0 && unread > 0) {
            const copyStart = Math.max(this.readOffset, this.writeOffset - keepUnread);
            const copiedLen = this.writeOffset - copyStart;
            newBuffer.set(this.buffer.subarray(copyStart, this.writeOffset), 0);
            this.droppedGarbageBytes += unread - copiedLen;
            this.readOffset = 0;
            this.writeOffset = copiedLen;
          } else {
            this.droppedGarbageBytes += unread;
            this.readOffset = 0;
            this.writeOffset = 0;
          }
          this.buffer = newBuffer;
          this.capacity = this.maxBytes;
          this.compactions++;
        } else {
          const keepUnread = Math.max(0, this.maxBytes - chunkLen);
          if (keepUnread > 0 && unread > 0) {
            const copyStart = Math.max(this.readOffset, this.writeOffset - keepUnread);
            const copiedLen = this.writeOffset - copyStart;
            this.droppedGarbageBytes += unread - copiedLen;
            this.buffer.copyWithin(0, copyStart, this.writeOffset);
            this.readOffset = 0;
            this.writeOffset = copiedLen;
          } else {
            this.droppedGarbageBytes += unread;
            this.readOffset = 0;
            this.writeOffset = 0;
          }
          this.compactions++;
        }

        if (chunkLen > this.maxBytes) {
          const skip = chunkLen - this.maxBytes;
          this.droppedGarbageBytes += skip;
          this.buffer.set(u8.subarray(skip), 0);
          this.readOffset = 0;
          this.writeOffset = this.maxBytes;
          return;
        }
      }
    }

    this.buffer.set(u8, this.writeOffset);
    this.writeOffset += chunkLen;
  }

  _findMagicWord(startPos) {
    const limit = this.writeOffset - 8;
    let pos = startPos;

    while (pos <= limit) {
      const idx = this.buffer.indexOf(0x02, pos);
      if (idx === -1 || idx > limit) {
        return -1;
      }

      if (
        this.buffer[idx + 1] === 0x01 &&
        this.buffer[idx + 2] === 0x04 &&
        this.buffer[idx + 3] === 0x03 &&
        this.buffer[idx + 4] === 0x06 &&
        this.buffer[idx + 5] === 0x05 &&
        this.buffer[idx + 6] === 0x08 &&
        this.buffer[idx + 7] === 0x07
      ) {
        return idx;
      }

      pos = idx + 1;
    }

    return -1;
  }

  /**
   * Extract the next complete, header-validated frame packet.
   *
   * @returns {Uint8Array|null}
   */
  extractFrame() {
    while (true) {
      const unread = this.writeOffset - this.readOffset;

      if (unread < 8) {
        if (unread === 0) {
          this.readOffset = 0;
          this.writeOffset = 0;
        }
        return null;
      }

      const magicIdx = this._findMagicWord(this.readOffset);
      if (magicIdx === -1) {
        // Retain trailing 7 bytes in case the 8-byte magic word spans chunks.
        const keepBytes = Math.min(unread, 7);
        const discardCount = unread - keepBytes;
        if (discardCount > 0) {
          this.droppedGarbageBytes += discardCount;
          this.buffer.copyWithin(0, this.writeOffset - keepBytes, this.writeOffset);
          this.readOffset = 0;
          this.writeOffset = keepBytes;
        }
        return null;
      }

      if (magicIdx > this.readOffset) {
        this.droppedGarbageBytes += magicIdx - this.readOffset;
        this.readOffset = magicIdx;
      }

      if (this.writeOffset - this.readOffset < HEADER_SIZE) {
        return null;
      }

      const view = new DataView(
        this.buffer.buffer,
        this.buffer.byteOffset + this.readOffset,
        HEADER_SIZE
      );
      const totalPacketLen = view.getUint32(12, true);
      const numTLVs = view.getUint32(32, true);

      if (totalPacketLen < HEADER_SIZE || totalPacketLen > this.maxPacketLen || numTLVs > this.maxTlvs) {
        this.falseMagicWords++;
        this.droppedGarbageBytes++;
        this.readOffset += 1;
        continue;
      }

      let expectedPacketLen = totalPacketLen;
      if (this.alignToSegment && expectedPacketLen % SEGMENT_LEN !== 0) {
        expectedPacketLen = Math.ceil(expectedPacketLen / SEGMENT_LEN) * SEGMENT_LEN;
      }

      if (this.writeOffset - this.readOffset < expectedPacketLen) {
        return null;
      }

      const frameBytes = this.buffer.slice(this.readOffset, this.readOffset + expectedPacketLen);
      this.readOffset += expectedPacketLen;
      this.framesExtracted++;

      if (this.readOffset === this.writeOffset) {
        this.readOffset = 0;
        this.writeOffset = 0;
      }

      return frameBytes;
    }
  }

  /**
   * Extract all complete frames currently available in the buffer.
   *
   * @returns {Uint8Array[]}
   */
  extractFrames() {
    const frames = [];
    let frame;
    while ((frame = this.extractFrame()) !== null) {
      frames.push(frame);
    }
    return frames;
  }

  static roundUpToSegment(length, segmentLen = SEGMENT_LEN) {
    return Math.ceil(length / segmentLen) * segmentLen;
  }
}

PacketSyncBuffer.MAGIC_WORD = MAGIC_WORD;
PacketSyncBuffer.MAGIC_WORD_BYTES = MAGIC_WORD_BYTES;
PacketSyncBuffer.HEADER_SIZE = HEADER_SIZE;
PacketSyncBuffer.SEGMENT_LEN = SEGMENT_LEN;
PacketSyncBuffer.MAX_PACKET_LEN = MAX_PACKET_LEN;
PacketSyncBuffer.MAX_TLVS = MAX_TLVS;

export default PacketSyncBuffer;
