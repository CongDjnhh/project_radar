/**
 * IngestionWorker.js
 *
 * Dedicated Web Worker for off-main-thread PacketSyncBuffer framing
 * and TLVParser binary decoding.
 */

import { PacketSyncBuffer } from '../protocol/PacketSyncBuffer.js';
import { TLVParser } from '../protocol/TLVParser.js';

const syncBuffer = new PacketSyncBuffer();

if (typeof self !== 'undefined' && typeof self.addEventListener === 'function') {
  self.addEventListener('message', event => {
    const msg = event.data;
    if (!msg) return;

    if (msg.type === 'reset') {
      syncBuffer.reset();
      syncBuffer.resetCounters();
      return;
    }

    if (msg.type === 'chunk' && msg.buffer) {
      const u8 = msg.buffer instanceof Uint8Array ? msg.buffer : new Uint8Array(msg.buffer);
      syncBuffer.push(u8);

      const rawFrames = syncBuffer.extractFrames();
      for (let i = 0; i < rawFrames.length; i++) {
        try {
          const frame = TLVParser.parseFrame(rawFrames[i]);
          self.postMessage({
            type: 'frame',
            frame,
            stats: syncBuffer.getStats(),
          });
        } catch (err) {
          self.postMessage({
            type: 'error',
            message: err instanceof Error ? err.message : String(err),
          });
        }
      }
    }
  });
}
