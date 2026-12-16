/**
 * test_protocol.js
 *
 * Comprehensive verification suite for AWR2944P protocol framing, TLV decoding,
 * highway physics mock generator, and ingestion transport modules.
 *
 * Run: node highway_visualizer/tests/test_protocol.js
 */

import assert from 'node:assert/strict';
import {
  PacketSyncBuffer,
  MAGIC_WORD,
  HEADER_SIZE as SYNC_HEADER_SIZE,
  SEGMENT_LEN as SYNC_SEGMENT_LEN,
} from '../js/protocol/PacketSyncBuffer.js';
import {
  TLVParser,
  HEADER_SIZE,
  TLV_HEADER_SIZE,
  SEGMENT_LEN,
  TLV_TYPES,
} from '../js/protocol/TLVParser.js';
import { AWR2944HighwayMock, AWR2944_PLATFORM } from '../js/protocol/AWR2944HighwayMock.js';
import {
  WebSerialManager,
  DEFAULT_CLI_BAUD,
  DEFAULT_DATA_BAUD_2944,
} from '../js/ingestion/WebSerialManager.js';
import { WebSocketManager, WS_STATES } from '../js/ingestion/WebSocketManager.js';
import { ReplayEngine } from '../js/ingestion/ReplayEngine.js';

let passed = 0;
let failed = 0;

async function runTest(name, fn) {
  try {
    await fn();
    passed++;
    console.log(`  PASS: ${name}`);
  } catch (err) {
    failed++;
    console.error(`  FAIL: ${name}\n    ${err.stack || err.message}`);
  }
}

function buildTlv(type, payloadBytes) {
  const buf = new Uint8Array(TLV_HEADER_SIZE + payloadBytes.byteLength);
  const view = new DataView(buf.buffer);
  view.setUint32(0, type, true);
  view.setUint32(4, payloadBytes.byteLength, true);
  buf.set(payloadBytes, TLV_HEADER_SIZE);
  return buf;
}

function buildPacket({
  version = 0x04070201,
  platform = 0x2944,
  frameNumber = 1,
  timeCpuCycles = 100000,
  numDetectedObj = 0,
  tlvs = [],
} = {}) {
  let tlvLen = 0;
  for (const t of tlvs) tlvLen += t.byteLength;
  const unpadded = HEADER_SIZE + tlvLen;
  const totalPacketLen = Math.ceil(unpadded / SEGMENT_LEN) * SEGMENT_LEN;
  const pkt = new Uint8Array(totalPacketLen);
  pkt.set(MAGIC_WORD, 0);

  const view = new DataView(pkt.buffer);
  view.setUint32(8, version, true);
  view.setUint32(12, totalPacketLen, true);
  view.setUint32(16, platform, true);
  view.setUint32(20, frameNumber, true);
  view.setUint32(24, timeCpuCycles, true);
  view.setUint32(28, numDetectedObj, true);
  view.setUint32(32, tlvs.length, true);
  view.setUint32(36, 0, true);

  let off = HEADER_SIZE;
  for (const t of tlvs) {
    pkt.set(t, off);
    off += t.byteLength;
  }
  return pkt;
}

await runTest('1. Constants and 40B header / 32B segment alignment contracts', () => {
  assert.equal(HEADER_SIZE, 40);
  assert.equal(SYNC_HEADER_SIZE, 40);
  assert.equal(TLV_HEADER_SIZE, 8);
  assert.equal(SEGMENT_LEN, 32);
  assert.equal(SYNC_SEGMENT_LEN, 32);
  assert.deepEqual(
    Array.from(MAGIC_WORD),
    [0x02, 0x01, 0x04, 0x03, 0x06, 0x05, 0x08, 0x07]
  );
  assert.equal(TLVParser.isMagicWord(MAGIC_WORD, 0), true);
  assert.equal(TLVParser.isMagicWord(new Uint8Array([0, 1, 2, 3, 4, 5, 6, 7]), 0), false);
});

await runTest('2. PacketSyncBuffer extracts split chunks, noisy preamble, and rejects false magic', () => {
  const sb = new PacketSyncBuffer();

  // Noisy preamble + false magic word (bad length 999999) + 2 real frames
  const preamble = new Uint8Array([0xaa, 0x55, 0xff, 0x00, 0x13, 0x37]);
  const falseMagic = new Uint8Array(40);
  falseMagic.set(MAGIC_WORD, 0);
  new DataView(falseMagic.buffer).setUint32(12, 999999, true);
  new DataView(falseMagic.buffer).setUint32(32, 99, true);

  const f1 = buildPacket({ frameNumber: 101, platform: 0x2944 });
  const f2 = buildPacket({ frameNumber: 102, platform: 0x2944 });

  const stream = new Uint8Array(preamble.length + falseMagic.length + f1.length + f2.length);
  let pos = 0;
  stream.set(preamble, pos);
  pos += preamble.length;
  stream.set(falseMagic, pos);
  pos += falseMagic.length;
  stream.set(f1, pos);
  pos += f1.length;
  stream.set(f2, pos);

  // Feed irregular split chunks (including inside magic word and header)
  const chunkSizes = [3, 5, 7, 11, 17, 19, 23];
  const extracted = [];
  let cursor = 0;
  let ci = 0;
  while (cursor < stream.length) {
    const sz = Math.min(chunkSizes[ci % chunkSizes.length], stream.length - cursor);
    sb.push(stream.subarray(cursor, cursor + sz));
    extracted.push(...sb.extractFrames());
    cursor += sz;
    ci++;
  }

  assert.equal(extracted.length, 2);
  const parsed1 = TLVParser.parseFrame(extracted[0]);
  const parsed2 = TLVParser.parseFrame(extracted[1]);
  assert.equal(parsed1.header.frameNumber, 101);
  assert.equal(parsed2.header.frameNumber, 102);
  assert.equal(parsed1.header.platform, 0x2944);
  assert.equal(parsed1.header.totalPacketLen % 32, 0);

  const stats = sb.getStats();
  assert.equal(stats.framesExtracted, 2);
  assert.equal(stats.falseMagicWords, 1);
  assert.ok(stats.droppedGarbageBytes >= preamble.length);
  assert.equal(stats.bufferedBytes, 0);

  sb.push(new Uint8Array([1, 2, 3, 4]));
  assert.equal(sb.getStats().bufferedBytes, 4);
  sb.reset();
  assert.equal(sb.getStats().bufferedBytes, 0);
});

await runTest('3. TLV 1 + TLV 7 order-independent merge, TLV 2/3/6/9 round-trip', () => {
  // TLV 1: 2 points
  const pts = new Uint8Array(32);
  const pView = new DataView(pts.buffer);
  pView.setFloat32(0, 2.5, true);
  pView.setFloat32(4, 40.0, true);
  pView.setFloat32(8, -4.0, true);
  pView.setFloat32(12, -22.5, true);
  pView.setFloat32(16, -3.0, true);
  pView.setFloat32(20, 60.0, true);
  pView.setFloat32(24, -3.5, true);
  pView.setFloat32(28, 25.0, true);

  // TLV 7: 2 side info records
  const side = new Uint8Array(8);
  const sView = new DataView(side.buffer);
  sView.setInt16(0, 315, true); // 31.5 dB
  sView.setInt16(2, 840, true); // 84.0 dB
  sView.setInt16(4, 275, true); // 27.5 dB
  sView.setInt16(6, 855, true); // 85.5 dB

  // TLV 2 & 3: Q9 profiles
  const prof = new Uint8Array(4);
  new DataView(prof.buffer).setUint16(0, 512, true); // 20*log10(2) ~ 6.0206 dB
  new DataView(prof.buffer).setUint16(2, 0, true); // -Infinity dB

  // TLV 6: 24B stats
  const stats = new Uint8Array(24);
  const stView = new DataView(stats.buffer);
  stView.setUint32(0, 4100, true);
  stView.setUint32(4, 900, true);
  stView.setUint32(8, 45000, true);
  stView.setUint32(12, 120, true);
  stView.setUint32(16, 28, true);
  stView.setUint32(20, 12, true);

  // TLV 9: 28B MmwDemo_temperatureStats
  const temp = new Uint8Array(28);
  const tView = new DataView(temp.buffer);
  tView.setInt32(0, 0, true); // tempReportValid = 0
  tView.setUint32(4, 123456, true);
  for (let i = 0; i < 10; i++) {
    tView.setInt16(8 + i * 2, 45 + i, true);
  }

  const tlv1 = buildTlv(TLV_TYPES.DETECTED_POINTS, pts);
  const tlv7 = buildTlv(TLV_TYPES.DETECTED_POINTS_SIDE_INFO, side);
  const tlv2 = buildTlv(TLV_TYPES.RANGE_PROFILE, prof);
  const tlv3 = buildTlv(TLV_TYPES.NOISE_PROFILE, prof);
  const tlv6 = buildTlv(TLV_TYPES.STATS, stats);
  const tlv9 = buildTlv(TLV_TYPES.TEMPERATURE_STATS, temp);

  // Deliberately emit TLV 7 BEFORE TLV 1 to prove order independence
  const pkt = buildPacket({
    frameNumber: 77,
    platform: 0x2944,
    numDetectedObj: 2,
    tlvs: [tlv7, tlv1, tlv2, tlv3, tlv6, tlv9],
  });
  assert.equal(pkt.byteLength % 32, 0);

  const frame = TLVParser.parseFrame(pkt);
  assert.equal(frame.header.platform, 0x2944);
  assert.equal(frame.header.platformName, 'AWR2944');
  assert.equal(frame.header.versionString, '4.7.2.1');
  assert.equal(frame.points.length, 2);
  assert.ok(Math.abs(frame.points[0].x - 2.5) < 1e-5);
  assert.ok(Math.abs(frame.points[0].snr_db - 31.5) < 1e-5);
  assert.ok(Math.abs(frame.points[0].noise_db - 84.0) < 1e-5);
  assert.ok(Math.abs(frame.points[1].snr_db - 27.5) < 1e-5);
  assert.ok(Math.abs(frame.points[1].noise_db - 85.5) < 1e-5);
  assert.ok(Math.abs(frame.points[0].range - Math.hypot(2.5, 40.0, -4.0)) < 1e-4);

  assert.equal(TLVParser.q9ToDb(0), -Infinity);
  assert.ok(Math.abs(frame.rangeProfile.db[0] - 6.0205999) < 1e-3);
  assert.equal(frame.noiseProfile.db[1], -Infinity);

  assert.equal(frame.stats.interFrameProcessingTime, 4100);
  assert.equal(frame.stats.activeFrameCPULoad, 28);
  assert.equal(frame.temperatureStats.isValid, true);
  assert.equal(frame.temperatureStats.sensorsDegC.Rx0, 45);
  assert.equal(frame.temperatureStats.sensorsDegC.Dig1, 54);
  assert.equal(frame.tlvCounts[TLV_TYPES.DETECTED_POINTS], 1);
  assert.equal(frame.tlvCounts[TLV_TYPES.TEMPERATURE_STATS], 1);
});

await runTest('4. Forward-compatible TLV 10 (HECR), TLV 11, TLV 12, TLV 1010 (TI Track List), TLV 20/22', () => {
  // TLV 10: 40B MmwDemo_tracker_out on platform 0x2944
  const tlv10Payload = new Uint8Array(80); // 2 tracks
  const v10 = new DataView(tlv10Payload.buffer);
  v10.setFloat32(0, -2.6, true);
  v10.setFloat32(4, 52.0, true);
  v10.setFloat32(8, -4.5, true);
  v10.setFloat32(12, 0.1, true);
  v10.setFloat32(16, -24.5, true);
  v10.setFloat32(20, 0.0, true);
  v10.setFloat32(24, 0.0, true);
  v10.setFloat32(28, -0.2, true);
  v10.setFloat32(32, 0.0, true);
  v10.setUint32(36, 3, true);
  v10.setFloat32(40, 2.6, true);
  v10.setFloat32(44, 70.0, true);
  v10.setUint32(76, 3, true);

  // TLV 11: RANSAC mask (uint8[])
  const maskPayload = new Uint8Array([1, 0, 1, 1]);

  // TLV 12: HECR compact points (8B each)
  const compactPayload = new Uint8Array(8);
  const vc = new DataView(compactPayload.buffer);
  vc.setInt16(0, 16383, true); // ~0.5
  vc.setInt16(2, -3277, true); // ~-0.1
  vc.setInt16(4, 42, true);
  vc.setInt16(6, -15, true);

  // TLV 1010: TI Track List minimal 40B (uint32 tid + 9 floats)
  const tiTrack40 = new Uint8Array(40);
  const vt40 = new DataView(tiTrack40.buffer);
  vt40.setUint32(0, 99, true);
  vt40.setFloat32(4, 6.375, true);
  vt40.setFloat32(8, 88.0, true);
  vt40.setFloat32(12, -4.0, true);
  vt40.setFloat32(16, 0.0, true);
  vt40.setFloat32(20, 29.0, true);

  const pktAwr = buildPacket({
    frameNumber: 5,
    platform: 0x2944,
    tlvs: [
      buildTlv(TLV_TYPES.RADAR_CUBE_OR_HECR_TRACKER, tlv10Payload),
      buildTlv(TLV_TYPES.HECR_RANSAC_MASK, maskPayload),
      buildTlv(TLV_TYPES.HECR_COMPACT_POINTS, compactPayload),
      buildTlv(TLV_TYPES.TRACK_LIST_TI, tiTrack40),
    ],
  });

  const frameAwr = TLVParser.parseFrame(pktAwr);
  assert.equal(frameAwr.hardwareTracks.length, 3);
  assert.equal(frameAwr.hardwareTracks[0].trackId, 1);
  assert.ok(Math.abs(frameAwr.hardwareTracks[0].x - -2.6) < 1e-4);
  assert.ok(Math.abs(frameAwr.hardwareTracks[0].vy - -24.5) < 1e-4);
  assert.equal(frameAwr.hardwareTracks[0].state, 3);
  assert.equal(frameAwr.hardwareTracks[2].trackId, 99);
  assert.ok(Math.abs(frameAwr.hardwareTracks[2].vy - 29.0) < 1e-4);

  assert.deepEqual(Array.from(frameAwr.ransacMask), [1, 0, 1, 1]);
  assert.equal(frameAwr.compactPoints.length, 1);
  assert.equal(frameAwr.compactPoints[0].rangeIdx, 42);
  assert.equal(frameAwr.compactPoints[0].dopplerIdx, -15);
  assert.ok(Math.abs(frameAwr.compactPoints[0].azimSinPhase - 0.5) < 1e-3);

  // Also test full 112B TI track list + TLV 20/22 + non-AWR TLV 10 radarCube fallback
  const tiTrack112 = new Uint8Array(112);
  const vt112 = new DataView(tiTrack112.buffer);
  vt112.setUint32(0, 777, true);
  vt112.setFloat32(4, -5.0, true);
  vt112.setFloat32(8, 30.0, true);
  vt112.setFloat32(20, -18.0, true);
  vt112.setFloat32(108, 0.92, true);

  const bbox20 = new Uint8Array(32);
  const vb20 = new DataView(bbox20.buffer);
  vb20.setFloat32(0, 1.5, true);
  vb20.setFloat32(4, 10.0, true);
  vb20.setUint16(30, 0x8305, true);

  const pktIwr = buildPacket({
    frameNumber: 6,
    platform: 0x1843,
    tlvs: [
      buildTlv(TLV_TYPES.RADAR_CUBE_OR_HECR_TRACKER, new Uint8Array([1, 2, 3, 4])),
      buildTlv(TLV_TYPES.TRACK_LIST_TI, tiTrack112),
      buildTlv(TLV_TYPES.CUSTOM_OBSTACLES, bbox20),
    ],
  });
  const frameIwr = TLVParser.parseFrame(pktIwr);
  assert.equal(frameIwr.hardwareTracks.length, 1);
  assert.equal(frameIwr.hardwareTracks[0].trackId, 777);
  assert.ok(Math.abs(frameIwr.hardwareTracks[0].confidence - 0.92) < 1e-4);
  assert.deepEqual(Array.from(frameIwr.radarCube), [1, 2, 3, 4]);
  assert.equal(frameIwr.obstacles.length, 1);
  assert.equal(frameIwr.obstacles[0].trackId, 5);
});

await runTest('5. AWR2944HighwayMock emits valid binary AWR2944P packets and accurate radial Doppler', () => {
  const mock = new AWR2944HighwayMock({
    fps: 20,
    scenario: 'normal',
    highwayMode: 'bidirectional',
    includeProfiles: true,
    includeHardwareTrackerTlv: true,
  });

  const sb = new PacketSyncBuffer();
  const { bytes, groundTruth } = mock.stepPacket(0.05);

  assert.ok(bytes instanceof Uint8Array);
  assert.equal(bytes.byteLength % 32, 0);
  assert.equal(groundTruth.length, 8);
  const lanesSeen = new Set(groundTruth.map(v => v.laneId));
  assert.deepEqual([...lanesSeen].sort(), [1, 2, 3, 4]);

  sb.push(bytes);
  const extracted = sb.extractFrames();
  assert.equal(extracted.length, 1);

  const frame = TLVParser.parseFrame(extracted[0]);
  assert.equal(frame.header.platform, AWR2944_PLATFORM);
  assert.equal(frame.header.platform, 0x2944);
  assert.equal(frame.header.totalPacketLen, bytes.byteLength);
  assert.ok(frame.points.length > 20);
  assert.ok(frame.points.every(p => p.snr_db !== null && p.noise_db !== null));
  assert.ok(frame.stats !== null);
  assert.ok(frame.temperatureStats !== null && frame.temperatureStats.isValid);
  assert.ok(frame.rangeProfile !== null && frame.rangeProfile.numBins === 256);
  assert.ok(frame.noiseProfile !== null && frame.noiseProfile.numBins === 256);
  assert.equal(frame.hardwareTracks.length, groundTruth.length);

  // Verify radar sensor-frame Z (< 0 below 5.5m gantry) and radial Doppler math for moving points
  const movingPts = frame.points.filter(p => Math.abs(p.velocity) > 5.0);
  assert.ok(movingPts.length > 15);
  for (const pt of movingPts) {
    assert.ok(pt.z < 0, `Expected sensor-frame Z < 0 below 5.5m gantry, got ${pt.z}`);
    // Match nearest ground truth vehicle by road X/Y
    let bestGt = null;
    let bestDist = Infinity;
    for (const gt of groundTruth) {
      const d = Math.hypot(pt.x - gt.x, pt.y - gt.y);
      if (d < bestDist) {
        bestDist = d;
        bestGt = gt;
      }
    }
    assert.ok(bestGt && bestDist < 7.0);
    const r = Math.hypot(pt.x, pt.y, pt.z);
    const expectedVr = (pt.x * bestGt.vx + pt.y * bestGt.vy) / r;
    assert.ok(
      Math.abs(pt.velocity - expectedVr) <= 0.35,
      `Radial Doppler mismatch: got ${pt.velocity.toFixed(3)}, expected ${expectedVr.toFixed(3)}`
    );
  }

  // Test scenario & mode switching
  mock.setScenario('overspeed');
  const over = mock.stepPacket(0.05);
  assert.ok(over.groundTruth.some(v => v.speedKmh > 100));

  mock.setHighwayConfig({ highwayMode: 'oneway', oneWayDirection: 'receding' });
  const oneway = mock.stepPacket(0.05);
  assert.ok(oneway.groundTruth.every(v => v.vy > 0));
});

await runTest('6. AWR2944HighwayMock start/stop streams Uint8Array packets', async () => {
  const mock = new AWR2944HighwayMock({ fps: 50 });
  const packets = [];
  mock.start(bytes => {
    assert.ok(bytes instanceof Uint8Array);
    packets.push(bytes);
  });
  await new Promise(resolve => setTimeout(resolve, 90));
  mock.stop();
  assert.ok(packets.length >= 2, `Expected >= 2 streamed packets, got ${packets.length}`);
});

await runTest('7. WebSerialManager, WebSocketManager, and ReplayEngine AWR2944P defaults & recording', async () => {
  const serial = new WebSerialManager();
  assert.equal(DEFAULT_DATA_BAUD_2944, 3125000);
  assert.equal(DEFAULT_CLI_BAUD, 115200);
  assert.equal(serial.dataBaudRate, 3125000);
  assert.equal(serial.cliBaudRate, 115200);

  // Mock CLI port write & sendCfg
  const sentLines = [];
  await serial.openCLIPort({
    open: async () => {},
    close: async () => {},
    writable: {
      getWriter: () => ({
        ready: Promise.resolve(),
        write: async u8 => {
          sentLines.push(new TextDecoder().decode(u8).trim());
        },
        releaseLock: () => {},
      }),
    },
  });
  assert.equal(serial.isCliConnected(), true);
  const progressEvents = [];
  const count = await serial.sendCfg(
    '% comment\n# another comment\nsensorStop\nflushCfg\n\nsensorStart\n',
    (cur, total, cmd) => progressEvents.push({ cur, total, cmd }),
    { lineDelayMs: 0 }
  );
  assert.equal(count, 3);
  assert.deepEqual(sentLines, ['sensorStop', 'flushCfg', 'sensorStart']);
  assert.equal(progressEvents.length, 3);

  // Feed mock binary stream, record .bin, and replay through ReplayEngine
  const mock = new AWR2944HighwayMock();
  const { bytes: f1 } = mock.stepPacket(0.05);
  const { bytes: f2 } = mock.stepPacket(0.05);
  const receivedSerialFrames = [];
  serial.on('frame', f => receivedSerialFrames.push(f));
  serial.startRecording();
  serial.feedDataChunk(f1.subarray(0, 25));
  serial.feedDataChunk(f1.subarray(25));
  serial.feedDataChunk(f2);
  assert.equal(receivedSerialFrames.length, 2);
  const capturedBin = serial.stopRecording();
  assert.ok(capturedBin instanceof Uint8Array);
  assert.equal(capturedBin.byteLength, f1.byteLength + f2.byteLength);
  await serial.disconnect();

  // Replay captured bytes
  const replay = new ReplayEngine();
  const replayed = [];
  replay.onFrame(f => replayed.push(f));
  const totalLoaded = replay.loadBuffer(capturedBin, 'highway_capture.bin');
  assert.equal(totalLoaded, 2);
  assert.equal(replay.frames.length, 2);
  replay.seek(1);
  assert.equal(replayed.length, 1);
  assert.equal(replayed[0].header.frameNumber, 2);
  replay.stop();
  assert.equal(replay.state, 'STOPPED');

  // WebSocketManager binary ingestion + recording
  const wsFrames = [];
  const ws = new WebSocketManager({ onFrame: f => wsFrames.push(f) });
  assert.equal(ws.getConnectionState(), WS_STATES.DISCONNECTED);
  ws.startRecording();
  ws.feedDataChunk(f1);
  assert.equal(wsFrames.length, 1);
  assert.equal(ws.stopRecording().byteLength, f1.byteLength);
});

console.log(`\nProtocol test summary: ${passed} passed, ${failed} failed.`);
process.exit(failed > 0 ? 1 : 0);
