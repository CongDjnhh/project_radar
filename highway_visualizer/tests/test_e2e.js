/**
 * test_e2e.js
 *
 * End-to-End binary pipeline verification for CT-Verse AWR2944P Highway Visualizer:
 *   AWR2944HighwayMock (raw binary UART bytes)
 *     -> PacketSyncBuffer (chunked stream re-assembly)
 *     -> TLVParser.parseFrame (40B header, platform 0x2944, 32B padding, TLV 1/2/3/6/7/9/10)
 *     -> HighwayTracker.processFrame (road transform, clustering, Kalman GNN tracking)
 *
 * Verifies persistent Track IDs, 4-lane population, accurate km/h speeds,
 * 2+2 Bidirectional <-> 4-Lane One-Way mode switching, overspeed alerts,
 * mixed vehicle classes, and .bin replay round-trip.
 *
 * Run: node highway_visualizer/tests/test_e2e.js
 */

import assert from 'node:assert/strict';
import { PacketSyncBuffer } from '../js/protocol/PacketSyncBuffer.js';
import { TLVParser, TLV_TYPES } from '../js/protocol/TLVParser.js';
import { AWR2944HighwayMock, AWR2944_PLATFORM } from '../js/protocol/AWR2944HighwayMock.js';
import { ReplayEngine } from '../js/ingestion/ReplayEngine.js';
import { HighwayGeometry } from '../js/tracking/HighwayGeometry.js';
import { HighwayTracker } from '../js/tracking/HighwayTracker.js';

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

function feedChunkedBinary(syncBuffer, bytes, chunkSizes = [17, 53, 128]) {
  const frames = [];
  let offset = 0;
  let chunkIdx = 0;
  while (offset < bytes.byteLength) {
    const size = chunkSizes[chunkIdx % chunkSizes.length];
    const end = Math.min(bytes.byteLength, offset + size);
    syncBuffer.push(bytes.subarray(offset, end));
    const extracted = syncBuffer.extractFrames();
    for (const pkt of extracted) {
      frames.push(TLVParser.parseFrame(pkt));
    }
    offset = end;
    chunkIdx++;
  }
  return frames;
}

function matchGroundTruthToTracks(groundTruth, trackedVehicles) {
  const matches = [];
  for (const gt of groundTruth) {
    let best = null;
    let bestDist = Infinity;
    for (const tv of trackedVehicles) {
      if (tv.laneId !== gt.laneId) continue;
      const d = Math.hypot(tv.x - gt.x, tv.y - gt.y);
      if (d < 5.5 && d < bestDist) {
        bestDist = d;
        best = tv;
      }
    }
    if (best) matches.push({ gt, track: best, dist: bestDist });
  }
  return matches;
}

console.log('Running AWR2944P Highway Visualizer E2E binary pipeline tests...');

await runTest('1. Full binary pipeline: Mock UART -> Sync -> TLVParser -> Tracker (4 lanes, persistent IDs, <5% speed err)', () => {
  const mock = new AWR2944HighwayMock({
    fps: 20,
    scenario: 'normal',
    highwayMode: 'bidirectional',
    includeProfiles: true,
    seed: 0x29441234,
  });
  const sync = new PacketSyncBuffer();
  const geometry = new HighwayGeometry({
    mode: 'bidirectional',
    laneWidth: 3.75,
    medianWidth: 1.5,
    radarMountHeight: 5.5,
    speedLimitKmh: 100,
  });
  const tracker = new HighwayTracker(geometry);

  // Inject noisy preamble bytes before frame 1 to prove sync robustness
  sync.push(new Uint8Array([0xaa, 0xbb, 0x02, 0x01, 0xff, 0x00, 0xde, 0xad]));

  const gtToTrackIdHistory = new Map();
  let lastResult = null;
  let lastGroundTruth = [];

  for (let f = 0; f < 40; f++) {
    const { bytes, groundTruth } = mock.stepPacket(0.05);
    assert.equal(bytes.byteLength % 32, 0, 'Packet length must be 32-byte aligned');

    const frames = feedChunkedBinary(sync, bytes);
    assert.equal(frames.length, 1, `Expected exactly 1 parsed frame at step ${f}`);

    const frame = frames[0];
    assert.equal(frame.header.platform, AWR2944_PLATFORM, 'Platform must equal 0x2944');
    assert.equal(frame.header.totalPacketLen, bytes.byteLength);
    assert.ok(frame.tlvCounts[TLV_TYPES.DETECTED_POINTS] === 1, 'TLV 1 missing');
    assert.ok(frame.tlvCounts[TLV_TYPES.DETECTED_POINTS_SIDE_INFO] === 1, 'TLV 7 missing');
    assert.ok(frame.tlvCounts[TLV_TYPES.RANGE_PROFILE] === 1, 'TLV 2 missing');
    assert.ok(frame.tlvCounts[TLV_TYPES.NOISE_PROFILE] === 1, 'TLV 3 missing');
    assert.ok(frame.tlvCounts[TLV_TYPES.STATS] === 1, 'TLV 6 missing');
    assert.ok(frame.tlvCounts[TLV_TYPES.TEMPERATURE_STATS] === 1, 'TLV 9 missing');
    assert.ok(frame.points.every((p) => p.snr_db !== null && p.noise_db !== null), 'TLV 7 side info must merge into points');

    const out = tracker.processFrame(frame, 0.05);
    lastResult = out;
    lastGroundTruth = groundTruth;

    // Verify static clutter points are preserved in classifiedPoints with isMoving === false
    const staticPts = out.classifiedPoints.filter((p) => !p.isMoving);
    assert.ok(staticPts.length >= 4, 'Expected static clutter points retained in classifiedPoints');
    assert.ok(
      out.classifiedPoints.every((p) => Number.isFinite(p.z) && p.z >= -0.5),
      'classifiedPoints should be transformed to road frame (z >= 0)'
    );

    if (f >= 10) {
      const matches = matchGroundTruthToTracks(groundTruth, out.vehicles);
      for (const { gt, track } of matches) {
        if (!track.isCoasted) {
          if (!gtToTrackIdHistory.has(gt.id)) {
            gtToTrackIdHistory.set(gt.id, new Set());
          }
          gtToTrackIdHistory.get(gt.id).add(track.trackId);
        }
      }
    }
  }

  assert.ok(lastResult !== null);
  assert.ok(lastResult.vehicles.length >= 4, `Expected >= 4 active vehicles, got ${lastResult.vehicles.length}`);

  // All 4 lanes must be populated with correct bidirectional directions
  for (let laneId = 1; laneId <= 4; laneId++) {
    const ls = lastResult.laneStats.find((l) => l.laneId === laneId);
    assert.ok(ls && ls.count >= 1, `Lane L${laneId} must have at least 1 vehicle`);
    const expectedDir = laneId <= 2 ? 'approaching' : 'receding';
    assert.equal(ls.direction, expectedDir, `Lane L${laneId} direction mismatch`);
  }

  // Persistent Track IDs without churn for every matched vehicle
  assert.ok(gtToTrackIdHistory.size >= 6, 'Expected persistent ID mappings for multiple vehicles');
  for (const [gtId, trackIds] of gtToTrackIdHistory.entries()) {
    assert.equal(trackIds.size, 1, `Ground truth vehicle ${gtId} churned track IDs: ${[...trackIds]}`);
  }

  // Speed km/h accuracy (< 5% relative error across matched active vehicles)
  const finalMatches = matchGroundTruthToTracks(lastGroundTruth, lastResult.vehicles);
  assert.ok(finalMatches.length >= 6, `Expected >= 6 matched vehicles, got ${finalMatches.length}`);
  for (const { gt, track } of finalMatches) {
    const relErr = Math.abs(track.speedKmh - gt.speedKmh) / Math.max(1, gt.speedKmh);
    assert.ok(
      relErr < 0.05,
      `Speed error too high for track #${track.trackId}: got ${track.speedKmh.toFixed(2)} km/h vs ${gt.speedKmh.toFixed(2)} km/h (${(relErr * 100).toFixed(2)}%)`
    );
    const expectedDir = gt.laneId <= 2 ? 'approaching' : 'receding';
    assert.equal(track.direction, expectedDir);
  }
});

await runTest('2. Dynamic 2+2 Bidirectional <-> 4-Lane One-Way mode switching (approaching & receding)', () => {
  const mock = new AWR2944HighwayMock({ fps: 20, scenario: 'normal', highwayMode: 'bidirectional' });
  const sync = new PacketSyncBuffer();
  const geometry = new HighwayGeometry({ mode: 'bidirectional', laneWidth: 3.75, medianWidth: 1.5 });
  const tracker = new HighwayTracker(geometry);

  // Warm up in 2+2 bidirectional
  let out = null;
  for (let f = 0; f < 15; f++) {
    const { bytes } = mock.stepPacket(0.05);
    const [frame] = feedChunkedBinary(sync, bytes);
    out = tracker.processFrame(frame, 0.05);
  }
  assert.equal(geometry.getEffectiveMedianWidth(), 1.5);
  assert.equal(out.laneStats[0].direction, 'approaching');
  assert.equal(out.laneStats[3].direction, 'receding');

  // Switch to 4-lane one-way approaching (reproducing app.js _applyGeometryConfig)
  const oneWayApproaching = { mode: 'oneway', oneWayDirection: 'approaching', medianWidth: 0 };
  geometry.updateConfig(oneWayApproaching);
  tracker.updateConfig(oneWayApproaching);
  mock.setHighwayConfig({ ...oneWayApproaching, highwayMode: 'oneway' });

  for (let f = 0; f < 20; f++) {
    const { bytes } = mock.stepPacket(0.05);
    const [frame] = feedChunkedBinary(sync, bytes);
    out = tracker.processFrame(frame, 0.05);
  }
  assert.equal(geometry.getEffectiveMedianWidth(), 0);
  for (let laneId = 1; laneId <= 4; laneId++) {
    const ls = out.laneStats.find((l) => l.laneId === laneId);
    assert.ok(ls.count >= 1, `One-way approaching L${laneId} empty`);
    assert.equal(ls.direction, 'approaching');
  }
  assert.ok(
    out.vehicles.every((v) => v.direction === 'approaching' && v.vy < 0),
    'All vehicles in one-way approaching must have vy < 0'
  );

  // Switch to 4-lane one-way receding
  const oneWayReceding = { mode: 'oneway', oneWayDirection: 'receding', medianWidth: 0 };
  geometry.updateConfig(oneWayReceding);
  tracker.updateConfig(oneWayReceding);
  mock.setHighwayConfig({ ...oneWayReceding, highwayMode: 'oneway' });

  for (let f = 0; f < 20; f++) {
    const { bytes } = mock.stepPacket(0.05);
    const [frame] = feedChunkedBinary(sync, bytes);
    out = tracker.processFrame(frame, 0.05);
  }
  for (let laneId = 1; laneId <= 4; laneId++) {
    const ls = out.laneStats.find((l) => l.laneId === laneId);
    assert.ok(ls.count >= 1, `One-way receding L${laneId} empty`);
    assert.equal(ls.direction, 'receding');
  }
  assert.ok(
    out.vehicles.every((v) => v.direction === 'receding' && v.vy > 0),
    'All vehicles in one-way receding must have vy > 0'
  );

  // Switch back to 2+2 bidirectional
  const bidir = { mode: 'bidirectional', medianWidth: 1.5 };
  geometry.updateConfig(bidir);
  tracker.updateConfig(bidir);
  mock.setHighwayConfig({ ...bidir, highwayMode: 'bidirectional' });

  for (let f = 0; f < 20; f++) {
    const { bytes } = mock.stepPacket(0.05);
    const [frame] = feedChunkedBinary(sync, bytes);
    out = tracker.processFrame(frame, 0.05);
  }
  assert.equal(geometry.getEffectiveMedianWidth(), 1.5);
  assert.equal(out.laneStats[0].direction, 'approaching');
  assert.equal(out.laneStats[1].direction, 'approaching');
  assert.equal(out.laneStats[2].direction, 'receding');
  assert.equal(out.laneStats[3].direction, 'receding');
  assert.ok(out.laneStats.every((l) => l.count >= 1), 'All 4 lanes must repopulate after returning to 2+2');
});

await runTest('3. Overspeed alert pipeline & dynamic speedLimitKmh threshold updates', () => {
  const mock = new AWR2944HighwayMock({
    fps: 20,
    scenario: 'overspeed',
    highwayMode: 'bidirectional',
    speedLimitKmh: 100,
  });
  const sync = new PacketSyncBuffer();
  const geometry = new HighwayGeometry({ mode: 'bidirectional', speedLimitKmh: 100 });
  const tracker = new HighwayTracker(geometry);

  let out = null;
  let lastFrame = null;
  for (let f = 0; f < 25; f++) {
    const { bytes } = mock.stepPacket(0.05);
    const [frame] = feedChunkedBinary(sync, bytes);
    lastFrame = frame;
    out = tracker.processFrame(frame, 0.05);
  }

  assert.ok(out.summary.overspeedCount >= 1, 'Overspeed scenario must trigger overspeedCount >= 1');
  const flagged = out.vehicles.filter((v) => v.isOverspeed);
  assert.equal(flagged.length, out.summary.overspeedCount);
  assert.ok(flagged.every((v) => v.speedKmh > 100), 'Flagged vehicles must exceed 100 km/h');

  const laneAlertSum = out.laneStats.reduce((acc, ls) => acc + ls.overspeedCount, 0);
  assert.equal(laneAlertSum, out.summary.overspeedCount, 'Lane overspeed totals must match summary');

  // Raise limit to 200 km/h -> 0 alerts
  tracker.updateConfig({ speedLimitKmh: 200 });
  const { bytes: b2 } = mock.stepPacket(0.05);
  const [f2] = feedChunkedBinary(sync, b2);
  const outHighLimit = tracker.processFrame(f2, 0.05);
  assert.equal(outHighLimit.summary.overspeedCount, 0, 'Raising speedLimitKmh to 200 should clear alerts');

  // Lower limit to 60 km/h -> almost all vehicles exceed limit
  tracker.updateConfig({ speedLimitKmh: 60 });
  const outLowLimit = tracker.processFrame(lastFrame, 0.05);
  assert.ok(outLowLimit.summary.overspeedCount >= 4, 'Lowering speedLimitKmh to 60 should flag highway traffic');
});

await runTest('4. Mixed vehicle classes & rush_hour density with pitched gantry geometry', () => {
  const mock = new AWR2944HighwayMock({
    fps: 20,
    scenario: 'mixed_vehicles',
    highwayMode: 'bidirectional',
    radarMountHeight: 6.0,
    radarPitchDeg: 6.0,
  });
  const sync = new PacketSyncBuffer();
  const geometry = new HighwayGeometry({
    mode: 'bidirectional',
    radarMountHeight: 6.0,
    radarPitchDeg: 6.0,
  });
  const tracker = new HighwayTracker(geometry);

  let out = null;
  for (let f = 0; f < 25; f++) {
    const { bytes } = mock.stepPacket(0.05);
    const [frame] = feedChunkedBinary(sync, bytes);
    out = tracker.processFrame(frame, 0.05);
  }

  const classes = new Set(out.vehicles.map((v) => v.vehicleClass));
  assert.ok(classes.has('truck'), `Expected truck class detected, saw: ${[...classes]}`);
  assert.ok(classes.has('motorcycle'), `Expected motorcycle class detected, saw: ${[...classes]}`);
  assert.ok(classes.has('sedan') || classes.has('suv'), `Expected passenger car class detected, saw: ${[...classes]}`);

  // Switch to rush_hour and verify high density
  mock.setScenario('rush_hour');
  tracker.reset();
  for (let f = 0; f < 25; f++) {
    const { bytes } = mock.stepPacket(0.05);
    const [frame] = feedChunkedBinary(sync, bytes);
    out = tracker.processFrame(frame, 0.05);
  }
  assert.ok(out.vehicles.length >= 10, `Expected >= 10 vehicles in rush_hour, got ${out.vehicles.length}`);
  assert.ok(out.laneStats.every((l) => l.count >= 2), 'Rush hour should populate >= 2 vehicles per lane');
});

await runTest('5. Forward-compatible HECR TLV 10 hardwareTracks & ReplayEngine .bin round-trip', async () => {
  const mock = new AWR2944HighwayMock({
    fps: 20,
    scenario: 'normal',
    highwayMode: 'bidirectional',
    includeHardwareTrackerTlv: true,
  });
  const sync = new PacketSyncBuffer();
  const geometry = new HighwayGeometry({ mode: 'bidirectional' });
  const tracker = new HighwayTracker(geometry);

  const recordedChunks = [];
  let hwOut = null;

  for (let f = 0; f < 10; f++) {
    const { bytes } = mock.stepPacket(0.05);
    recordedChunks.push(bytes);
    const [frame] = feedChunkedBinary(sync, bytes);
    assert.ok(frame.hardwareTracks.length >= 4, 'TLV 10 hardwareTracks must decode cleanly');
    hwOut = tracker.processFrame(frame, 0.05);
  }

  assert.ok(hwOut.vehicles.length >= 4);
  assert.ok(hwOut.vehicles.every((v) => v.source === 'hardware_tlv'), 'Expected source hardware_tlv');
  assert.ok(hwOut.laneStats.every((l) => l.count >= 1), 'All 4 lanes populated via TLV 10');

  // Concatenate captured .bin packets and replay through ReplayEngine -> HighwayTracker
  const totalBytes = recordedChunks.reduce((acc, c) => acc + c.byteLength, 0);
  const binBuffer = new Uint8Array(totalBytes);
  let off = 0;
  for (const chunk of recordedChunks) {
    binBuffer.set(chunk, off);
    off += chunk.byteLength;
  }

  const replay = new ReplayEngine();
  const loadedCount = replay.loadBuffer(binBuffer.buffer, 'e2e_capture.bin');
  assert.equal(loadedCount, 10, 'ReplayEngine must recover all 10 binary frames');

  const replayTracker = new HighwayTracker(new HighwayGeometry({ mode: 'bidirectional' }));
  let replayedLast = null;
  replay.onFrame((frame) => {
    replayedLast = replayTracker.processFrame(frame, 0.05);
  });
  for (let i = 0; i < loadedCount; i++) {
    replay.seek(i);
  }
  assert.ok(replayedLast !== null);
  assert.equal(replayedLast.vehicles.length, hwOut.vehicles.length);
  assert.equal(replayedLast.frameNumber, hwOut.frameNumber);
});

console.log(`\nE2E test summary: ${passed} passed, ${failed} failed.`);
if (failed > 0) process.exit(1);
