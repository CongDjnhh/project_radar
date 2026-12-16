import assert from 'node:assert/strict';
import { HighwayGeometry } from '../js/tracking/HighwayGeometry.js';
import { HighwayTracker } from '../js/tracking/HighwayTracker.js';

let passed = 0;
function test(name, fn) {
  try {
    fn();
    passed++;
    console.log(`  PASS: ${name}`);
  } catch (err) {
    console.error(`  FAIL: ${name}`);
    console.error(err);
    process.exitCode = 1;
  }
}

/**
 * Deterministic LCG pseudo-random helper for reproducible radar scatter tests.
 */
function createRng(seed = 42) {
  let s = seed >>> 0;
  return () => {
    s = (s * 1664525 + 1013904223) >>> 0;
    return s / 0x100000000;
  };
}

/**
 * Synthesize realistic sensor-frame TLV 1 points for a road-frame vehicle.
 */
function synthesizeVehiclePoints(geometry, veh, rng, jitter = true) {
  const { x, y, z, vx = 0, vy, width, length, height, snrDb = 30, numPoints = 6 } = veh;
  const pts = [];

  for (let i = 0; i < numPoints; i++) {
    // Spread points longitudinally from -length/2 to +length/2 so long vehicles retain true span
    const fracY = numPoints > 1 ? i / (numPoints - 1) - 0.5 : 0;
    const ox = (rng() - 0.5) * width * 0.85;
    const oy = fracY * length + (jitter ? (rng() - 0.5) * 0.25 : 0);
    const oz = (rng() - 0.5) * height * 0.6;

    const pxRoad = x + ox;
    const pyRoad = y + oy;
    const pzRoad = Math.max(0.15, z + oz);

    const sensorPt = geometry.roadToRadar(pxRoad, pyRoad, pzRoad);
    const range = Math.hypot(sensorPt.x, sensorPt.y, sensorPt.z);

    // Rotate road velocity (vx, vy, 0) into sensor frame for exact Doppler projection
    const pitchRad = (geometry.getConfig().radarPitchDeg * Math.PI) / 180.0;
    const vxSensor = vx;
    const vySensor = vy * Math.cos(pitchRad);
    const vzSensor = vy * Math.sin(pitchRad);

    const exactVr =
      range > 1e-4
        ? (sensorPt.x * vxSensor + sensorPt.y * vySensor + sensorPt.z * vzSensor) / range
        : vySensor;
    const noisyVr = exactVr + (jitter ? (rng() - 0.5) * 0.25 : 0);

    pts.push({
      x: sensorPt.x,
      y: sensorPt.y,
      z: sensorPt.z,
      velocity: noisyVr,
      snr_db: snrDb + (jitter ? (rng() - 0.5) * 2.0 : 0),
      noise_db: 10.0,
      range,
    });
  }
  return pts;
}

console.log('Running HighwayGeometry & HighwayTracker unit tests...');

// 1. Lane mapping in bidirectional (2+2) and oneway (4 lanes)
test('HighwayGeometry bidirectional (2+2) and oneway (4-lane) lane mapping', () => {
  const geom = new HighwayGeometry();
  const cfg = geom.getConfig();
  assert.equal(cfg.mode, 'bidirectional');
  assert.equal(cfg.laneWidth, 3.75);
  assert.equal(cfg.medianWidth, 1.5);
  assert.equal(cfg.radarMountHeight, 5.5);

  const biLanes = geom.getLanes();
  assert.equal(biLanes.length, 4);
  assert.deepEqual(
    biLanes.map((l) => [l.laneId, l.label, l.minX, l.centerX, l.maxX, l.direction]),
    [
      [1, 'L1', -8.25, -6.375, -4.5, 'approaching'],
      [2, 'L2', -4.5, -2.625, -0.75, 'approaching'],
      [3, 'L3', 0.75, 2.625, 4.5, 'receding'],
      [4, 'L4', 4.5, 6.375, 8.25, 'receding'],
    ]
  );

  // Median gap at x = 0 should not map to any lane
  const medianPt = geom.radarToRoad(0, 50, -4.8);
  assert.equal(medianPt.laneId, null);
  assert.equal(medianPt.inRoad, false);
  assert.ok(Math.abs(medianPt.z - 0.7) < 1e-6);

  // Each lane center maps properly
  assert.deepEqual(geom.radarToRoad(-6.375, 40, -4.7).laneId, 1);
  assert.deepEqual(geom.radarToRoad(-2.625, 40, -4.7).laneId, 2);
  assert.deepEqual(geom.radarToRoad(2.625, 40, -4.7).laneId, 3);
  assert.deepEqual(geom.radarToRoad(6.375, 40, -4.7).laneId, 4);
  assert.equal(geom.radarToRoad(-6.375, 40, -4.7).inRoad, true);

  // Out of Y bounds or outside lateral road width
  assert.equal(geom.radarToRoad(-6.375, 4.5, -4.7).inRoad, false);
  assert.equal(geom.radarToRoad(-6.375, 165, -4.7).inRoad, false);
  assert.equal(geom.radarToRoad(9.0, 50, -4.7).laneId, null);
  assert.equal(geom.radarToRoad(9.0, 50, -4.7).inRoad, false);

  // Switch to oneway mode: contiguous lanes centered at 0, zero median
  geom.updateConfig({ mode: 'oneway', oneWayDirection: 'receding' });
  const oneWayLanes = geom.getLanes();
  assert.deepEqual(
    oneWayLanes.map((l) => [l.laneId, l.minX, l.centerX, l.maxX, l.direction]),
    [
      [1, -7.5, -5.625, -3.75, 'receding'],
      [2, -3.75, -1.875, 0, 'receding'],
      [3, 0, 1.875, 3.75, 'receding'],
      [4, 3.75, 5.625, 7.5, 'receding'],
    ]
  );
  // x = 0 now belongs to contiguous road (Lane 3)
  const centerOneWay = geom.radarToRoad(0, 50, -4.7);
  assert.equal(centerOneWay.laneId, 3);
  assert.equal(centerOneWay.inRoad, true);

  // Switch back to bidirectional restores 2+2 median
  geom.updateConfig({ mode: 'bidirectional' });
  assert.equal(geom.radarToRoad(0, 50, -4.7).laneId, null);
});

// 2. Pitch transform & radialToRoadSpeed safety + cosine accuracy
test('HighwayGeometry pitch transform and radialToRoadSpeed cosine compensation', () => {
  const geom = new HighwayGeometry({ radarMountHeight: 5.5, radarMountX: 0.5, radarPitchDeg: 10.0 });
  const sensor = geom.roadToRadar(-2.0, 45.0, 0.8);
  const roundTrip = geom.radarToRoad(sensor.x, sensor.y, sensor.z);
  assert.ok(Math.abs(roundTrip.x - -2.0) < 1e-6);
  assert.ok(Math.abs(roundTrip.y - 45.0) < 1e-6);
  assert.ok(Math.abs(roundTrip.z - 0.8) < 1e-6);

  // Cosine compensation check with pitch = 10 deg
  const pitchRad = (10.0 * Math.PI) / 180.0;
  const trueVy = -28.0; // m/s
  const range = Math.hypot(sensor.x, sensor.y, sensor.z);
  const vr = (sensor.y * (trueVy * Math.cos(pitchRad)) + sensor.z * (trueVy * Math.sin(pitchRad))) / range;
  const recoveredVy = geom.radialToRoadSpeed(vr, sensor.x, sensor.y, sensor.z);
  assert.ok(Math.abs(recoveredVy - trueVy) < 1e-5, `expected ${trueVy}, got ${recoveredVy}`);

  // Division-by-zero clamp at boresight perpendicular (y=0, z=0) & origin (0,0,0)
  const perpSpeed = geom.radialToRoadSpeed(5.0, 4.0, 0.0, 0.0);
  assert.ok(Number.isFinite(perpSpeed) && Math.abs(perpSpeed) <= 20.0);
  const zeroRangeSpeed = geom.radialToRoadSpeed(-10.0, 0, 0, 0);
  assert.ok(Number.isFinite(zeroRangeSpeed));
});

// 3. Multi-frame tracking stability (4 vehicles across 4 lanes over 60 frames)
test('Multi-frame tracking stability: 4 vehicles across 4 lanes for 60 frames without swaps or churn', () => {
  const geom = new HighwayGeometry({ speedLimitKmh: 100 });
  const tracker = new HighwayTracker(geom);
  const rng = createRng(101);
  const dt = 0.05;

  const simVehicles = [
    { laneId: 1, x: -6.375, y: 145, z: 0.75, vy: -24.0, width: 1.8, length: 4.3, height: 1.45, snrDb: 31 },
    { laneId: 2, x: -2.625, y: 150, z: 0.85, vy: -31.5, width: 1.9, length: 4.6, height: 1.65, snrDb: 33 },
    { laneId: 3, x: 2.625, y: 15, z: 0.75, vy: 20.0, width: 1.8, length: 4.4, height: 1.5, snrDb: 30 },
    { laneId: 4, x: 6.375, y: 20, z: 1.4, vy: 25.0, width: 2.4, length: 10.5, height: 3.1, snrDb: 39, numPoints: 8 },
  ];

  let initialIdsByLane = null;

  for (let f = 1; f <= 60; f++) {
    const points = [];
    for (const v of simVehicles) {
      v.y += v.vy * dt;
      points.push(...synthesizeVehiclePoints(geom, v, rng, true));
    }

    const res = tracker.processFrame({ header: { frameNumber: f }, timestamp: f * 50, points }, dt);

    // Points in classifiedPoints must be in road frame (z >= 0)
    assert.equal(res.classifiedPoints.length, points.length);
    for (const cp of res.classifiedPoints) {
      assert.ok(cp.z > 0, `expected road-frame z > 0, got ${cp.z}`);
    }

    if (f >= 2) {
      assert.equal(res.vehicles.length, 4, `frame ${f} expected 4 vehicles, got ${res.vehicles.length}`);
      assert.equal(res.summary.activeCount, 4);
      assert.equal(res.summary.totalUniqueTracked, 4);

      const idsByLane = {};
      for (const veh of res.vehicles) {
        idsByLane[veh.laneId] = veh.trackId;
        assert.ok(veh.trail.length >= Math.min(f, 25) && veh.trail.length <= 25);
        assert.equal(veh.isCoasted, false);
        assert.equal(veh.source, 'point_cloud');
      }

      assert.deepEqual(Object.keys(idsByLane).map(Number).sort(), [1, 2, 3, 4]);
      if (!initialIdsByLane) {
        initialIdsByLane = idsByLane;
      } else {
        assert.deepEqual(idsByLane, initialIdsByLane, `track IDs changed or swapped on frame ${f}`);
      }

      // Lane 2 at 31.5 m/s = 113.4 km/h > 100 km/h overspeed
      const l2Veh = res.vehicles.find((v) => v.laneId === 2);
      assert.equal(l2Veh.isOverspeed, true);
      assert.equal(res.summary.overspeedCount, 1);
      assert.equal(res.laneStats[1].overspeedCount, 1);
      assert.equal(res.laneStats[0].direction, 'approaching');
      assert.equal(res.laneStats[2].direction, 'receding');
    }
  }
});

// 4. Truck longitudinal clustering vs adjacent-lane separation + classification
test('Truck 12m longitudinal cohesion vs side-by-side adjacent-lane separation & classification', () => {
  const geom = new HighwayGeometry();
  const tracker = new HighwayTracker(geom);
  const rng = createRng(202);
  const dt = 0.05;

  // L1 & L2 sedans side-by-side at identical Y=45m, identical speed -25m/s, only 0.8m apart across lane divider -4.5m!
  // L3 motorcycle (small footprint, low SNR), L4 12m truck (long longitudinal span), plus L3 SUV at y=110m
  const targets = [
    { laneId: 1, x: -4.9, y: 45.0, z: 0.7, vy: -25.0, width: 0.7, length: 3.8, height: 1.4, snrDb: 30, numPoints: 5 },
    { laneId: 2, x: -4.1, y: 45.0, z: 0.7, vy: -25.0, width: 0.7, length: 3.8, height: 1.4, snrDb: 30, numPoints: 5 },
    { laneId: 3, x: 2.625, y: 35.0, z: 0.6, vy: 22.0, width: 0.7, length: 2.0, height: 1.15, snrDb: 17, numPoints: 4 },
    { laneId: 3, x: 2.625, y: 110.0, z: 0.9, vy: 24.0, width: 2.0, length: 4.9, height: 1.8, snrDb: 33, numPoints: 8 },
    { laneId: 4, x: 6.375, y: 60.0, z: 1.5, vy: 21.0, width: 2.4, length: 12.0, height: 3.2, snrDb: 40, numPoints: 6 },
  ];

  let lastRes;
  for (let f = 1; f <= 5; f++) {
    const points = [];
    for (const t of targets) {
      t.y += t.vy * dt;
      points.push(...synthesizeVehiclePoints(geom, t, rng, false));
    }
    lastRes = tracker.processFrame({ header: { frameNumber: f }, points }, dt);
  }

  assert.equal(lastRes.vehicles.length, 5, `expected 5 distinct vehicles, got ${lastRes.vehicles.length}`);

  const v1 = lastRes.vehicles.find((v) => v.laneId === 1);
  const v2 = lastRes.vehicles.find((v) => v.laneId === 2);
  const v3Moto = lastRes.vehicles.find((v) => v.laneId === 3 && v.y < 60);
  const v3Suv = lastRes.vehicles.find((v) => v.laneId === 3 && v.y > 90);
  const v4 = lastRes.vehicles.find((v) => v.laneId === 4);

  assert.ok(v1 && v2 && v1.trackId !== v2.trackId, 'adjacent-lane vehicles must not merge');
  assert.equal(v1.vehicleClass, 'sedan');
  assert.equal(v2.vehicleClass, 'sedan');
  assert.equal(v3Moto.vehicleClass, 'motorcycle');
  assert.equal(v3Suv.vehicleClass, 'suv');
  assert.equal(v4.vehicleClass, 'truck');
  assert.ok(v4.length >= 8.5, `expected truck length >= 8.5m, got ${v4.length}`);
});

// 5. Coasting through 2 dropped frames and expiry after maxCoastFrames
test('Coasting through 2 dropped frames preserves trackId and deletes after maxCoastFrames', () => {
  const geom = new HighwayGeometry();
  const tracker = new HighwayTracker(geom, { maxCoastFrames: 4 });
  const rng = createRng(303);
  const dt = 0.05;
  const car = { x: -2.625, y: 90.0, z: 0.75, vy: -26.0, width: 1.8, length: 4.3, height: 1.45, snrDb: 31, numPoints: 6 };

  let trackId = null;

  // Frames 1..8 normal detections
  for (let f = 1; f <= 8; f++) {
    car.y += car.vy * dt;
    const pts = synthesizeVehiclePoints(geom, car, rng, false);
    const res = tracker.processFrame({ header: { frameNumber: f }, points: pts }, dt);
    if (f >= 2) {
      assert.equal(res.vehicles.length, 1);
      trackId = res.vehicles[0].trackId;
      assert.equal(res.vehicles[0].isCoasted, false);
    }
  }

  // Frames 9 & 10: dropped detections (0 points) -> coasting
  for (let f = 9; f <= 10; f++) {
    car.y += car.vy * dt;
    const res = tracker.processFrame({ header: { frameNumber: f }, points: [] }, dt);
    assert.equal(res.vehicles.length, 1);
    assert.equal(res.vehicles[0].trackId, trackId);
    assert.equal(res.vehicles[0].isCoasted, true);
    assert.ok(Math.abs(res.vehicles[0].y - car.y) < 0.5);
  }

  // Frame 11: detections resume -> same trackId recovers without churn
  car.y += car.vy * dt;
  const resumed = tracker.processFrame(
    { header: { frameNumber: 11 }, points: synthesizeVehiclePoints(geom, car, rng, false) },
    dt
  );
  assert.equal(resumed.vehicles.length, 1);
  assert.equal(resumed.vehicles[0].trackId, trackId);
  assert.equal(resumed.vehicles[0].isCoasted, false);
  assert.equal(resumed.summary.totalUniqueTracked, 1);

  // Drop for maxCoastFrames + 1 = 5 frames -> track deleted
  for (let d = 1; d <= 4; d++) {
    const r = tracker.processFrame({ header: { frameNumber: 11 + d }, points: [] }, dt);
    assert.equal(r.vehicles.length, 1);
    assert.equal(r.vehicles[0].isCoasted, true);
  }
  const deletedRes = tracker.processFrame({ header: { frameNumber: 16 }, points: [] }, dt);
  assert.equal(deletedRes.vehicles.length, 0);
  assert.equal(deletedRes.summary.activeCount, 0);
});

// 6. Speed km/h accuracy (< 5% error) at close & far range
test('Speed km/h estimation accuracy within < 5% error on steady velocities', () => {
  const geom = new HighwayGeometry({ radarMountHeight: 5.5 });
  const tracker = new HighwayTracker(geom);
  const rng = createRng(404);
  const dt = 0.05;

  // Test close-range high elevation angle (y = 14m -> 28m) and far range (y = 110m -> 95m)
  const testCases = [
    { laneId: 1, x: -6.375, y: 14.0, z: 0.75, vy: 20.0, width: 1.8, length: 4.3, height: 1.45, snrDb: 31 }, // 72 km/h receding
    { laneId: 3, x: 2.625, y: 110.0, z: 0.75, vy: -33.3333, width: 1.85, length: 4.5, height: 1.5, snrDb: 32 }, // 120 km/h approaching
  ];

  let res;
  for (let f = 1; f <= 12; f++) {
    const pts = [];
    for (const tc of testCases) {
      tc.y += tc.vy * dt;
      pts.push(...synthesizeVehiclePoints(geom, tc, rng, true));
    }
    res = tracker.processFrame({ header: { frameNumber: f }, points: pts }, dt);
  }

  assert.equal(res.vehicles.length, 2);
  for (const tc of testCases) {
    const veh = res.vehicles.find((v) => v.laneId === tc.laneId);
    const expectedKmh = Math.abs(tc.vy) * 3.6;
    const relErr = Math.abs(veh.speedKmh - expectedKmh) / expectedKmh;
    assert.ok(
      relErr < 0.05,
      `Lane ${tc.laneId}: expected ${expectedKmh.toFixed(2)} km/h, got ${veh.speedKmh.toFixed(2)} km/h (err ${(relErr * 100).toFixed(2)}%)`
    );
  }
});

// 7. Static clutter & out-of-road rejection
test('Static clutter and out-of-road points excluded from tracking but retained in classifiedPoints', () => {
  const geom = new HighwayGeometry();
  const tracker = new HighwayTracker(geom, { minMovingSpeedMs: 1.5 });
  const rng = createRng(505);
  const dt = 0.05;

  const movingCar = { x: 2.625, y: 40.0, z: 0.75, vy: 22.0, width: 1.8, length: 4.2, height: 1.45, snrDb: 30, numPoints: 5 };

  let lastRes;
  for (let f = 1; f <= 6; f++) {
    movingCar.y += movingCar.vy * dt;
    const pts = synthesizeVehiclePoints(geom, movingCar, rng, false);

    // Inject static guardrail/sign clutter (|vr| < 1.0 m/s) inside lanes & median
    for (let c = 0; c < 15; c++) {
      const cx = -7.0 + c * 1.0;
      const cy = 20.0 + c * 6.0;
      pts.push({
        x: cx,
        y: cy,
        z: -4.5,
        velocity: (rng() - 0.5) * 1.2, // < 1.5 m/s threshold
        snr_db: 35,
        noise_db: 10,
      });
    }

    // Inject moving target outside road lateral bounds (e.g. frontage road at x = 14m)
    pts.push({ x: 14.0, y: 50.0, z: -4.5, velocity: -22.0, snr_db: 30, noise_db: 10 });
    pts.push({ x: 14.2, y: 51.0, z: -4.5, velocity: -22.0, snr_db: 30, noise_db: 10 });

    lastRes = tracker.processFrame({ header: { frameNumber: f }, points: pts }, dt);
  }

  assert.equal(lastRes.vehicles.length, 1);
  assert.equal(lastRes.vehicles[0].laneId, 3);
  assert.equal(lastRes.classifiedPoints.length, 5 + 15 + 2);

  const clutterCount = lastRes.classifiedPoints.filter((p) => !p.isMoving).length;
  assert.equal(clutterCount, 17); // 15 static + 2 out-of-road
  const assignedMoving = lastRes.classifiedPoints.filter((p) => p.clusterTrackId !== null).length;
  assert.equal(assignedMoving, 5);
});

// 8. Hardware tracks (HECR TLV 10 / 1010) ingestion & config forwarding + reset
test('Hardware tracks TLV 10/1010 ingestion, config forwarding, and reset', () => {
  const geom = new HighwayGeometry({ speedLimitKmh: 100 });
  const tracker = new HighwayTracker(geom);

  // Simulate 5 frames of hardwareTracks (sensor-frame x, y, z, vx, vy)
  let res;
  for (let f = 1; f <= 5; f++) {
    const dy = (f - 1) * 0.05 * 30.0;
    const hwTracks = [
      { trackId: 101, x: -6.375, y: 120.0 - dy, z: -4.75, vx: 0, vy: -30.0, vz: 0, state: 2 }, // 108 km/h overspeed
      { trackId: 102, x: 2.625, y: 30.0 + dy * 0.7, z: -4.75, vx: 0, vy: 21.0, vz: 0, state: 2 }, // 75.6 km/h
    ];
    const pts = [
      { x: -6.375, y: 120.0 - dy, z: -4.75, velocity: -29.8, snr_db: 32 },
      { x: 2.625, y: 30.0 + dy * 0.7, z: -4.75, velocity: 20.6, snr_db: 29 },
    ];
    res = tracker.processFrame({ header: { frameNumber: f }, points: pts, hardwareTracks: hwTracks }, 0.05);
  }

  assert.equal(res.vehicles.length, 2);
  const v101 = res.vehicles.find((v) => v.trackId === 101);
  const v102 = res.vehicles.find((v) => v.trackId === 102);
  assert.ok(v101 && v102);
  assert.equal(v101.source, 'hardware_tlv');
  assert.equal(v101.laneId, 1);
  assert.equal(v101.direction, 'approaching');
  assert.ok(Math.abs(v101.speedKmh - 108.0) < 0.2);
  assert.equal(v101.isOverspeed, true);
  assert.equal(v101.ageFrames, 5);
  assert.equal(v101.trail.length, 5);

  assert.equal(v102.source, 'hardware_tlv');
  assert.equal(v102.laneId, 3);
  assert.equal(v102.direction, 'receding');
  assert.equal(v102.isOverspeed, false);

  // Update speed limit & mode via tracker.updateConfig -> propagates to geometry
  tracker.updateConfig({ mode: 'oneway', oneWayDirection: 'approaching', speedLimitKmh: 70 });
  assert.equal(geom.getConfig().mode, 'oneway');
  assert.equal(geom.getConfig().speedLimitKmh, 70);

  const resAfterCfg = tracker.processFrame({
    header: { frameNumber: 6 },
    hardwareTracks: [{ trackId: 102, x: 1.875, y: 40.0, z: -4.75, vx: 0, vy: 21.0, vz: 0 }],
  });
  assert.equal(resAfterCfg.vehicles[0].isOverspeed, true);
  assert.equal(resAfterCfg.laneStats[2].direction, 'approaching');

  // Reset clears track state and counters
  tracker.reset();
  const emptyRes = tracker.processFrame({ header: { frameNumber: 1 }, points: [] });
  assert.equal(emptyRes.vehicles.length, 0);
  assert.equal(emptyRes.summary.totalUniqueTracked, 0);
});

// 9. Adjacent-lane overtake + same-lane convoy separation
test('Adjacent-lane overtake and same-lane convoy separation keep stable distinct trackIds', () => {
  const geom = new HighwayGeometry();
  const tracker = new HighwayTracker(geom);
  const rng = createRng(606);
  const dt = 0.05;

  const vehicles = [
    // Fast sedan in L4 overtaking slower truck in L3 around y ~ 60m
    { tag: 'l3_truck', x: 2.625, y: 45.0, z: 1.4, vy: 18.0, width: 2.4, length: 10.5, height: 3.0, snrDb: 38, numPoints: 7 },
    { tag: 'l4_fast', x: 6.375, y: 30.0, z: 0.75, vy: 34.0, width: 1.85, length: 4.4, height: 1.5, snrDb: 31, numPoints: 5 },
    // Same-lane convoy in L2 separated by 18m center-to-center
    { tag: 'l2_lead', x: -2.625, y: 80.0, z: 0.75, vy: -24.0, width: 1.8, length: 4.3, height: 1.45, snrDb: 31, numPoints: 5 },
    { tag: 'l2_trail', x: -2.625, y: 98.0, z: 0.85, vy: -24.0, width: 1.9, length: 4.8, height: 1.75, snrDb: 33, numPoints: 5 },
  ];

  let baselineMap = null;
  for (let f = 1; f <= 40; f++) {
    const pts = [];
    for (const v of vehicles) {
      v.y += v.vy * dt;
      pts.push(...synthesizeVehiclePoints(geom, v, rng, true));
    }
    const res = tracker.processFrame({ header: { frameNumber: f }, points: pts }, dt);
    if (f >= 2) {
      assert.equal(res.vehicles.length, 4, `frame ${f}: expected 4 vehicles, got ${res.vehicles.length}`);
      const currentMap = {};
      for (const v of vehicles) {
        const match = res.vehicles.reduce((best, cand) =>
          Math.hypot(cand.x - v.x, cand.y - v.y) < Math.hypot(best.x - v.x, best.y - v.y) ? cand : best
        );
        currentMap[v.tag] = match.trackId;
      }
      assert.equal(new Set(Object.values(currentMap)).size, 4);
      if (!baselineMap) {
        baselineMap = currentMap;
      } else {
        assert.deepEqual(currentMap, baselineMap, `track ID swapped during overtake at frame ${f}`);
      }
    }
  }
});

console.log(`All ${passed} tracker test suites completed.`);
