/**
 * TLVParser.js
 *
 * Binary TLV Frame Parser for TI mmWave Radar (AWR2944P OOB, HECR, IWR1843, IWR6843).
 * Decodes the 40-byte MmwDemo_output_message_header and TLVs with Little-Endian DataView,
 * order-independent TLV 1 + TLV 7 merging, and forward-compatible tracker TLVs (TLV 10, 11, 12, 1010).
 *
 * Compatible with Browser ES Modules and Node 24+.
 */

export const MAGIC_WORD = new Uint8Array([0x02, 0x01, 0x04, 0x03, 0x06, 0x05, 0x08, 0x07]);
export const HEADER_SIZE = 40;
export const TLV_HEADER_SIZE = 8;
export const SEGMENT_LEN = 32;

// Q9 log2-magnitude conversion factor to dB: (raw / 512) * 20 * log10(2)
export const Q9_TO_DB_FACTOR = (20.0 * Math.log10(2.0)) / 512.0;

export const TLV_TYPES = Object.freeze({
  DETECTED_POINTS: 1,
  RANGE_PROFILE: 2,
  NOISE_PROFILE: 3,
  AZIMUTH_STATIC_HEAT_MAP: 4,
  RANGE_DOPPLER_HEAT_MAP: 5,
  STATS: 6,
  DETECTED_POINTS_SIDE_INFO: 7,
  AZIMUTH_ELEVATION_STATIC_HEAT_MAP: 8,
  TEMPERATURE_STATS: 9,
  RADAR_CUBE_OR_HECR_TRACKER: 10,
  HECR_RANSAC_MASK: 11,
  HECR_COMPACT_POINTS: 12,
  CUSTOM_OBSTACLES: 20,
  SURFACE_STATUS: 21,
  STATIC_OBSTACLES: 22,
  SPHERICAL_POINTS: 1000,
  TRACK_LIST_TI: 1010,
  COMPRESSED_SPHERICAL_POINTS: 1020,
});

export const OBSTACLE_CLASSES = Object.freeze([
  'Static/Wall',
  'Drone',
  'Pedestrian',
  'Vehicle',
  'Moving Object',
]);

export const OBSTACLE_TYPES = Object.freeze([
  'obstacle',
  'drone',
  'pedestrian',
  'vehicle',
  'moving_object',
]);

const TEMP_SENSOR_NAMES = Object.freeze([
  'Rx0',
  'Rx1',
  'Rx2',
  'Rx3',
  'Tx0',
  'Tx1',
  'Tx2',
  'PM',
  'Dig0',
  'Dig1',
]);

function computeAngles(x, y, z) {
  const range = Math.hypot(x, y, z);
  const azimuth = Math.atan2(x, y) * (180.0 / Math.PI);
  const elevation =
    range > 0
      ? Math.asin(Math.max(-1.0, Math.min(1.0, z / range))) * (180.0 / Math.PI)
      : 0.0;
  return { range, azimuth, elevation };
}

function resolvePlatform(platform) {
  if (platform === 0x2944 || platform === 0xa2944) {
    return { boardType: 'AWR2944', platformName: 'AWR2944' };
  }
  if (platform === 0xa1843 || platform === 0x1843) {
    return { boardType: 'IWR1843', platformName: 'IWR1843' };
  }
  if (platform === 0xa6843 || platform === 0x6843) {
    return { boardType: 'IWR6843', platformName: 'IWR6843' };
  }
  return {
    boardType: 'UNKNOWN',
    platformName: `0x${platform.toString(16).toUpperCase()}`,
  };
}

function decodeProfileQ9(view, offset, tlvLength) {
  if (tlvLength % 2 !== 0) {
    throw new Error(`Malformed profile TLV length: ${tlvLength} (expected uint16 samples)`);
  }
  const count = tlvLength / 2;
  const raw = new Uint16Array(count);
  const db = new Float32Array(count);
  for (let i = 0; i < count; i++) {
    const val = view.getUint16(offset + i * 2, true);
    raw[i] = val;
    db[i] = TLVParser.q9ToDb(val);
  }
  return { raw, db, numBins: count };
}

function decodeComplexHeatmap(view, offset, tlvLength) {
  if (tlvLength % 4 !== 0) {
    throw new Error(`Malformed heatmap TLV length: ${tlvLength} (expected complex16 samples)`);
  }
  const count = tlvLength / 4;
  const real = new Float32Array(count);
  const imag = new Float32Array(count);
  for (let i = 0; i < count; i++) {
    // TI cmplx16 layout: imag first, real second
    imag[i] = view.getInt16(offset + i * 4 + 0, true);
    real[i] = view.getInt16(offset + i * 4 + 2, true);
  }
  return { real, imag, numSamples: count };
}

function decodeObstacleRecords(view, offset, tlvLength, isStaticOnly) {
  const is32 = !isStaticOnly ? (tlvLength % 32 === 0 || tlvLength % 20 !== 0) : true;
  const recordBytes = is32 ? 32 : 20;
  const count = Math.floor(tlvLength / recordBytes);
  const items = [];

  for (let i = 0; i < count; i++) {
    const bOff = offset + i * recordBytes;
    let x, y, z, w, d, h, v, snrRaw, boxId;

    if (is32) {
      x = view.getFloat32(bOff + 0, true);
      y = view.getFloat32(bOff + 4, true);
      z = view.getFloat32(bOff + 8, true);
      w = view.getFloat32(bOff + 12, true);
      d = view.getFloat32(bOff + 16, true);
      h = view.getFloat32(bOff + 20, true);
      v = view.getFloat32(bOff + 24, true);
      snrRaw = view.getInt16(bOff + 28, true);
      boxId = view.getUint16(bOff + 30, true);
    } else {
      x = view.getFloat32(bOff + 0, true);
      y = view.getFloat32(bOff + 4, true);
      z = view.getFloat32(bOff + 8, true);
      v = view.getFloat32(bOff + 12, true);
      snrRaw = view.getInt16(bOff + 16, true);
      w = view.getInt16(bOff + 18, true) / 1000.0;
      d = 0.1;
      h = 0.1;
      boxId = i + 1;
    }

    const snrDb = snrRaw / 10.0;
    const { range, azimuth, elevation } = computeAngles(x, y, z);
    const rawBoxId = is32 ? boxId & 0xffff : i + 1;
    const isDynamic = isStaticOnly
      ? false
      : is32
        ? Boolean(rawBoxId & 0x8000) || Math.abs(v) > 0.25
        : false;
    const classType = is32 ? (rawBoxId >> 8) & 0x7f : 0;
    const trackId = is32 ? rawBoxId & 0xff : i + 1;
    const invR = range > 0 ? 1.0 / range : 0.0;
    const ttc = v < -0.2 && y > 0 ? Math.max(0.0, y / Math.abs(v)) : null;
    const threatScore =
      (v < -0.2
        ? 1000.0 / Math.max(0.5, range) + (ttc !== null ? 100.0 / Math.max(0.1, ttc) : 0)
        : 0) + (isDynamic ? 10.0 : 0);

    items.push({
      boxId: rawBoxId,
      trackId,
      classType,
      classCode: classType,
      className: OBSTACLE_CLASSES[classType] || 'Obstacle',
      type: OBSTACLE_TYPES[classType] || 'obstacle',
      isDynamic,
      ttc,
      threatScore,
      velocityVector: { x: x * invR * v, y: y * invR * v, z: z * invR * v },
      x,
      y,
      z,
      width: w,
      depth: d,
      height: h,
      velocity: v,
      snr: snrRaw,
      snr_db: snrDb,
      distance: range,
      range,
      azimuth,
      elevation,
    });
  }

  return items;
}

function detectTiTrackRecordSize(view, offset, tlvLength) {
  const div40 = tlvLength % 40 === 0;
  const div112 = tlvLength % 112 === 0;
  if (div112 && !div40) return 112;
  if (div40 && !div112) return 40;
  if (div112 && div40) {
    // Disambiguate multiples of 560 bytes: in 40B records byte +40 holds track #2's uint32 tid.
    const probeUint = view.getUint32(offset + 40, true);
    return probeUint > 0 && probeUint < 100000 ? 40 : 112;
  }
  throw new Error(`Malformed TI track-list TLV length: ${tlvLength}`);
}

export class TLVParser {
  /**
   * Convert raw Q9 log2-magnitude uint16 to decibels (dB).
   * @param {number} raw
   * @returns {number}
   */
  static q9ToDb(raw) {
    if (raw === 0) return -Infinity;
    return raw * Q9_TO_DB_FACTOR;
  }

  /**
   * Verify whether bytes at `offset` match the 8-byte TI magic word.
   * @param {Uint8Array} bytes
   * @param {number} [offset=0]
   * @returns {boolean}
   */
  static isMagicWord(bytes, offset = 0) {
    if (!bytes || offset < 0 || bytes.length < offset + 8) return false;
    for (let i = 0; i < 8; i++) {
      if (bytes[offset + i] !== MAGIC_WORD[i]) return false;
    }
    return true;
  }

  static isRFRM(bytes, offset = 0) {
    if (!bytes || offset < 0 || bytes.length < offset + 4) return false;
    return (
      bytes[offset + 0] === 0x52 &&
      bytes[offset + 1] === 0x46 &&
      bytes[offset + 2] === 0x52 &&
      bytes[offset + 3] === 0x4d
    );
  }

  static parseRFRM(bytes, offset = 0) {
    const view = new DataView(bytes.buffer, bytes.byteOffset + offset, bytes.byteLength - offset);
    if (view.byteLength < 20) {
      throw new Error(`RFRM frame truncated: length ${view.byteLength} < header 20`);
    }
    const magic = view.getUint32(0, true);
    if (magic !== 0x4d524652) {
      throw new Error(`Invalid RFRM magic: 0x${magic.toString(16)}`);
    }
    const frameNumber = view.getUint32(4, true);
    const timestampSec = view.getFloat64(8, true);
    const numPoints = view.getUint32(16, true);
    const expectedLen = 20 + numPoints * 20;

    const points = [];
    for (let i = 0; i < numPoints; i++) {
      const ptOffset = 20 + i * 20;
      if (ptOffset + 20 > view.byteLength) break;
      const x = view.getFloat32(ptOffset + 0, true);
      const y = view.getFloat32(ptOffset + 4, true);
      const z = view.getFloat32(ptOffset + 8, true);
      const velocity = view.getFloat32(ptOffset + 12, true);
      const snr = view.getFloat32(ptOffset + 16, true);
      const { range, azimuth, elevation } = computeAngles(x, y, z);

      points.push({
        x,
        y,
        z,
        velocity,
        snr_db: snr,
        noise_db: 10.0,
        range,
        azimuth,
        elevation,
      });
    }

    return {
      header: {
        version: 0x0200,
        versionString: 'RFRM',
        totalPacketLen: expectedLen,
        platform: 0x000a2944,
        boardType: 'AWR2944',
        platformName: 'AWR2944 (RFRM)',
        frameNumber,
        timeCpuCycles: Math.round(timestampSec * 1000000),
        numDetectedObj: points.length,
        numTLVs: 1,
        subFrameNumber: 0,
      },
      timestamp: timestampSec * 1000,
      timestampMs: timestampSec * 1000,
      points,
      hardwareTracks: [],
      ransacMask: null,
      compactPoints: [],
      obstacles: [],
      rangeProfile: null,
      noiseProfile: null,
      azimuthHeatmap: null,
      rangeDopplerMap: null,
      azimuthElevationHeatmap: null,
      stats: null,
      temperatureStats: null,
      radarCube: null,
      surfaceStatus: null,
      unknownTLVs: {},
      tlvCounts: {},
    };
  }

  /**
   * Parse a complete TI mmWave binary packet into a normalized FrameObject.
   *
   * @param {Uint8Array} bytes
   * @returns {Object}
   */
  static parseFrame(bytes) {
    if (!(bytes instanceof Uint8Array)) {
      throw new TypeError('TLVParser.parseFrame expects a Uint8Array input.');
    }

    if (TLVParser.isRFRM(bytes)) {
      return TLVParser.parseRFRM(bytes);
    }

    if (bytes.length < HEADER_SIZE) {
      throw new Error(`Packet too short for header: ${bytes.length} bytes`);
    }

    if (!TLVParser.isMagicWord(bytes, 0)) {
      for (let i = 0; i < 8; i++) {
        if (bytes[i] !== MAGIC_WORD[i]) {
          throw new Error(
            `Invalid sync magic word at byte offset ${i}: expected 0x${MAGIC_WORD[i].toString(16)}, got 0x${bytes[i].toString(16)}`
          );
        }
      }
    }

    const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);

    const rawVersion = view.getUint32(8, true);
    const totalPacketLen = view.getUint32(12, true);
    const platform = view.getUint32(16, true);
    const frameNumber = view.getUint32(20, true);
    const timeCpuCycles = view.getUint32(24, true);
    const numDetectedObj = view.getUint32(28, true);
    const numTLVs = view.getUint32(32, true);
    const subFrameNumber = view.getUint32(36, true);

    if (totalPacketLen < HEADER_SIZE) {
      throw new Error(`Invalid totalPacketLen ${totalPacketLen} < ${HEADER_SIZE}`);
    }

    const major = (rawVersion >>> 24) & 0xff;
    const minor = (rawVersion >>> 16) & 0xff;
    const bugfix = (rawVersion >>> 8) & 0xff;
    const build = rawVersion & 0xff;
    const { boardType, platformName } = resolvePlatform(platform);

    const header = {
      version: rawVersion,
      versionString: `${major}.${minor}.${bugfix}.${build}`,
      totalPacketLen,
      platform,
      boardType,
      platformName,
      frameNumber,
      timeCpuCycles,
      numDetectedObj,
      numTLVs,
      subFrameNumber,
    };

    const frame = {
      header,
      timestamp: Date.now(),
      points: [],
      hardwareTracks: [],
      ransacMask: null,
      compactPoints: [],
      obstacles: [],
      rangeProfile: null,
      noiseProfile: null,
      azimuthHeatmap: null,
      rangeDopplerMap: null,
      azimuthElevationHeatmap: null,
      stats: null,
      temperatureStats: null,
      radarCube: null,
      surfaceStatus: null,
      unknownTLVs: {},
      tlvCounts: {},
    };

    let offset = HEADER_SIZE;
    let pendingSideInfo = null;

    for (let t = 0; t < numTLVs; t++) {
      if (offset + TLV_HEADER_SIZE > bytes.length || offset + TLV_HEADER_SIZE > totalPacketLen) {
        throw new Error(`Truncated TLV header at index ${t}`);
      }

      const tlvType = view.getUint32(offset, true);
      const tlvLength = view.getUint32(offset + 4, true);
      offset += TLV_HEADER_SIZE;

      if (offset + tlvLength > bytes.length || offset + tlvLength > totalPacketLen) {
        throw new Error(`Truncated TLV payload: type ${tlvType}, len ${tlvLength}`);
      }

      frame.tlvCounts[tlvType] = (frame.tlvCounts[tlvType] || 0) + 1;

      switch (tlvType) {
        case TLV_TYPES.DETECTED_POINTS: {
          if (tlvLength % 16 !== 0) {
            throw new Error(
              `Malformed detected-points TLV length: ${tlvLength} (expected 16-byte records)`
            );
          }
          const count = tlvLength / 16;
          for (let i = 0; i < count; i++) {
            const pOff = offset + i * 16;
            const x = view.getFloat32(pOff + 0, true);
            const y = view.getFloat32(pOff + 4, true);
            const z = view.getFloat32(pOff + 8, true);
            const velocity = view.getFloat32(pOff + 12, true);
            const { range, azimuth, elevation } = computeAngles(x, y, z);
            const side = pendingSideInfo && pendingSideInfo[i] ? pendingSideInfo[i] : null;
            frame.points.push({
              x,
              y,
              z,
              velocity,
              snr_db: side ? side.snr_db : null,
              noise_db: side ? side.noise_db : null,
              range,
              azimuth,
              elevation,
            });
          }
          break;
        }

        case TLV_TYPES.DETECTED_POINTS_SIDE_INFO: {
          if (tlvLength % 4 !== 0) {
            throw new Error(
              `Malformed side-info TLV length: ${tlvLength} (expected 4-byte records)`
            );
          }
          const count = tlvLength / 4;
          pendingSideInfo = new Array(count);
          for (let i = 0; i < count; i++) {
            const sOff = offset + i * 4;
            pendingSideInfo[i] = {
              snr_db: view.getInt16(sOff + 0, true) * 0.1,
              noise_db: view.getInt16(sOff + 2, true) * 0.1,
            };
          }
          break;
        }

        case TLV_TYPES.RANGE_PROFILE: {
          frame.rangeProfile = decodeProfileQ9(view, offset, tlvLength);
          break;
        }

        case TLV_TYPES.NOISE_PROFILE: {
          frame.noiseProfile = decodeProfileQ9(view, offset, tlvLength);
          break;
        }

        case TLV_TYPES.AZIMUTH_STATIC_HEAT_MAP: {
          frame.azimuthHeatmap = decodeComplexHeatmap(view, offset, tlvLength);
          break;
        }

        case TLV_TYPES.AZIMUTH_ELEVATION_STATIC_HEAT_MAP: {
          frame.azimuthElevationHeatmap = decodeComplexHeatmap(view, offset, tlvLength);
          break;
        }

        case TLV_TYPES.RANGE_DOPPLER_HEAT_MAP: {
          const profile = decodeProfileQ9(view, offset, tlvLength);
          frame.rangeDopplerMap = {
            ...profile,
            reshape(numRange, numDoppler) {
              if (numRange * numDoppler !== profile.numBins) {
                throw new Error(
                  `Cannot reshape ${profile.numBins} bins into [${numRange} x ${numDoppler}]`
                );
              }
              const matrix = new Array(numRange);
              for (let r = 0; r < numRange; r++) {
                matrix[r] = profile.db.subarray(r * numDoppler, (r + 1) * numDoppler);
              }
              return matrix;
            },
          };
          break;
        }

        case TLV_TYPES.STATS: {
          if (tlvLength >= 24) {
            frame.stats = {
              interFrameProcessingTime: view.getUint32(offset + 0, true),
              transmitOutputTime: view.getUint32(offset + 4, true),
              interFrameProcessingMargin: view.getUint32(offset + 8, true),
              interChirpProcessingMargin: view.getUint32(offset + 12, true),
              activeFrameCPULoad: view.getUint32(offset + 16, true),
              interFrameCPULoad: view.getUint32(offset + 20, true),
            };
          }
          break;
        }

        case TLV_TYPES.TEMPERATURE_STATS: {
          if (tlvLength >= 28) {
            const tempReportValid = view.getInt32(offset + 0, true);
            const timestamp = view.getUint32(offset + 4, true);
            const sensorsDegC = {};
            for (let s = 0; s < 10; s++) {
              sensorsDegC[TEMP_SENSOR_NAMES[s]] = view.getInt16(offset + 8 + s * 2, true);
            }
            frame.temperatureStats = {
              tempReportValid,
              isValid: tempReportValid === 0,
              timestamp,
              sensorsDegC,
            };
          }
          break;
        }

        case TLV_TYPES.RADAR_CUBE_OR_HECR_TRACKER: {
          const isAwr2944 = platform === 0x2944 || platform === 0xa2944;
          if (isAwr2944 && tlvLength > 0 && tlvLength % 40 === 0) {
            const count = tlvLength / 40;
            for (let i = 0; i < count; i++) {
              const tOff = offset + i * 40;
              frame.hardwareTracks.push({
                trackId: i + 1,
                x: view.getFloat32(tOff + 0, true),
                y: view.getFloat32(tOff + 4, true),
                z: view.getFloat32(tOff + 8, true),
                vx: view.getFloat32(tOff + 12, true),
                vy: view.getFloat32(tOff + 16, true),
                vz: view.getFloat32(tOff + 20, true),
                ax: view.getFloat32(tOff + 24, true),
                ay: view.getFloat32(tOff + 28, true),
                az: view.getFloat32(tOff + 32, true),
                state: view.getUint32(tOff + 36, true),
              });
            }
          } else {
            frame.radarCube = bytes.slice(offset, offset + tlvLength);
          }
          break;
        }

        case TLV_TYPES.HECR_RANSAC_MASK: {
          frame.ransacMask = bytes.slice(offset, offset + tlvLength);
          break;
        }

        case TLV_TYPES.HECR_COMPACT_POINTS: {
          if (tlvLength % 8 !== 0) {
            throw new Error(
              `Malformed compact-points TLV length: ${tlvLength} (expected 8-byte records)`
            );
          }
          const count = tlvLength / 8;
          for (let i = 0; i < count; i++) {
            const cOff = offset + i * 8;
            const azimSinPhaseRaw = view.getInt16(cOff + 0, true);
            const elevSinPhaseRaw = view.getInt16(cOff + 2, true);
            const rangeIdx = view.getInt16(cOff + 4, true);
            const dopplerIdx = view.getInt16(cOff + 6, true);
            frame.compactPoints.push({
              azimSinPhaseRaw,
              elevSinPhaseRaw,
              azimSinPhase: azimSinPhaseRaw / 32767.0,
              elevSinPhase: elevSinPhaseRaw / 32767.0,
              rangeIdx,
              dopplerIdx,
            });
          }
          break;
        }

        case TLV_TYPES.CUSTOM_OBSTACLES: {
          frame.obstacles.push(...decodeObstacleRecords(view, offset, tlvLength, false));
          break;
        }

        case TLV_TYPES.STATIC_OBSTACLES: {
          frame.obstacles.push(...decodeObstacleRecords(view, offset, tlvLength, true));
          break;
        }

        case TLV_TYPES.SURFACE_STATUS: {
          if (tlvLength >= 48) {
            const flags = view.getUint32(offset + 4, true);
            frame.surfaceStatus = {
              version: view.getUint16(offset + 0, true),
              size: view.getUint16(offset + 2, true),
              flags,
              cfarReturned: view.getUint16(offset + 8, true),
              cfarProcessed: view.getUint16(offset + 10, true),
              denseProduced: view.getUint16(offset + 12, true),
              denseClustered: view.getUint16(offset + 14, true),
              clusterCount: view.getUint16(offset + 16, true),
              boxCount: view.getUint16(offset + 18, true),
              heldCount: view.getUint16(offset + 20, true),
              rangeCount: view.getUint16(offset + 22, true),
              processingUs: view.getUint32(offset + 24, true),
              maxProcessingUs: view.getUint32(offset + 28, true),
              previousExportUs: view.getUint32(offset + 32, true),
              framePeriodUs: view.getUint32(offset + 36, true),
              uartEstimatedUs: view.getUint32(offset + 40, true),
              previousExportFrameNumber: view.getUint32(offset + 44, true),
              isCfarLimited: (flags & (1 << 0)) !== 0,
              isDenseLimited: (flags & (1 << 1)) !== 0,
              isClusterLimited: (flags & (1 << 2)) !== 0,
              isBoxLimited: (flags & (1 << 3)) !== 0,
              isUartLimited: (flags & (1 << 4)) !== 0,
              isInvalidGeometry: (flags & (1 << 5)) !== 0,
              isProcessError: (flags & (1 << 6)) !== 0,
              isCoverageUnverified: (flags & (1 << 7)) !== 0,
            };
          }
          break;
        }

        case TLV_TYPES.SPHERICAL_POINTS: {
          if (tlvLength % 16 !== 0) {
            throw new Error(
              `Malformed spherical-points TLV length: ${tlvLength} (expected 16-byte records)`
            );
          }
          const count = tlvLength / 16;
          for (let i = 0; i < count; i++) {
            const pOff = offset + i * 16;
            const range = view.getFloat32(pOff + 0, true);
            const azRad = view.getFloat32(pOff + 4, true);
            const elRad = view.getFloat32(pOff + 8, true);
            const velocity = view.getFloat32(pOff + 12, true);
            const x = range * Math.cos(elRad) * Math.sin(azRad);
            const y = range * Math.cos(elRad) * Math.cos(azRad);
            const z = range * Math.sin(elRad);
            const side = pendingSideInfo && pendingSideInfo[i] ? pendingSideInfo[i] : null;
            frame.points.push({
              x,
              y,
              z,
              velocity,
              snr_db: side ? side.snr_db : null,
              noise_db: side ? side.noise_db : null,
              range,
              azimuth: azRad * (180.0 / Math.PI),
              elevation: elRad * (180.0 / Math.PI),
            });
          }
          break;
        }

        case TLV_TYPES.TRACK_LIST_TI: {
          if (tlvLength === 0) break;
          const recordSize = detectTiTrackRecordSize(view, offset, tlvLength);
          const count = tlvLength / recordSize;
          for (let i = 0; i < count; i++) {
            const tOff = offset + i * recordSize;
            const track = {
              trackId: view.getUint32(tOff + 0, true),
              x: view.getFloat32(tOff + 4, true),
              y: view.getFloat32(tOff + 8, true),
              z: view.getFloat32(tOff + 12, true),
              vx: view.getFloat32(tOff + 16, true),
              vy: view.getFloat32(tOff + 20, true),
              vz: view.getFloat32(tOff + 24, true),
              ax: view.getFloat32(tOff + 28, true),
              ay: view.getFloat32(tOff + 32, true),
              az: view.getFloat32(tOff + 36, true),
              state: 3,
            };
            if (recordSize === 112) {
              track.g = view.getFloat32(tOff + 104, true);
              track.confidence = view.getFloat32(tOff + 108, true);
            }
            frame.hardwareTracks.push(track);
          }
          break;
        }

        case TLV_TYPES.COMPRESSED_SPHERICAL_POINTS: {
          const unitBytes = 20;
          const pointBytes = 8;
          if (tlvLength < unitBytes || (tlvLength - unitBytes) % pointBytes !== 0) {
            throw new Error(`Malformed compressed spherical-points TLV length: ${tlvLength}`);
          }
          const elevationUnit = view.getFloat32(offset + 0, true);
          const azimuthUnit = view.getFloat32(offset + 4, true);
          const velocityUnit = view.getFloat32(offset + 8, true);
          const rangeUnit = view.getFloat32(offset + 12, true);
          const snrUnit = view.getFloat32(offset + 16, true);
          const count = (tlvLength - unitBytes) / pointBytes;

          for (let i = 0; i < count; i++) {
            const pOff = offset + unitBytes + i * pointBytes;
            const elRad = view.getInt8(pOff + 0) * elevationUnit;
            const azRad = view.getInt8(pOff + 1) * azimuthUnit;
            const velocity = view.getInt16(pOff + 2, true) * velocityUnit;
            const range = view.getUint16(pOff + 4, true) * rangeUnit;
            const snrDb = view.getUint16(pOff + 6, true) * snrUnit;
            const x = range * Math.cos(elRad) * Math.sin(azRad);
            const y = range * Math.cos(elRad) * Math.cos(azRad);
            const z = range * Math.sin(elRad);
            const side = pendingSideInfo && pendingSideInfo[i] ? pendingSideInfo[i] : null;
            frame.points.push({
              x,
              y,
              z,
              velocity,
              snr_db: snrDb,
              noise_db: side ? side.noise_db : null,
              range,
              azimuth: azRad * (180.0 / Math.PI),
              elevation: elRad * (180.0 / Math.PI),
            });
          }
          break;
        }

        default: {
          frame.unknownTLVs[tlvType] = bytes.slice(offset, offset + tlvLength);
          break;
        }
      }

      offset += tlvLength;
    }

    // Order-independent merge of TLV 7 side info into point records.
    if (pendingSideInfo && frame.points.length > 0) {
      const mergeCount = Math.min(frame.points.length, pendingSideInfo.length);
      for (let i = 0; i < mergeCount; i++) {
        if (frame.points[i].snr_db === null) {
          frame.points[i].snr_db = pendingSideInfo[i].snr_db;
        }
        if (frame.points[i].noise_db === null) {
          frame.points[i].noise_db = pendingSideInfo[i].noise_db;
        }
      }
    }

    return frame;
  }
}

export const parseFrame = TLVParser.parseFrame;
export const q9ToDb = TLVParser.q9ToDb;
export const isMagicWord = TLVParser.isMagicWord;

export default TLVParser;
