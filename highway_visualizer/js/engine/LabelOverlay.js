/**
 * LabelOverlay.js - Pooled DOM 3D-to-2D Screen-Space Vehicle Badges
 *
 * Projects active vehicles' Z-up 3D world positions onto 2D screen badges:
 *   #ID · 92 km/h · L3
 * Highlights overspeed in #fa4d56 and selected vehicle in #4589ff.
 * Uses pre-allocated pooled DOM elements (zero innerHTML thrashing).
 */

let THREE = globalThis.THREE || null;
if (!THREE) {
  try {
    const mod = await import('three');
    THREE = mod.default || mod;
  } catch (_) {
    try {
      const mod = await import('../../vendor/three.module.js');
      THREE = mod.default || mod;
    } catch (_2) {
      THREE = null;
    }
  }
}

const DEFAULT_POOL_SIZE = 64;

const DEFAULT_HEIGHTS = Object.freeze({
  sedan: 1.48,
  suv: 1.82,
  truck: 3.35,
  motorcycle: 1.32,
});

const BADGE_THEMES = Object.freeze({
  selected: {
    border: '#4589ff',
    accent: '#4589ff',
    bg: 'rgba(15, 36, 72, 0.95)',
    color: '#eeeeee',
    zIndex: '30',
  },
  overspeed: {
    border: '#fa4d56',
    accent: '#fa4d56',
    bg: 'rgba(42, 16, 20, 0.94)',
    color: '#eeeeee',
    zIndex: '20',
  },
  fast: {
    border: '#f1c21b',
    accent: '#f1c21b',
    bg: 'rgba(25, 25, 25, 0.92)',
    color: '#eeeeee',
    zIndex: '12',
  },
  normal: {
    border: '#3a3a3a',
    accent: '#42be65',
    bg: 'rgba(25, 25, 25, 0.90)',
    color: '#eeeeee',
    zIndex: '10',
  },
});

export class LabelOverlay {
  /**
   * @param {HTMLElement} containerElement - Overlay host element (e.g., #label-overlay)
   * @param {THREE.Camera} camera - Active 3D perspective camera
   * @param {Object} [options]
   */
  constructor(containerElement, camera, options = {}) {
    const _three = options.threeInstance || THREE;
    if (!_three) {
      throw new Error('LabelOverlay requires THREE module.');
    }
    if (!containerElement) {
      throw new TypeError('LabelOverlay requires a valid containerElement.');
    }
    if (!camera) {
      throw new TypeError('LabelOverlay requires a valid camera.');
    }

    this.three = _three;
    this.container = containerElement;
    this.camera = camera;
    this.maxLabels = Math.max(8, Number(options.maxLabels) || DEFAULT_POOL_SIZE);
    this._disposed = false;

    this._tempVec = new _three.Vector3();
    this._camDir = new _three.Vector3();
    this._camToAnchor = new _three.Vector3();

    this.layerEl = null;
    this.pool = [];
    this._initDomPool();
  }

  _initDomPool() {
    if (typeof document === 'undefined' || !this.container) return;

    const layer = document.createElement('div');
    layer.className = 'hw-label-layer';
    layer.style.position = 'absolute';
    layer.style.inset = '0';
    layer.style.pointerEvents = 'none';
    layer.style.overflow = 'hidden';
    layer.style.zIndex = '5';
    this.container.appendChild(layer);
    this.layerEl = layer;

    for (let i = 0; i < this.maxLabels; i++) {
      const badge = document.createElement('div');
      badge.className = 'hw-label-badge';
      badge.style.position = 'absolute';
      badge.style.left = '0px';
      badge.style.top = '0px';
      badge.style.display = 'none';
      badge.style.pointerEvents = 'none';
      badge.style.willChange = 'transform';
      badge.style.padding = '2px 7px';
      badge.style.borderRadius = '2px';
      badge.style.border = '1px solid #3a3a3a';
      badge.style.borderLeft = '3px solid #42be65';
      badge.style.background = 'rgba(25, 25, 25, 0.90)';
      badge.style.color = '#eeeeee';
      badge.style.fontFamily = '"IBM Plex Mono", "Cascadia Mono", Consolas, monospace';
      badge.style.fontSize = '11px';
      badge.style.fontWeight = '600';
      badge.style.lineHeight = '1.35';
      badge.style.fontVariantNumeric = 'tabular-nums';
      badge.style.whiteSpace = 'nowrap';
      badge.style.userSelect = 'none';

      const textNode = document.createTextNode('');
      badge.appendChild(textNode);
      layer.appendChild(badge);

      this.pool.push({
        el: badge,
        textNode,
        visible: false,
        lastText: '',
        lastTheme: '',
        lastOpacity: '1',
      });
    }
  }

  _hideSlot(slot) {
    if (slot.visible) {
      slot.visible = false;
      slot.el.style.display = 'none';
    }
  }

  /**
   * Project active vehicles onto pooled 2D DOM badges.
   * @param {Array<Object>} vehicles
   * @param {number|string|null} [selectedTrackId=null]
   * @param {number} [speedLimitKmh=100]
   */
  update(vehicles, selectedTrackId = null, speedLimitKmh = 100) {
    if (this._disposed || !this.container || this.pool.length === 0) return;

    const width = this.container.clientWidth || 0;
    const height = this.container.clientHeight || 0;
    if (width <= 0 || height <= 0 || !Array.isArray(vehicles) || vehicles.length === 0) {
      this.clear();
      return;
    }

    const limit = Number.isFinite(speedLimitKmh) ? speedLimitKmh : 100;
    if (typeof this.camera.updateMatrixWorld === 'function') {
      this.camera.updateMatrixWorld();
    }
    if (typeof this.camera.getWorldDirection === 'function') {
      this.camera.getWorldDirection(this._camDir);
    }

    let slotIdx = 0;
    for (let i = 0; i < vehicles.length && slotIdx < this.pool.length; i++) {
      const v = vehicles[i];
      if (!v || !Number.isFinite(v.x) || !Number.isFinite(v.y)) continue;

      const cls = typeof v.vehicleClass === 'string' ? v.vehicleClass.toLowerCase() : 'sedan';
      const defaultH = DEFAULT_HEIGHTS[cls] || 1.5;
      const modelH = Number.isFinite(v.height) && v.height > 0.3 ? v.height : defaultH;

      const ax = v.x;
      const ay = v.y;
      const az = modelH + 0.55;

      // Hide labels behind the camera plane
      if (this.camera.position) {
        this._camToAnchor.set(
          ax - this.camera.position.x,
          ay - this.camera.position.y,
          az - this.camera.position.z
        );
        if (this._camToAnchor.dot(this._camDir) <= 0) {
          continue;
        }
      }

      this._tempVec.set(ax, ay, az);
      if (typeof this._tempVec.project === 'function') {
        this._tempVec.project(this.camera);
      }

      if (
        !Number.isFinite(this._tempVec.x) ||
        !Number.isFinite(this._tempVec.y) ||
        !Number.isFinite(this._tempVec.z) ||
        this._tempVec.z < -1 ||
        this._tempVec.z > 1
      ) {
        continue;
      }

      const sx = (this._tempVec.x * 0.5 + 0.5) * width;
      const sy = (-this._tempVec.y * 0.5 + 0.5) * height;
      if (sx < -60 || sx > width + 60 || sy < -30 || sy > height + 30) {
        continue;
      }

      const slot = this.pool[slotIdx++];
      const speedKmh = Number.isFinite(v.speedKmh) ? v.speedKmh : (Number(v.speedMs) || 0) * 3.6;
      const laneTag = v.laneId !== null && v.laneId !== undefined ? `L${v.laneId}` : '--';
      const idTag = v.trackId !== null && v.trackId !== undefined ? v.trackId : '?';
      const text = `#${idTag} · ${Math.round(speedKmh)} km/h · ${laneTag}`;

      const isSelected =
        selectedTrackId !== null &&
        selectedTrackId !== undefined &&
        String(v.trackId) === String(selectedTrackId);
      const isOverspeed = Boolean(v.isOverspeed) || speedKmh > limit;
      const isFast = !isOverspeed && speedKmh > limit * 0.85;
      const themeKey = isSelected
        ? 'selected'
        : isOverspeed
          ? 'overspeed'
          : isFast
            ? 'fast'
            : 'normal';

      if (slot.lastText !== text) {
        slot.textNode.nodeValue = text;
        slot.lastText = text;
      }

      if (slot.lastTheme !== themeKey) {
        const theme = BADGE_THEMES[themeKey];
        slot.el.style.borderColor = theme.border;
        slot.el.style.borderLeftColor = theme.accent;
        slot.el.style.background = theme.bg;
        slot.el.style.color = theme.color;
        slot.el.style.zIndex = theme.zIndex;
        slot.lastTheme = themeKey;
      }

      const opacity = v.isCoasted ? '0.72' : '1';
      if (slot.lastOpacity !== opacity) {
        slot.el.style.opacity = opacity;
        slot.lastOpacity = opacity;
      }

      slot.el.style.transform = `translate3d(${sx.toFixed(1)}px, ${sy.toFixed(1)}px, 0) translate(-50%, -100%)`;
      if (!slot.visible) {
        slot.visible = true;
        slot.el.style.display = 'block';
      }
    }

    for (let i = slotIdx; i < this.pool.length; i++) {
      this._hideSlot(this.pool[i]);
    }
  }

  clear() {
    for (let i = 0; i < this.pool.length; i++) {
      this._hideSlot(this.pool[i]);
    }
  }

  dispose() {
    if (this._disposed) return;
    this._disposed = true;
    this.clear();
    if (this.layerEl && this.layerEl.parentNode) {
      this.layerEl.parentNode.removeChild(this.layerEl);
    }
    this.layerEl = null;
    this.pool.length = 0;
  }
}

export default LabelOverlay;
