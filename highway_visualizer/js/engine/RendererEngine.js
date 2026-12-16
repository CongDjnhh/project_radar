/**
 * RendererEngine.js - Z-Up Three.js WebGL Engine for AWR2944P Highway Radar
 *
 * Coordinate convention (Z-up, 1:1 with HighwayGeometry road frame):
 *   +X: Lateral right across lanes (L1..L4)
 *   +Y: Forward downrange along highway (5m..160m)
 *   +Z: Vertical elevation up (0m = asphalt roadbed, 5.5m = radar gantry)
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

let OrbitControls = null;
try {
  const mod = await import('three/addons/OrbitControls.js');
  OrbitControls = mod.OrbitControls || mod.default || null;
} catch (_) {
  try {
    const mod = await import('../../vendor/OrbitControls.js');
    OrbitControls = mod.OrbitControls || mod.default || null;
  } catch (_2) {
    OrbitControls = null;
  }
}

const CAMERA_PRESETS = Object.freeze({
  iso: {
    position: [24, -18, 19],
    target: [0, 56, 0.6],
  },
  top: {
    position: [0, 74, 138],
    target: [0, 78, 0],
  },
  gantry: {
    position: [0, 1.4, 6.0],
    target: [0, 68, 0.8],
  },
  side: {
    position: [56, 68, 14],
    target: [0, 68, 1.5],
  },
});

const PERFORMANCE_TIERS = Object.freeze({
  full: { maxDpr: 2.0 },
  balanced: { maxDpr: 1.5 },
  low: { maxDpr: 1.0 },
});

export class RendererEngine {
  /**
   * @param {HTMLElement} containerElement - Host container (div or canvas) for WebGL viewport
   * @param {Object} [options]
   * @param {THREE.Scene} [options.scene] - Optional externally provided THREE.Scene
   * @param {string} [options.preset='iso'] - Initial camera preset ('iso'|'top'|'gantry'|'side')
   * @param {string} [options.performanceMode='full'] - Initial performance tier ('full'|'balanced'|'low')
   * @param {Object} [options.threeInstance] - Optional THREE namespace injection (testing)
   */
  constructor(containerElement, options = {}) {
    const _three = options.threeInstance || THREE;
    if (!_three) {
      throw new Error('RendererEngine requires THREE module.');
    }
    this.three = _three;
    this.container = containerElement || null;
    this.options = options;

    this.performanceMode = PERFORMANCE_TIERS[options.performanceMode] ? options.performanceMode : 'full';
    this.currentPreset = CAMERA_PRESETS[options.preset] ? options.preset : 'iso';

    this.scene = options.scene || new _three.Scene();
    this.scene.background = new _three.Color(0x111111);
    if (!this.scene.fog) {
      this.scene.fog = new _three.Fog(0x111111, 155, 290);
    }

    const width = this._getWidth();
    const height = this._getHeight();
    const aspect = width > 0 && height > 0 ? width / height : 16 / 9;

    // Z-up camera so radar/road (x, y, z) maps 1:1 to world (x, y, z).
    // camera.up MUST be set before OrbitControls caches its up-axis quaternion.
    this.camera = new _three.PerspectiveCamera(48, aspect, 0.2, 500);
    this.camera.up.set(0, 0, 1);

    this.renderer = null;
    this.domElement = null;
    this.controls = null;
    this.resizeObserver = null;
    this._lights = [];
    this._disposed = false;

    this._initRenderer(width, height);
    this._initLights();
    this._initControls();
    this.setCameraPreset(this.currentPreset);
    this._initResizeObserver();
  }

  _getWidth() {
    if (!this.container) return 960;
    return Math.max(1, Math.floor(this.container.clientWidth || 960));
  }

  _getHeight() {
    if (!this.container) return 600;
    return Math.max(1, Math.floor(this.container.clientHeight || 600));
  }

  _getTargetPixelRatio() {
    const tier = PERFORMANCE_TIERS[this.performanceMode] || PERFORMANCE_TIERS.full;
    const deviceDpr = typeof window !== 'undefined' ? window.devicePixelRatio || 1 : 1;
    return Math.min(deviceDpr, tier.maxDpr);
  }

  _initRenderer(width, height) {
    const _three = this.three;
    if (!this.container || typeof document === 'undefined') return;

    const isCanvas =
      typeof HTMLCanvasElement !== 'undefined' && this.container instanceof HTMLCanvasElement;
    const canvas = this.options.canvas || (isCanvas ? this.container : document.createElement('canvas'));

    if (!isCanvas && !this.options.canvas) {
      canvas.style.width = '100%';
      canvas.style.height = '100%';
      canvas.style.display = 'block';
      canvas.style.position = 'relative';
      canvas.style.zIndex = '1';
      if (this.container.firstChild && typeof this.container.insertBefore === 'function') {
        this.container.insertBefore(canvas, this.container.firstChild);
      } else {
        this.container.appendChild(canvas);
      }
    }

    this.domElement = canvas;

    try {
      this.renderer = new _three.WebGLRenderer({
        canvas,
        antialias: this.performanceMode !== 'low',
        alpha: false,
        powerPreference: 'high-performance',
      });
      this.renderer.setPixelRatio(this._getTargetPixelRatio());
      this.renderer.setSize(width, height, false);
      if ('toneMapping' in this.renderer && _three.ACESFilmicToneMapping !== undefined) {
        this.renderer.toneMapping = _three.ACESFilmicToneMapping;
        this.renderer.toneMappingExposure = 1.12;
      }
      if ('outputColorSpace' in this.renderer && _three.SRGBColorSpace !== undefined) {
        this.renderer.outputColorSpace = _three.SRGBColorSpace;
      }
    } catch (err) {
      console.warn('[RendererEngine] WebGLRenderer initialization fallback:', err.message);
      this.renderer = null;
    }
  }

  _initLights() {
    const _three = this.three;
    const existingLights = this.scene.children.some((c) => c && c.isLight);
    if (existingLights) return;

    // In Z-up world, point HemisphereLight sky vector along +Z.
    const hemi = new _three.HemisphereLight(0xdce6ff, 0x1a1e26, 0.95);
    hemi.position.set(0, 0, 1);
    this.scene.add(hemi);
    this._lights.push(hemi);

    const keyLight = new _three.DirectionalLight(0xffffff, 1.45);
    keyLight.position.set(28, -24, 52);
    this.scene.add(keyLight);
    this._lights.push(keyLight);

    const rimLight = new _three.DirectionalLight(0x88b4ff, 0.5);
    rimLight.position.set(-32, 95, 28);
    this.scene.add(rimLight);
    this._lights.push(rimLight);
  }

  _initControls() {
    const controlTarget = this.domElement || this.container;
    if (!controlTarget || typeof OrbitControls !== 'function') return;

    try {
      this.controls = new OrbitControls(this.camera, controlTarget);
      this.controls.enableDamping = true;
      this.controls.dampingFactor = 0.08;
      this.controls.screenSpacePanning = false;
      this.controls.minDistance = 4;
      this.controls.maxDistance = 260;
      this.controls.maxPolarAngle = Math.PI * 0.485;
      this.controls.zoomSpeed = 1.05;
    } catch (err) {
      console.warn('[RendererEngine] OrbitControls skipped:', err.message);
      this.controls = null;
    }
  }

  _initResizeObserver() {
    if (typeof ResizeObserver === 'undefined' || !this.container) return;
    this.resizeObserver = new ResizeObserver((entries) => {
      if (this._disposed) return;
      for (const entry of entries) {
        const w = Math.floor(entry.contentRect.width);
        const h = Math.floor(entry.contentRect.height);
        if (w > 0 && h > 0) {
          this.resize(w, h);
        }
      }
    });
    this.resizeObserver.observe(this.container);
  }

  /**
   * Switch camera to a named highway preset view.
   * @param {'iso'|'top'|'gantry'|'side'} preset
   */
  setCameraPreset(preset) {
    const cfg = CAMERA_PRESETS[preset] || CAMERA_PRESETS.iso;
    this.currentPreset = CAMERA_PRESETS[preset] ? preset : 'iso';

    this.camera.up.set(0, 0, 1);
    this.camera.position.set(cfg.position[0], cfg.position[1], cfg.position[2]);

    if (this.controls) {
      this.controls.target.set(cfg.target[0], cfg.target[1], cfg.target[2]);
      this.controls.update();
    } else {
      this.camera.lookAt(cfg.target[0], cfg.target[1], cfg.target[2]);
    }
    this.camera.updateProjectionMatrix();
  }

  /**
   * Focus camera orbit target on a world (x, y, z) coordinate while preserving viewing direction.
   * @param {number} x
   * @param {number} y
   * @param {number} z
   */
  focusTarget(x, y, z) {
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) return;
    const clampedZ = Math.max(0, z);

    if (this.controls) {
      const offset = this.camera.position.clone().sub(this.controls.target);
      const dist = offset.length();
      if (dist > 45) {
        offset.setLength(28);
      } else if (dist < 8) {
        offset.set(14, -16, 10);
      }
      this.controls.target.set(x, y, clampedZ);
      this.camera.position.copy(this.controls.target).add(offset);
      if (this.camera.position.z < 1.8) {
        this.camera.position.z = 1.8;
      }
      this.controls.update();
    } else {
      this.camera.position.set(x + 14, y - 16, Math.max(8, clampedZ + 10));
      this.camera.lookAt(x, y, clampedZ);
    }
  }

  /**
   * Adjust pixel ratio scaling for rendering performance tier.
   * @param {'full'|'balanced'|'low'} tier
   */
  setPerformanceMode(tier) {
    if (!PERFORMANCE_TIERS[tier]) return;
    this.performanceMode = tier;
    this.resize();
  }

  getScene() {
    return this.scene;
  }

  getCamera() {
    return this.camera;
  }

  getDomElement() {
    return this.domElement;
  }

  resize(explicitWidth, explicitHeight) {
    if (this._disposed) return;
    const width = Number.isFinite(explicitWidth) && explicitWidth > 0 ? explicitWidth : this._getWidth();
    const height = Number.isFinite(explicitHeight) && explicitHeight > 0 ? explicitHeight : this._getHeight();

    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();

    if (this.renderer) {
      this.renderer.setPixelRatio(this._getTargetPixelRatio());
      this.renderer.setSize(width, height, false);
    }
  }

  render() {
    if (this._disposed) return;
    if (this.controls) {
      this.controls.update();
    }
    if (this.renderer && this.scene && this.camera) {
      this.renderer.render(this.scene, this.camera);
    }
  }

  dispose() {
    if (this._disposed) return;
    this._disposed = true;

    if (this.resizeObserver) {
      this.resizeObserver.disconnect();
      this.resizeObserver = null;
    }
    if (this.controls && typeof this.controls.dispose === 'function') {
      this.controls.dispose();
      this.controls = null;
    }
    for (const light of this._lights) {
      if (light.parent) light.parent.remove(light);
      if (typeof light.dispose === 'function') light.dispose();
    }
    this._lights.length = 0;

    if (this.renderer) {
      if (typeof this.renderer.dispose === 'function') {
        this.renderer.dispose();
      }
      if (
        this.domElement &&
        this.domElement.parentNode &&
        this.domElement !== this.container &&
        !this.options.canvas
      ) {
        this.domElement.parentNode.removeChild(this.domElement);
      }
      this.renderer = null;
    }
    this.domElement = null;
  }
}

export default RendererEngine;
