(function () {
  const MODELS = Object.freeze({ none: '', d405: 'D405', d435i: 'D435i', gemini2: 'Gemini 2', uvc32: 'UVC 32×32 · ET-S231' });
  const ASSET_VERSION = '20261231-dm-wrist';
  // Geometry is shared by the solid assembly and its ghost. Dispose each
  // resource once, only after both have been detached.
  function disposeAssemblies(...roots) {
    const resources = new Set();
    roots.filter(Boolean).forEach((root) => {
      if (root.parent) root.parent.remove(root);
      root.traverse((child) => {
        if (child.geometry) resources.add(child.geometry);
        const materials = Array.isArray(child.material) ? child.material : [child.material];
        materials.filter(Boolean).forEach((material) => {
          resources.add(material);
          Object.values(material).forEach((value) => {
            if (value?.isTexture) resources.add(value);
          });
        });
      });
    });
    resources.forEach((resource) => resource.dispose());
  }

  // Finishes local to the wrist attachment. The URDF palette is display RGB.
  const FINISHES = {
    silver: [0.33, 0.48], graphite: [0.38, 0.39], mount_black: [0.57, 0.03],
    fastener: [0.36, 0.63], drive: [0.52, 0.21],
    mask: [0.17, 0.19], barrel: [0.36, 0.22], trim: [0.29, 0.62],
    glass: [0.13, 0.24], projector: [0.17, 0.18], pupil: [0.19, 0.12],
    board: [0.47, 0.08], gold: [0.31, 0.54], ceramic: [0.56, 0.02]
  };

  // STL doesn't carry UVs. Project in the generated panel's local XY plane.
  // Each optical dome has one apex on its axis. Use these to fit the same
  // coating to different lens diameters without duplicating the CAD layout.
  function projectFront(geometry, kind) {
    const lenses = kind === 'glass' || kind === 'projector';
    geometry.computeBoundingBox();
    const { min, max } = geometry.boundingBox;
    const positions = geometry.getAttribute('position');
    const uv = new Float32Array(positions.count * 2);
    const axes = new Set();
    if (lenses) {
      for (let i = 0; i < positions.count; i++) {
        if (positions.getZ(i) === max.z) axes.add(positions.getX(i));
      }
    }
    const spans = Array.from(axes, x => ({ x, radius: 0 }));
    const closest = x => spans.reduce((a, b) => Math.abs(x - a.x) < Math.abs(x - b.x) ? a : b);
    if (lenses) {
      for (let i = 0; i < positions.count; i++) {
        const span = closest(positions.getX(i));
        span.radius = Math.max(span.radius, Math.abs(positions.getY(i)));
      }
    }
    for (let i = 0; i < positions.count; i++) {
      const x = positions.getX(i), y = positions.getY(i);
      if (kind === 'board') {
        // The board axes point right and down as seen from behind the module.
        // Use a blank patch of solder mask on the back and cut edges.
        const front = geometry.attributes.normal.getZ(i) > 0.99;
        uv[2 * i] = front ? (max.x - x) / (max.x - min.x) : 0.5;
        uv[2 * i + 1] = front ? (max.y - y) / (max.y - min.y) : 0.5;
      } else if (lenses) {
        const span = closest(x);
        const dx = (x - span.x) / span.radius, dy = y / span.radius;
        uv[2 * i] = 0.5 + dx * 0.5;
        uv[2 * i + 1] = 0.5 + dy * 0.5;
        // A continuous crown normal prevents the STL's individual facets
        // from breaking up specular highlights. Keep the flat rear unchanged.
        const normals = geometry.attributes.normal;
        if (normals.getZ(i) > 0.5) {
          const slope = 2 * (max.z - min.z) / span.radius;
          const nz = 1 / Math.hypot(slope * dx, slope * dy, 1);
          normals.setXYZ(i, slope * dx * nz, slope * dy * nz, nz);
        }
      } else {
        uv[2 * i] = (x - min.x) / (max.x - min.x);
        uv[2 * i + 1] = (y - min.y) / (max.y - min.y);
      }
    }
    geometry.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
  }

  // Match the print direction of the black PLA brackets. The CAD vertices
  // are in mm, so the 0.2 mm layers stay the same size on all three mounts.
  function projectLayers(geometry) {
    const p = geometry.getAttribute('position');
    const uv = new Float32Array(2 * p.count);
    for (let i = 0; i < p.count; i++) {
      uv[2 * i] = (p.getX(i) + 0.73 * p.getZ(i)) / 6.4;
      uv[2 * i + 1] = p.getY(i) / 6.4;
    }
    geometry.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
  }

  function printLayers() {
    const size = 256;
    const pixels = new Uint8Array(size * size * 4);
    let seed = 601;
    for (let y = 0; y < size; y++) {
      const ridge = Math.cos(y * Math.PI / 4);
      const layer = 5 * Math.sin(Math.floor(y / 8) * 3.7);
      for (let x = 0; x < size; x++) {
        seed = (1664525 * seed + 1013904223) >>> 0;
        const shade = Math.round(215 + layer + 23 * ridge + 12 * (seed / 2147483648 - 1));
        const i = (y * size + x) * 4;
        pixels[i] = pixels[i + 1] = pixels[i + 2] = shade;
        pixels[i + 3] = 255;
      }
    }
    const texture = new THREE.DataTexture(pixels, size, size, THREE.RGBAFormat);
    texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
    texture.magFilter = THREE.LinearFilter;
    texture.minFilter = THREE.LinearMipmapLinearFilter;
    texture.generateMipmaps = true;
    texture.needsUpdate = true;
    return texture;
  }

  function finishCamera(root) {
    const palette = new Map();
    root.traverse(child => {
      if (!child.isMesh) return;
      const source = child.material;
      const kind = source.name?.replace(/^camera_/, '');
      if (!Object.hasOwn(FINISHES, kind)) return;
      if (source.map) {
        projectFront(child.geometry, kind);
        source.map.encoding = THREE.sRGBEncoding;
      }
      if (kind === 'mount_black') projectLayers(child.geometry);
      if (!palette.has(kind)) {
        const [roughness, metalness] = FINISHES[kind];
        const layers = kind === 'mount_black' ? printLayers() : null;
        palette.set(kind, new THREE.MeshStandardMaterial({
          name: source.name, roughness, metalness,
          color: source.map ? 0xffffff : source.color.clone().convertSRGBToLinear(),
          map: source.map || layers, bumpMap: layers, bumpScale: 0.000048,
          side: THREE.DoubleSide
        }));
      }
      child.material = palette.get(kind);
    });
  }

  function loadAssembly(model) {
    return new Promise((resolve, reject) => {
      let assembly;
      let failure;
      const manager = new THREE.LoadingManager();
      manager.onError = (url) => { failure = new Error(`Camera asset failed: ${url}`); };
      manager.onLoad = () => {
        if (failure || !assembly) {
          disposeAssemblies(assembly);
          reject(failure || new Error('Camera URDF did not load'));
        } else {
          resolve(assembly);
        }
      };
      const loader = new URDFLoader(manager);
      // Supply error callbacks for both formats: an incomplete assembly must
      // never replace the previously visible camera.
      loader.loadMeshCb = (url, loadingManager, done) => {
        const onError = (error) => {
          failure = error || new Error(`Camera mesh failed: ${url}`);
          done(null, failure);
        };
        if (/\.dae$/i.test(url)) {
          new THREE.ColladaLoader(loadingManager).load(url, (dae) => {
            // D435 Collada groups bypass URDFLoader's mesh material assignment.
            dae.scene.traverse((child) => {
              if (!child.isMesh) return;
              child.material.name = 'camera_silver';
              if (!child.geometry.getAttribute('normal')) {
                child.geometry.computeVertexNormals();
              }
            });
            done(dae.scene);
          }, undefined, onError);
        } else {
          // The service worker keeps meshes cache-first. Refresh changed
          // parts without refetching the large unmodified vendor housings.
          const changed = url.includes('/details/') || url.endsWith('/uvc32/board.stl');
          new THREE.STLLoader(loadingManager).load(changed ? url + '?v=' + ASSET_VERSION : url, (geometry) => {
            done(new THREE.Mesh(geometry, new THREE.MeshPhongMaterial()));
          }, undefined, onError);
        }
      };
      loader.load(new URL(`models/wrist-cameras/urdf/${model}.urdf?v=${ASSET_VERSION}`, document.baseURI).href,
        (loaded) => { assembly = loaded; }, undefined,
        (error) => { failure = error; });
    });
  }

  class WristCamera {
    constructor(styleRobot, onChange) {
      this.styleRobot = styleRobot;
      this.onChange = onChange;
      this.select = document.getElementById('wrist-camera-model');
      this.status = document.getElementById('wrist-camera-model-status');
      this.panel = document.getElementById('wrist-view');
      this.canvas = document.getElementById('wrist-canvas');
      this.caption = document.getElementById('wrist-caption');
      this.preview = document.getElementById('wrist-preview-check');
      this.client = window.reBotRos;
      this.active = this.requested = this.local = 'none';
      this.revision = 0;
      this.stateTopic = '/rebotarm/mujoco/wrist_camera_model';
      this.imageTopic = '/rebotarm/mujoco/wrist_rgb/image_raw';
      this.live = false;
      this.select.addEventListener('change', () => this.choose(this.select.value));
      this.preview.addEventListener('change', () => this.updatePreview());
      document.getElementById('wrist-close').addEventListener('click', () => {
        this.preview.checked = false;
        this.updatePreview();
      });
      this.client?.subscribe(this.stateTopic, 'std_msgs/msg/String', msg => this.accept(msg.data), { throttleRate: 0 });
      this.client?.addEventListener('status', ({detail}) => {
        if (detail.state !== 'open') this.leaveSimulation();
      });
      window.rebotI18n.onLangChange(() => { this.renderStatus(); this.label(); });
      this.setStatus('wrist.none', 'none');
    }

    attach(robot, ghostRobot) {
      this.wrist = robot.getObjectByName('end_link');
      this.ghostWrist = ghostRobot.getObjectByName('end_link');
      this.select.disabled = !this.wrist || !this.ghostWrist;
      if (this.select.disabled) return this.setStatus('wrist.failed', this.requested);
      this.setModel(this.live ? this.confirmed : this.local);
    }

    // Offline previews never publish. A running DM simulation confirms the
    // installed model and also reports changes made with the viewer's C key.
    choose(model) {
      if (!Object.hasOwn(MODELS, model)) return;
      if (!this.live || !this.client?.connected) return this.setModel(model);
      if (model === this.confirmed && !this.pending) return this.setModel(model);
      this.pending = model;
      this.setStatus('wrist.switching', model);
      const topic = this.stateTopic + '/set';
      this.client.advertise(topic, 'std_msgs/msg/String');
      this.client.publish(topic, {data: model});
      clearTimeout(this.ackTimer);
      this.ackTimer = setTimeout(() => {
        this.pending = null;
        this.select.value = this.confirmed;
        this.setStatus('wrist.unconfirmed', model);
      }, 3000);
    }

    accept(model) {
      if (!Object.hasOwn(MODELS, model) || !this.client?.connected) return;
      clearTimeout(this.freshTimer);
      this.freshTimer = setTimeout(() => this.leaveSimulation(), 4000);
      if (this.pending && this.pending !== model) return;
      const changed = !this.live || this.confirmed !== model || this.pending;
      this.live = true;
      this.confirmed = model;
      this.pending = null;
      clearTimeout(this.ackTimer);
      if (changed && this.wrist) this.setModel(model);
    }

    leaveSimulation() {
      clearTimeout(this.freshTimer);
      clearTimeout(this.ackTimer);
      if (!this.live) return;
      this.live = false;
      this.pending = null;
      if (this.wrist) this.setModel(this.local);
    }

    setStatus(key, model) {
      this.statusKey = key;
      this.statusModel = model;
      this.renderStatus();
    }

    renderStatus() {
      this.status.textContent = window.rebotI18n.t(this.statusKey, {model: MODELS[this.statusModel]});
    }

    label() {
      this.caption.textContent = MODELS[this.active] + ' · ' +
        (this.live ? 'MuJoCo' : window.rebotI18n.t('wrist.preview'));
    }

    async setModel(model) {
      if (!Object.hasOwn(MODELS, model) || !this.wrist) return;
      const revision = ++this.revision;
      this.requested = this.select.value = model;
      this.select.setAttribute('aria-busy', 'true');
      this.panel.hidden = true;
      this.stopImages();
      this.setStatus('wrist.loading', model);
      let next, ghost;
      try {
        if (model !== 'none' && model !== this.active) {
          next = await loadAssembly(model);
          if (revision !== this.revision) return disposeAssemblies(next);
          this.styleRobot(next, false);
          finishCamera(next);
          ghost = next.clone(true);
          this.styleRobot(ghost, true);
          // Use the same TCP-relative optical calibration as the MuJoCo renderer.
          if (!this.calibration) {
            const response = await fetch('/models/wrist-cameras/config/wrist_cameras.json?v=20261231');
            if (!response.ok) throw new Error('Camera calibration did not load');
            this.calibration = await response.json();
          }
          if (revision !== this.revision) return disposeAssemblies(next, ghost);
          const { pos, quat, fovy } = this.calibration[model].camera;
          const camera = new THREE.PerspectiveCamera(fovy, 4 / 3, 0.01, 8);
          camera.position.fromArray(pos);
          camera.quaternion.set(quat[1], quat[2], quat[3], quat[0]);
          next.add(camera);
          this.eye = camera;
        }
        if (model !== this.active) {
          disposeAssemblies(this.assembly, this.ghostAssembly);
          this.assembly = next;
          this.ghostAssembly = ghost;
          if (next) this.wrist.add(next);
          if (ghost) this.ghostWrist.add(ghost);
          if (!next) this.eye = null;
          this.active = model;
        }
        if (!this.live) this.local = model;
        this.setStatus(model === 'none' ? 'wrist.none' : this.live ? 'wrist.synced' : 'wrist.ready', model);
      } catch (error) {
        disposeAssemblies(next, ghost);
        if (revision !== this.revision) return;
        console.warn('Wrist camera assembly failed:', error);
        this.requested = this.select.value = this.active;
        this.setStatus('wrist.failed', model);
      } finally {
        if (revision === this.revision) {
          this.select.setAttribute('aria-busy', 'false');
          this.updatePreview();
        }
      }
    }

    stopImages() {
      if (this.subscribed) this.client.unsubscribe(this.imageTopic);
      this.subscribed = false;
      clearTimeout(this.frameTimer);
      this.canvas.getContext('2d').clearRect(0, 0, this.canvas.width, this.canvas.height);
    }

    updatePreview() {
      this.stopImages();
      this.label();
      const available = this.active !== 'none' && (!this.live || this.confirmed === this.active);
      this.preview.disabled = !available;
      this.panel.hidden = !(available && this.preview.checked);
      if (this.live && !this.panel.hidden) {
        this.subscribed = true;
        const waiting = () => {
          this.canvas.getContext('2d').clearRect(0, 0, this.canvas.width, this.canvas.height);
          this.caption.textContent = MODELS[this.active] + ' · ' + window.rebotI18n.t('wrist.waiting');
        };
        waiting();
        this.client.subscribe(this.imageTopic, 'sensor_msgs/msg/Image', msg => {
          if (!this.subscribed || this.panel.hidden) return;
          this.client.drawCameraImage(this.canvas, msg, (_, status) => {
            if (status !== 'online') return;
            this.label();
            clearTimeout(this.frameTimer);
            this.frameTimer = setTimeout(waiting, 2500);
          });
        }, {throttleRate: 110});
      }
      this.onChange();
    }

    // Reuse the main WebGL context. The regular scene is drawn immediately
    // afterwards, so a preview doesn't allocate another copy of the arm meshes.
    draw(renderer, scene, guides) {
      if (this.live || this.panel.hidden || !this.eye) return;
      const viewport = renderer.getViewport(new THREE.Vector4());
      const ratio = renderer.getPixelRatio();
      const scale = Math.min(1, viewport.z * ratio / 320, viewport.w * ratio / 240);
      if (scale <= 0) return;
      const hidden = [...guides, this.assembly].filter(item => item?.visible);
      try {
        hidden.forEach(item => { item.visible = false; });
        renderer.setViewport(0, 0, 320 * scale / ratio, 240 * scale / ratio);
        renderer.render(scene, this.eye);
        const source = renderer.domElement;
        this.canvas.getContext('2d').drawImage(source, 0, source.height - 240 * scale,
          320 * scale, 240 * scale, 0, 0, this.canvas.width, this.canvas.height);
      } finally {
        renderer.setViewport(viewport);
        hidden.forEach(item => { item.visible = true; });
      }
    }
  }

  window.reBotWristCamera = WristCamera;
})();
