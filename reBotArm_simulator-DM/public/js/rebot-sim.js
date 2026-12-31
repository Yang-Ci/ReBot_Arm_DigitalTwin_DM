(function () {
  // A missing viewer script must not break the independent camera console.
  if (!window.THREE || !window.createJointCallouts || !window.createTcpKinematics ||
      !window.createTcpGizmo) {
    failLoad('Missing 3D viewer dependency');
    return;
  }
  const DEG = Math.PI / 180;
  const t = window.rebotI18n ? window.rebotI18n.t : (k) => k;
  const RAD = 180 / Math.PI;
  const NOMINAL_REACH = 0.65;
  const GRIPPER_COMMAND_MAX = 0.10;
  const GRIPPER_FINGER_TRAVEL_M = GRIPPER_COMMAND_MAX / 2;
  const GRIPPER_ANIMATION_MS = 520;
  const FAKE_GRASP_LOCAL_OFFSET = new THREE.Vector3(-0.032, 0, 0);
  const TABLE_CENTER_X = 0.42;
  const TABLE_WIDTH = 0.60;
  const TABLE_DEPTH = 0.52;
  const TABLE_SURFACE_Y = 0.03;
  const TABLE_THICKNESS = 0.03;
  const MUJOCO_OBJECT_COLORS = Object.freeze({
    red_cube: 'red',
    blue_block: 'blue',
    yellow_cylinder: 'yellow'
  });
  const ROS_TO_THREE_FRAME = new THREE.Quaternion().setFromAxisAngle(
    new THREE.Vector3(1, 0, 0),
    -Math.PI / 2
  );
  const THREE_TO_ROS_FRAME = ROS_TO_THREE_FRAME.clone().invert();

  // Surface response keyed by the canonical URDF <material name>. Colour is
  // always inherited from reBot_Arm_DM.urdf so Web, RViz, and MuJoCo share one
  // palette; this table only describes Web-specific PBR surface response.
  const aluminium = { roughness: 0.36, metalness: 0.78 };
  const motor = { roughness: 0.40, metalness: 0.55 };
  const polymer = { roughness: 0.67, metalness: 0.00 };
  const inlay = { roughness: 0.54, metalness: 0.00 };
  const URDF_FINISH_PARAMS = {
    matte_black: polymer,
    hardware_black: motor,
    base_black: { roughness: 0.38, metalness: 0.65 },
    fastener_steel: { roughness: 0.31, metalness: 0.80 },
    anodized_grey: aluminium,
    seeed_yellow: inlay,
    silver_trim: { roughness: 0.44, metalness: 0.78 },
    gripper_finger_black: polymer,
    gripper_carriage_grey: { roughness: 0.42, metalness: 0.57 },
    gripper_rack_metal: aluminium,
    gripper_seeed_yellow: inlay,
    gripper_hardware_black: motor,
    gripper_base_metal: aluminium
  };

  const jointDefs = [
    { name: 'joint1', label: 'joint.j1', min: -2.8, max: 2.8, home: 0 },
    { name: 'joint2', label: 'joint.j2', min: -3.14, max: 0, home: 0 },
    { name: 'joint3', label: 'joint.j3', min: -3.14, max: 0, home: 0 },
    { name: 'joint4', label: 'joint.j4', min: -1.87, max: 1.57, home: 0 },
    { name: 'joint5', label: 'joint.j5', min: -1.57, max: 1.57, home: 0 },
    { name: 'joint6', label: 'joint.j6', min: -3.14, max: 3.14, home: 0 },
    { name: 'gripper', label: 'joint.gripper', min: 0, max: GRIPPER_COMMAND_MAX, home: 0, unit: 'm' }
 ];

  const armJoints = jointDefs.filter(joint => joint.name !== 'gripper');
  const armNames = armJoints.map(joint => joint.name);
  let kinematics;

  // DM presets use degrees for J1–J6 and millimetres for total opening.
  const presets = {
    ready: { label: 'preset.ready', angles: [0, 0, 0, 0, 0, 0, 0] },
    forward: { label: 'preset.forward', angles: [0, -25, -35, 28, 0, 0, 90] },
    left: { label: 'preset.left', angles: [42, -25, -45, 32, 18, 0, 90] },
    right: { label: 'preset.right', angles: [-42, -25, -45, 32, -18, 0, 20] },
    inspect: { label: 'preset.inspect', angles: [18, -36, -26, -16, 45, 90, 45] },
    fold: { label: 'preset.fold', angles: [0, -88, -118, 78, 0, 0, 0] }
 };
  const PRESET_MIN_DURATION_MS = 1200;
  const PRESET_MAX_DURATION_MS = 6000;
  const PRESET_PEAK_SPEED_RAD_S = 0.55;

  let scene;
  let camera;
  let jointControls;
  const viewCenter = new THREE.Vector3(0.20, 0.15, 0);
  const viewSize = new THREE.Vector2();
  let sceneDirty = true;
  let sceneResizeObserver;
  let renderer;
  let studioMap;
  let controls;
  let robot;
  let robotFrame;
  let ghostRobot;
  let wristCamera;
  const ghostAngles = {};
  let ghostDisplayActive = false;
  let hardwareFeedbackDriven = false;
  let mujocoSceneGroup;
  let envelopeGroup;
  let workspacePlanarReach = NOMINAL_REACH;
  let workspaceVerticalReach = NOMINAL_REACH;
  let targetGhost;
  let tcpMarker;
  let dragErrorLine;
  let animation = null;
  let currentAngles = {};
  let targetAngles = {};
  let moveStartAngles = {};
  let moveStart = 0;
  let moveSource;
  let moveDuration = 900;
  let gripperMotion = null;
  let rosMotionActive = false;
  let dragMode = false;
  let draggingTcp = false;
  let tcpGizmo;
  const tcpOrientation = new THREE.Quaternion();
  const tcpRpy = new THREE.Euler();
  let dragConstraint = null;
  let dragMoved = false;
  let dragPending = false;
  let dragPlane = null;
  const dragGrabOffset = new THREE.Vector3();
  let dragBounds;
  const dragRay = new THREE.Raycaster();
  const dragPointer = new THREE.Vector2();
  let dragTarget = new THREE.Vector3();
  let dragLastTime = 0;
  let dragPointerId = null;
  let dragTargetClamped = false;
  let dragSettling = false;
  let dragSettleStart = 0;
  let dragSettleLastTime = 0;
  // In hardware mode currentAngles is continuously replaced by measured ROS
  // feedback.  Keep the last IK output separately so pointer-up cannot resend
  // a slightly older measured pose as the final command.
  let dragCommandAngles = null;
  const DRAG_SETTLE_TIMEOUT_MS = 1400;
  const DRAG_SETTLE_TARGET_ERROR = 0.002;
  let teachingRecording = false;
  let teachingStart = 0;
  let teachingLastSample = 0;
  let teachingWaypoints = [];
  let teachingPlayback = null;
  let teachingSource = 'web';
  let teachingMode = 'path';
  let hardwareTeachOriginNs = null;
  let hardwareTeachFallbackStart = 0;
  const TEACH_SAMPLE_INTERVAL_MS = 90;
  const TEACH_MIN_TCP_STEP = 0.004;
  const TEACH_REPLAY_SAMPLE_HZ = 30;
  const TEACH_REPLAY_MAX_POINTS = 1500;
  const TEACH_REPLAY_RETURN_SPEED_RAD_S = 1.2;
  const TEACH_ENDPOINT_DURATION_MS = 3000;
 const commandListeners = new Set();
  let carriedObject = null;
  let mujocoPhysicsActive = false;
  let mujocoObjectFeedbackSeen = false;
  let mujocoObjectFeedbackAt = 0;
  const taskObjects = new Map();

  const els = {
    host: document.getElementById('scene-host'),
    cameraDialog: document.getElementById('camera-dialog'),
    loading: document.getElementById('loading-mask'),
    loadingText: document.getElementById('loading-text'),
    status: document.getElementById('load-status'),
    tcp: ['x', 'y', 'z'].map(axis => document.getElementById('tcp-' + axis)),
    reach: document.getElementById('reach-state'),
    dragMarker: document.getElementById('drag-marker'),
    tcpFrame: document.getElementById('tcp-frame'),
    tcpRpy: ['roll', 'pitch', 'yaw'].map(name => document.getElementById('tcp-' + name)),
    dragAction: document.getElementById('drag-action'),
    showGhost: document.getElementById('toggle-ghost'),
    dragHud: document.getElementById('drag-hud'),
    dragStatus: document.getElementById('drag-status'),
    teachRecord: document.getElementById('teach-record'),
    teachHardwareRecord: document.getElementById('teach-hardware-record'),
    teachHardwareMode: document.getElementById('teach-hardware-mode'),
    teachReplay: document.getElementById('teach-replay'),
    teachExport: document.getElementById('teach-export'),
    teachImport: document.getElementById('teach-import'),
    teachImportFile: document.getElementById('teach-import-file'),
    teachClear: document.getElementById('teach-clear'),
    teachStatus: document.getElementById('teach-status'),
    teachExportText: document.getElementById('teach-export-text'),
    joints: document.getElementById('joint-controls'),
    presets: document.getElementById('preset-buttons'),
    customPoses: document.getElementById('custom-poses'),
    planTrajectory: document.getElementById('plan-trajectory'),
    stopPath: document.getElementById('stop-path'),
    toggleDrag: document.getElementById('toggle-drag')
  };

  jointDefs.forEach((joint) => {
    currentAngles[joint.name] = joint.home;
    targetAngles[joint.name] = joint.home;
  });

  init();

  function init() {
    buildControls();
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    } catch (error) {
      failLoad(error, 'load.webgl');
      return;
    }
    setupScene();
    wristCamera = new window.reBotWristCamera(styleRobot, () => invalidateScene(true));
    setupEvents();
    updateTeachingStatus();
    loadRobot().catch(error => failLoad(error));
    animate();
  }

  function buildControls() {
    Object.entries(presets).forEach(([key, preset]) => {
      const button = document.createElement('button');
      button.type = 'button';
      button.dataset.preset = key;
      button.textContent = t(preset.label);
      button.addEventListener('click', () => {
        // Only the explicit Zero button may request hardware homing. A demo
        // sequence or saved pose containing six zeros is still a normal pose.
        if (key === 'ready') {
          let claimed = false;
          emitCommand({ type: 'zero-preset', claim() { claimed = true; } });
          if (claimed) return;
        }
        applyPreset(key);
      });
      els.presets.appendChild(button);
    });

    if (window.createPoseLibrary) {
      window.createPoseLibrary(els.customPoses, jointDefs, () => ({ ...currentAngles }), moveToPreset);
    } else {
      els.customPoses.hidden = true;
    }
    jointControls = window.createJointCallouts(els.joints, jointDefs, editJoint);
  }

  function editJoint(name, value, phase) {
    cancelTcpDrag();
    if (phase === 'input') stopPath();
    setGhostDisplay(false);
    if (hardwareFeedbackDriven) {
      emitCommand({ type: 'joint', name, value, source: 'slider', phase, stamp: performance.now() });
      return;
    }
    setJoint(name, value, true, { source: 'slider', phase });
    syncGhostToRobot();
  }

  // Camera motion and overlays can reuse the directional light's shadow map.
  function invalidateScene(shadows = false) {
    sceneDirty = true;
    if (shadows && renderer) renderer.shadowMap.needsUpdate = true;
  }

  function setupScene() {
    scene = new THREE.Scene();

    camera = new THREE.PerspectiveCamera(46, getAspect(), 0.01, 20);
    resetCamera();

    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(els.host.clientWidth, els.host.clientHeight);
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.autoUpdate = false;
    renderer.shadowMap.needsUpdate = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    renderer.domElement.addEventListener('webglcontextrestored', () => {
      studioMap?.dispose();
      studioMap = makeStudioMap();
      robot?.traverse(child => {
        if (!child.isMesh || !URDF_FINISH_PARAMS[child.material?.name]) return;
        child.material.envMap = studioMap?.texture || null;
        child.material.needsUpdate = true;
      });
      invalidateScene(true);
    });
    // This project ships Three.js r128, which uses outputEncoding. Keep the
    // newer property as a forward-compatible path when the library is updated.
    if ('outputColorSpace' in renderer && THREE.SRGBColorSpace) {
      renderer.outputColorSpace = THREE.SRGBColorSpace;
    } else if (THREE.sRGBEncoding !== undefined) {
      renderer.outputEncoding = THREE.sRGBEncoding;
    }
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 0.98;
    els.host.appendChild(renderer.domElement);

    controls = createOrbit(camera, renderer.domElement, viewCenter);

    robotFrame = new THREE.Group();
    robotFrame.rotation.x = -Math.PI / 2;
    scene.add(robotFrame);

    setupLights();
    createWorkbench();
    createDirectionAxes();
    envelopeGroup = createEnvelope();
    scene.add(envelopeGroup);

    tcpMarker = new THREE.Mesh(
      new THREE.SphereGeometry(0.012, 24, 16),
      new THREE.MeshStandardMaterial({ color: 0x33d6b0, emissive: 0x0a4d3d, emissiveIntensity: 0.9 })
    );
    tcpMarker.visible = false;
    scene.add(tcpMarker);

    targetGhost = new THREE.Mesh(
      new THREE.SphereGeometry(0.018, 28, 18),
      new THREE.MeshBasicMaterial({ color: 0xf2a541, transparent: true, opacity: 0.85 })
    );
    targetGhost.visible = false;
    scene.add(targetGhost);

    dragErrorLine = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
      new THREE.LineBasicMaterial({ color: 0xff6b5f, transparent: true, opacity: 0.82 })
    );
    dragErrorLine.frustumCulled = false;
    dragErrorLine.visible = false;
    scene.add(dragErrorLine);
  }

  // A small local reflection environment gives metal parts broad highlights.
  // Pre-filter it once, only for the arm. The task colours and background
  // remain independent of the model finish.
  function makeStudioMap() {
    if (!THREE.PMREMGenerator || (!renderer.capabilities.isWebGL2 &&
        !renderer.extensions.has('EXT_shader_texture_lod'))) return null;
    const room = new THREE.Scene();
    const panels = new THREE.PlaneGeometry(1, 1);
    const generator = new THREE.PMREMGenerator(renderer);
    function panel(x, y, z, w, h, power, tint) {
      const material = new THREE.MeshBasicMaterial({
        color: new THREE.Color(tint).multiplyScalar(power), side: THREE.DoubleSide
      });
      const light = new THREE.Mesh(panels, material);
      light.position.set(x, y, z);
      light.scale.set(w, h, 1);
      light.lookAt(0, 0, 0);
      room.add(light);
    }
    try {
      // Tall softboxes, a ceiling strip and the return from the worktop.
      panel( 2.7, 1.9,  1.6, 2.4, 4.2, 3.7, 0xfffaf0);
      panel(-2.2, 1.3, -2.5, 1.2, 4.4, 4.2, 0xe5efff);
      panel( 0.1, 3.6, -0.3, 5.0, 2.3, 2.8, 0xffffff);
      panel( 0.0,-2.0,  0.0, 8.0, 8.0, 0.2, 0xe9eef4);
      panel( 0.0, 0.4, -3.6, 4.8, 1.4, 0.9, 0xf2f7ff);
      return generator.fromScene(room, 0.035, 0.1, 15);
    } catch (error) {
      console.warn('Studio reflections unavailable, using direct lighting.', error);
      return null;
    } finally {
      for (const light of room.children) light.material.dispose();
      panels.dispose();
      generator.dispose();
    }
  }

  function setupLights() {
    studioMap = makeStudioMap();
    scene.add(new THREE.HemisphereLight(0xf6f9ff, 0x8c939d, studioMap ? 0.48 : 0.78));
    const key = new THREE.DirectionalLight(0xfffaf3, studioMap ? 1.06 : 1.23);
    key.position.set(1.1, 2.1, -1.45);
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    key.shadow.normalBias = 0.00072;
    key.shadow.bias = -0.00008;
    Object.assign(key.shadow.camera, {
      left: -1.06, right: 1.06, top: 1.06, bottom: -1.06, near: 0.55, far: 4.8
    });
    key.shadow.camera.updateProjectionMatrix();
    scene.add(key);
    const fill = new THREE.DirectionalLight(0xe9f0ff, 0.28);
    fill.position.set(-1.7, 0.8, -0.8);
    scene.add(fill);
    const rim = new THREE.DirectionalLight(0xf5f8ff, 0.56);
    rim.position.set(-0.8, 1.1, 1.8);
    scene.add(rim);
  }

  function createWorkbench() {
    // Fade the 5 cm grid into the background before its outer edges.
    const grid = new THREE.GridHelper(3.6, 72);
    grid.material.dispose();
    grid.material = new THREE.ShaderMaterial({
      transparent: true,
      depthWrite: false,
      vertexShader: `
        varying vec2 ground;
        void main() {
          ground = position.xz;
          gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
        }`,
      fragmentShader: `
        varying vec2 ground;
        void main() {
          float fade = 1.0 - smoothstep(0.32, 1.52, length(ground - vec2(0.15, 0.0)));
          gl_FragColor = vec4(0.46, 0.51, 0.60, 0.19 * fade);
        }`
    });
    scene.add(grid);

    // Ground the base on the transparent stage using the existing key-light map.
    const ground = new THREE.Mesh(
      new THREE.PlaneGeometry(3.6, 3.6),
      new THREE.ShadowMaterial({ color: 0x182235, opacity: 0.18, depthWrite: false })
    );
    ground.rotation.x = -Math.PI / 2;
    ground.position.y = -0.001;
    ground.receiveShadow = true;
    scene.add(ground);

    mujocoSceneGroup = new THREE.Group();
    mujocoSceneGroup.name = 'mujoco-task-scene';

    const table = new THREE.Mesh(
      new THREE.BoxGeometry(TABLE_WIDTH, TABLE_THICKNESS, TABLE_DEPTH),
      new THREE.MeshStandardMaterial({
        color: 0x697181,
        map: createTableTexture(),
        roughness: 0.66,
        metalness: 0.08
      })
    );
    table.name = 'mujoco-task-table';
    table.position.set(TABLE_CENTER_X, TABLE_SURFACE_Y - TABLE_THICKNESS / 2, 0);
    table.castShadow = true;
    table.receiveShadow = true;
    table.userData.collisionKind = 'table';
    mujocoSceneGroup.add(table);

    const tableOutline = new THREE.LineSegments(
      new THREE.EdgesGeometry(table.geometry, 28),
      new THREE.LineBasicMaterial({ color: 0xb9c3c0, transparent: true, opacity: 0.34 })
    );
    tableOutline.position.copy(table.position);
    mujocoSceneGroup.add(tableOutline);
    mujocoSceneGroup.add(createTaskSpace());

    const sceneToggle = document.getElementById('toggle-mujoco-scene');
    mujocoSceneGroup.visible = !sceneToggle || sceneToggle.checked;
    scene.add(mujocoSceneGroup);
  }

  function createTableTexture() {
    const canvas = document.createElement('canvas');
    canvas.width = 192;
    canvas.height = 192;
    const ctx = canvas.getContext('2d');
    const image = ctx.createImageData(canvas.width, canvas.height);
    let seed = 601;
    for (let y = 0; y < canvas.height; y += 1) {
      for (let x = 0; x < canvas.width; x += 1) {
        seed = (seed * 1664525 + 1013904223) >>> 0;
        const grain = ((seed >>> 24) / 255 - 0.5) * 10;
        const streak = Math.sin(y * 0.19) * 1.8;
        const index = (y * canvas.width + x) * 4;
        image.data[index] = clamp(88 + grain + streak, 0, 255);
        image.data[index + 1] = clamp(96 + grain + streak, 0, 255);
        image.data[index + 2] = clamp(93 + grain + streak, 0, 255);
        image.data[index + 3] = 255;
      }
    }
    ctx.putImageData(image, 0, 0);
    const texture = new THREE.CanvasTexture(canvas);
    texture.wrapS = THREE.RepeatWrapping;
    texture.wrapT = THREE.RepeatWrapping;
    texture.repeat.set(2.8, 2.8);
    texture.anisotropy = Math.min(8, renderer.capabilities.getMaxAnisotropy());
    if ('colorSpace' in texture && THREE.SRGBColorSpace) texture.colorSpace = THREE.SRGBColorSpace;
    else if (THREE.sRGBEncoding !== undefined) texture.encoding = THREE.sRGBEncoding;
    return texture;
  }

  function createDirectionAxes() {
    const origin = new THREE.Vector3(0, 0.006, 0);
    scene.add(
      new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), origin, 0.18, 0xef5a4d, 0.035, 0.012),
      new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), origin, 0.18, 0x77c96b, 0.035, 0.012),
      new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), origin, 0.18, 0x5fa8ff, 0.035, 0.012)
    );
  }

  function createEnvelope() {
    const group = new THREE.Group();
    const mainMat = new THREE.LineBasicMaterial({ color: 0x33d6b0, transparent: true, opacity: 0.32 });
    const guideMat = new THREE.LineBasicMaterial({ color: 0x33d6b0, transparent: true, opacity: 0.18 });
    const radius = workspacePlanarReach;
    const heightLimit = workspaceVerticalReach;

    [0, 0.25, 0.5, 0.75, 0.95].forEach((ratio) => {
      const height = heightLimit * ratio;
      const ringRadius = radius * Math.sqrt(Math.max(0, 1 - ratio * ratio));
      group.add(makeCircleLine(ringRadius, height, height === 0 ? mainMat : guideMat));
    });

    for (let i = 0; i < 12; i += 1) {
      group.add(makeVerticalArc(radius, heightLimit, (i / 12) * Math.PI * 2, i % 3 === 0 ? mainMat : guideMat));
    }
    return group;
  }

  function makeCircleLine(radius, y, mat) {
    const points = [];
    for (let i = 0; i <= 128; i++) {
      const a = (i / 128) * Math.PI * 2;
      points.push(new THREE.Vector3(Math.cos(a) * radius, y, Math.sin(a) * radius));
    }
    return new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), mat);
  }

  function makeVerticalArc(radius, heightLimit, yaw, mat) {
    const points = [];
    for (let i = 0; i <= 72; i++) {
      const a = (i / 72) * Math.PI / 2;
      const r = Math.cos(a) * radius;
      const y = Math.sin(a) * heightLimit;
      points.push(new THREE.Vector3(Math.cos(yaw) * r, y, Math.sin(yaw) * r));
    }
    return new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), mat);
  }

  function createTaskSpace() {
    const group = new THREE.Group();
    addZone(group, 'sim.pickZone', 0.42, -0.13, 0x3f9f56, 0.57, 0.24);
    addZone(group, 'sim.placeZone', 0.42, 0.13, 0x777368, 0.57, 0.24);

    const objects = [
      {
        key: 'red',
        label: 'sim.redBlock',
        color: 0xd52b21,
        material: { roughness: 0.25, metalness: 0.03, clearcoat: 0.52, clearcoatRoughness: 0.18 },
        position: [0.34, -0.13, 0.055],
        tableY: 0.055,
        geometry: new THREE.BoxGeometry(0.05, 0.05, 0.05)
      },
      {
        key: 'blue',
        label: 'sim.blueBlock',
        color: 0x008fc5,
        material: { roughness: 0.38, metalness: 0.08, clearcoat: 0.28, clearcoatRoughness: 0.3 },
        position: [0.50, 0.11, 0.048],
        tableY: 0.048,
        geometry: new THREE.BoxGeometry(0.09, 0.036, 0.044)
      },
      {
        key: 'yellow',
        label: 'sim.cylinder',
        color: 0xeeb900,
        material: { roughness: 0.3, metalness: 0.12, clearcoat: 0.42, clearcoatRoughness: 0.22 },
        position: [0.44, -0.02, 0.065],
        tableY: 0.065,
        geometry: new THREE.CylinderGeometry(0.022, 0.022, 0.07, 24)
      }
    ];

    objects.forEach((object) => {
      const item = new THREE.Mesh(
        object.geometry,
        new THREE.MeshPhysicalMaterial({
          color: object.color,
          emissive: object.color,
          emissiveIntensity: 0.035,
          ...object.material
        })
      );
      const [rosX, rosY, rosZ] = object.position;
      item.position.set(rosX, rosZ, -rosY);
      item.castShadow = true;
      item.receiveShadow = true;
      item.userData.clickTarget = true;
      item.userData.targetKind = 'object';
      item.userData.targetLabel = object.label;
      item.userData.targetColor = object.key;
      item.geometry.computeBoundingBox();
      const size = new THREE.Vector3();
      item.geometry.boundingBox.getSize(size);
      item.userData.halfSize = size.multiplyScalar(0.5);
      item.userData.tableY = TABLE_SURFACE_Y + item.userData.halfSize.y;
      item.userData.collisionKind = 'task-object';
      item.userData.restPosition = item.position.clone();
      taskObjects.set(object.key, item);
      group.add(item);

      const outline = new THREE.LineSegments(
        new THREE.EdgesGeometry(object.geometry, 32),
        new THREE.LineBasicMaterial({ color: 0x17201d, transparent: true, opacity: 0.42 })
      );
      outline.renderOrder = 2;
      item.add(outline);
    });
    return group;
  }

  function addZone(group, label, rosX, rosY, color, width, depth) {
    const zone = new THREE.Mesh(
      new THREE.BoxGeometry(width || 0.18, 0.004, depth || 0.18),
      new THREE.MeshStandardMaterial({ color, roughness: 0.76, metalness: 0.025 })
    );
    // Keep the decorative zone almost flush with the table collision surface.
    // Raising it by its full thickness makes correctly resting objects appear
    // to penetrate the zone by roughly 4 mm.
    zone.position.set(rosX, TABLE_SURFACE_Y - 0.002 + 0.0002, -rosY);
    zone.receiveShadow = true;
    zone.userData.clickTarget = true;
    zone.userData.targetKind = 'zone';
    zone.userData.targetLabel = label;
    group.add(zone);

    const border = new THREE.LineSegments(
      new THREE.EdgesGeometry(zone.geometry),
      new THREE.LineBasicMaterial({ color: 0xd8d5c3, transparent: true, opacity: 0.52 })
    );
    border.position.copy(zone.position);
    group.add(border);

  }

  function setGripperTravel(model, command) {
    const travel = command / GRIPPER_COMMAND_MAX * GRIPPER_FINGER_TRAVEL_M;
    // The DM URDF mimics both the opposing rack and pinion from finger_left.
    getJoint(model, 'finger_left')?.setJointValue(travel);
  }

  // Split normals at machined corners while sharing them along curved barrels.
  // This leaves positions, winding and triangle order exactly as supplied.
  function shadeCadEdges(geometry) {
    const source = geometry.index;
    if (!source) return;
    const points = geometry.getAttribute('position');
    const index = source.array;
    const heads = new Int32Array(points.count).fill(-1);
    const next = new Int32Array(index.length);
    const xyz = new Float32Array(index.length * 3);
    const normals = new Float32Array(index.length * 3);
    const faces = new Uint32Array(index.length);
    const threshold = Math.cos(32 * DEG);
    let count = 0;
    const a = new THREE.Vector3(), b = new THREE.Vector3(), c = new THREE.Vector3();
    const ab = new THREE.Vector3(), ac = new THREE.Vector3(), face = new THREE.Vector3();
    function corner(i, p, angle) {
      const key = index[i];
      let j = heads[key];
      while (j !== -1) {
        const x = normals[3*j], y = normals[3*j+1], z = normals[3*j+2];
        const dot = x * face.x + y * face.y + z * face.z;
        if (dot > 0 && dot * dot >= threshold * threshold * (x*x + y*y + z*z)) break;
        j = next[j];
      }
      if (j === -1) {
        j = count++;
        next[j] = heads[key];
        heads[key] = j;
        p.toArray(xyz, 3*j);
      }
      normals[3*j] += face.x * angle;
      normals[3*j+1] += face.y * angle;
      normals[3*j+2] += face.z * angle;
      faces[i] = j;
    }
    for (let i = 0; i < index.length; i += 3) {
      a.fromBufferAttribute(points, index[i]);
      b.fromBufferAttribute(points, index[i+1]);
      c.fromBufferAttribute(points, index[i+2]);
      ab.subVectors(b, a);
      ac.subVectors(c, a);
      const area = face.crossVectors(ab, ac).length();
      // Weight by corner angle, independent of the CAD tessellator's diagonals.
      const dot = ab.dot(ac);
      const alpha = Math.atan2(area, dot);
      const beta = Math.atan2(area, ab.lengthSq() - dot);
      face.normalize();
      corner(i, a, alpha);
      corner(i+1, b, beta);
      corner(i+2, c, Math.max(0, Math.PI - alpha - beta));
    }
    geometry.setIndex(new THREE.BufferAttribute(count <= 65535 ? new Uint16Array(faces) : faces, 1));
    geometry.setAttribute('position', new THREE.BufferAttribute(xyz.slice(0, 3 * count), 3));
    geometry.setAttribute('normal', new THREE.BufferAttribute(normals.slice(0, 3 * count), 3));
    geometry.normalizeNormals();
  }

  function unpackVisuals(buffer, indexed = true) {
    const length = new DataView(buffer).getUint32(0, true);
    const entries = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 4, length)));
    let offset = 4 + Math.ceil(length / 4) * 4;
    const parts = new Map();
    for (const [file, count, size] of entries) {
      const vertices = new Float32Array(buffer, offset, count * 3);
      offset += vertices.byteLength;
      const deltas = new Int32Array(buffer, offset, size);
      offset += deltas.byteLength;
      const indices = count <= 65535 ? new Uint16Array(size) : new Uint32Array(size);
      let vertex = 0;
      for (let i = 0; i < size; i++) {
        vertex += deltas[i];
        if (vertex < 0 || vertex >= count) throw new Error('Invalid mesh index');
        indices[i] = vertex;
      }
      let geometry = new THREE.BufferGeometry();
      // Copy the positions so the source buffer and all deltas can be freed.
      geometry.setAttribute('position', new THREE.BufferAttribute(vertices.slice(), 3));
      geometry.setIndex(new THREE.BufferAttribute(indices, 1));
      if (!indexed) geometry = geometry.toNonIndexed();
      geometry.computeVertexNormals();
      parts.set(file, geometry);
    }
    return parts;
  }

  async function loadRobot() {
    if (typeof URDFLoader === 'undefined') {
      failLoad('URDFLoader is not loaded.');
      return;
    }

    const manager = new THREE.LoadingManager();
    manager.onProgress = (url, loaded, total) => {
      if (els.status.classList.contains('failed')) return;
      els.loadingText.textContent = t('load.progress', { percent: Math.round(loaded / Math.max(total, 1) * 100) });
    };
    manager.onLoad = () => {
      if (!robot) return;
      finishRobotLoad();
    };

    const loader = new URDFLoader(manager);
    try {
      const buffer = await window.reBotVisuals;
      if (buffer) {
        const indexed = renderer.capabilities.isWebGL2 ||
          (renderer.extensions.has('OES_element_index_uint') && renderer.extensions.has('OES_standard_derivatives'));
        const parts = unpackVisuals(buffer, indexed);
        const fallback = loader.loadMeshCb;
        loader.loadMeshCb = (url, loadingManager, done) => {
          const geometry = parts.get(url.split('/').pop());
          if (geometry) done(new THREE.Mesh(geometry));
          else fallback(url, loadingManager, done);
        };
      }
    } catch (err) {
      console.warn('Loading original STL files instead', err);
    } finally {
      delete window.reBotVisuals;
    }
    loader.packages = {
      rebotarm_description: new URL('api', document.baseURI).href,
      rebotarm_bringup: new URL('api', document.baseURI).href
    };

    loader.load(new URL('api/urdf', document.baseURI).href, (loadedRobot) => {
      robot = loadedRobot;
      robotFrame.add(robot);
      // Keep the input controls and the solver on the loaded URDF ranges.
      for (const joint of armJoints) {
        const { lower, upper } = robot.joints[joint.name].limit;
        joint.min = lower;
        joint.max = upper;
      }
      jointControls.attach(robot, tcpLink(robot));
      kinematics = window.createTcpKinematics(robot, tcpLink(robot), armJoints);
    }, undefined, (error) => {
      failLoad(`URDF load failed: ${error && error.message ? error.message : error}`);
    });
  }

  function finishRobotLoad() {
    try {
      styleRobot(robot, false);
      createGhostRobot();
      wristCamera.attach(robot, ghostRobot);
      // ROS feedback can arrive while geometry is still downloading.
      for (const { name } of jointDefs) setJoint(name, currentAngles[name], false, { emit: false });
      estimateWorkspaceEnvelope();
      rebuildEnvelope();
      syncGhostToRobot();
    } catch (error) {
      console.warn('finishRobotLoad partial error:', error);
    }
    invalidateScene(true);
    updateReadyState();
  }

  function estimateWorkspaceEnvelope() {
    if (!robot) return;

    const sample = {};
    let maxPlanar = NOMINAL_REACH;
    let maxVertical = NOMINAL_REACH;

    for (let i = 0; i < 960; i += 1) {
      armJoints.forEach((joint, index) => {
        const t = seededUnit(i + 1, index + 3);
        sample[joint.name] = joint.min + (joint.max - joint.min) * t;
      });
      const pos = kinematics.forward(sample);
      maxPlanar = Math.max(maxPlanar, Math.sqrt(pos.x * pos.x + pos.z * pos.z));
      maxVertical = Math.max(maxVertical, Math.max(0, pos.y));
    }

    workspacePlanarReach = clamp(Math.ceil(maxPlanar * 100) / 100, NOMINAL_REACH, 1.2);
    workspaceVerticalReach = clamp(Math.ceil(maxVertical * 100) / 100, NOMINAL_REACH, 1.2);
  }

  function seededUnit(a, b) {
    const x = Math.sin(a * 12.9898 + b * 78.233) * 43758.5453;
    return x - Math.floor(x);
  }

  function rebuildEnvelope() {
    if (!scene) return;
    const wasVisible = envelopeGroup ? envelopeGroup.visible : true;
    if (envelopeGroup) scene.remove(envelopeGroup);
    envelopeGroup = createEnvelope();
    const toggle = document.getElementById('toggle-envelope');
    envelopeGroup.visible = toggle ? toggle.checked && wasVisible : wasVisible;
    scene.add(envelopeGroup);
  }

  function styleRobot(root, ghost) {
    const materials = new Map();
    const ghostMaterial = ghost && new THREE.MeshStandardMaterial({
      color: 0x33d6b0, roughness: 0.28, metalness: 0.05,
      flatShading: renderer.capabilities.isWebGL2 || renderer.extensions.has('OES_standard_derivatives'),
      transparent: true, opacity: 0.22, side: THREE.DoubleSide
    });
    // Collect the palette before replacing any shared URDF material.
    if (!ghost) root.traverse(child => {
      const source = child.material;
      if (!child.isMesh || !source || !URDF_FINISH_PARAMS[source.name] || materials.has(source.name)) return;
      const color = source.color.clone();
      // The pigmented parts are specified as display colours. Keep the
      // lime out of the filmic shoulder, and retain black on bright faces.
      const finish = URDF_FINISH_PARAMS[source.name];
      if (finish === inlay || finish === polymer) color.convertSRGBToLinear();
      materials.set(source.name, new THREE.MeshStandardMaterial({
        color, name: source.name, flatShading: false,
        envMap: studioMap ? studioMap.texture : null,
        envMapIntensity: finish === inlay ? 0.32 : finish === polymer ? 0.45 : 0.85,
        toneMapped: finish !== inlay,
        shadowSide: THREE.BackSide,
        side: THREE.DoubleSide, ...URDF_FINISH_PARAMS[source.name]
      }));
    });

    root.traverse(child => {
      if (!child.isMesh) return;
      child.castShadow = child.receiveShadow = !ghost;
      if (ghost) {
        child.material = ghostMaterial;
        return;
      }
      const primary = materials.get(child.material?.name);
      if (!primary) return;
      shadeCadEdges(child.geometry);
      child.material = primary;
    });
  }

  function createGhostRobot() {
    if (!robot) return;
    ghostRobot = robot.clone(true);
    styleRobot(ghostRobot, true);
    // URDFLoader shallow-copies mimic references. Preview commands must
    // move the preview's follower without turning the measured robot.
    for (const joint of Object.values(ghostRobot.joints)) {
      joint.mimicJoints = joint.mimicJoints.map(follower => ghostRobot.joints[follower.urdfName]);
    }
    ghostRobot.visible = false;
    robotFrame.add(ghostRobot);
  }

  function setGhostDisplay(active) {
    ghostDisplayActive = Boolean(active);
    if (!active) jointControls.setTargets(null);
    updateGhostVisibility();
  }

  function updateGhostVisibility() {
    if (!ghostRobot) return;
    // TCP dragging normally puts the target exactly on the solid model.
    // Keep the ghost when a preset or measured feedback separates them.
    const visible = ghostDisplayActive && els.showGhost.checked &&
      jointDefs.some(({ name }) => ghostAngles[name] !== currentAngles[name]);
    if (ghostRobot.visible === visible) return;
    ghostRobot.visible = visible;
    invalidateScene();
  }

  function updateReadyState() {
    els.status.classList.remove('failed');
    els.status.classList.add('ready');
    els.status.lastElementChild.dataset.i18n = 'app.ready';
    els.status.lastElementChild.textContent = t('app.ready');
    els.loading.classList.add('hidden');
    window.dispatchEvent(new Event('rebot-model-ready'));
  }

  function failLoad(error, key = 'load.error') {
    console.error('B601-DM model unavailable', error);
    window.dispatchEvent(new CustomEvent('rebot-model-error', { detail: key }));
  }

  function setupEvents() {
    window.addEventListener('resize', resize);
    window.addEventListener('scroll', () => { dragBounds = null; }, { capture: true, passive: true });
    if (window.ResizeObserver) {
      sceneResizeObserver = new ResizeObserver(() => resize());
      sceneResizeObserver.observe(els.host);
    }
    document.getElementById('reset-camera').addEventListener('click', resetCamera);
    document.getElementById('play-path').addEventListener('click', playPath);
    els.stopPath.addEventListener('click', stopActiveMotion);
    if (els.planTrajectory) els.planTrajectory.addEventListener('click', generateTrajectory);
    if (els.toggleDrag) els.toggleDrag.addEventListener('click', toggleDragMode);
    if (els.teachRecord) els.teachRecord.addEventListener('click', toggleTeachingRecord);
    els.teachHardwareMode?.addEventListener('change', () => {
      if (teachingRecording || teachingPlayback) return;
      // A full recording can also be replayed/exported as a single endpoint.
      // Keep its original samples so switching back restores the entire path.
      if (teachingWaypoints.length !== 1) teachingMode = selectedTeachingMode();
      if (els.teachExportText) els.teachExportText.value = '';
      updateTeachingStatus();
    });
    if (els.teachReplay) els.teachReplay.addEventListener('click', replayTeaching);
    if (els.teachExport) els.teachExport.addEventListener('click', exportTeachingWaypoints);
    if (els.teachImport) els.teachImport.addEventListener('click', () => els.teachImportFile?.click());
    if (els.teachImportFile) {
      els.teachImportFile.addEventListener('change', () => {
        const file = els.teachImportFile.files && els.teachImportFile.files[0];
        if (file) importTeachingFile(file);
        els.teachImportFile.value = '';
      });
    }
    if (els.teachClear) els.teachClear.addEventListener('click', clearTeaching);
    tcpGizmo = window.createTcpGizmo(
      document.getElementById('tcp-gizmo'), els.tcpFrame, ROS_TO_THREE_FRAME, () => {
        if (!draggingTcp && !dragSettling) setDragStatus(t('sim.dragHint'));
        invalidateScene();
      });
    if (els.dragMarker) {
      els.dragMarker.addEventListener('pointerdown', startTcpDrag);
      els.dragMarker.addEventListener('lostpointercapture', cancelTcpDrag);
      els.dragMarker.addEventListener('pointermove', event => {
        if (draggingTcp || event.pointerType !== 'mouse') return;
        const rect = dragBounds ??= els.host.getBoundingClientRect();
        tcpGizmo.hover(tcpGizmo.pick(event.clientX - rect.left, event.clientY - rect.top));
      });
      els.dragMarker.addEventListener('pointerleave', () => tcpGizmo.hover(null));
    }
    window.addEventListener('pointermove', moveTcpDrag);
    window.addEventListener('pointerup', endTcpDrag);
    window.addEventListener('pointercancel', cancelTcpDrag);
    window.addEventListener('blur', cancelTcpDrag);

    document.getElementById('toggle-envelope').addEventListener('change', (event) => {
      envelopeGroup.visible = event.target.checked;
      invalidateScene();
    });
    document.getElementById('toggle-mujoco-scene')?.addEventListener('change', (event) => {
      if (mujocoSceneGroup) mujocoSceneGroup.visible = event.target.checked;
      invalidateScene(true);
    });
    els.showGhost.addEventListener('change', updateGhostVisibility);
  }

  function applyPreset(key) {
    const preset = presets[key];
    if (!preset) return;
    const next = {};
    jointDefs.forEach((joint, index) => {
      const raw = preset.angles[index] || 0;
      next[joint.name] = clamp(joint.unit === 'm' ? raw / 1000 : raw * DEG, joint.min, joint.max);
    });
    moveToPreset(next, t(preset.label));
  }

  // Built-in and user poses share one motion path, in radians and metres.
  function moveToPreset(next, label) {
    cancelTcpDrag();
    const transitionDuration = presetTransitionDurationMs(next);
    // When connected feedback drives the robot, show the preset as a target
    // and let measured joint positions move the solid model.
    if (hardwareFeedbackDriven) {
      teachingPlayback = null;
      moveStart = 0;
      targetAngles = { ...next };
      updateGhostTarget(next);
      setGhostDisplay(true);
      emitJointBatch(next, 'preset', label, {
        durationMs: transitionDuration
      });
      return;
    }
    moveToAngles(next, transitionDuration, { source: 'preset', label, emitBatch: true });
  }

  function presetTransitionDurationMs(next) {
    let maxDelta = 0;
    armNames.forEach((name) => {
      const start = Number(currentAngles[name]) || 0;
      const end = Number(next[name]);
      if (Number.isFinite(end)) maxDelta = Math.max(maxDelta, Math.abs(end - start));
    });
    // A smoothstep reaches 1.5x its average speed at mid-trajectory.
    return clamp(
      (1.5 * maxDelta / PRESET_PEAK_SPEED_RAD_S) * 1000,
      PRESET_MIN_DURATION_MS,
      PRESET_MAX_DURATION_MS
    );
  }

  function setJoint(name, rad, fromUser, options) {
    const def = jointDefs.find((item) => item.name === name);
    if (!def) return;
    const value = clamp(rad, def.min, def.max);
    if (currentAngles[name] !== value) invalidateScene(true);
    currentAngles[name] = value;

    if (name === 'gripper') setGripperTravel(robot, value);

    const joint = getJoint(robot, name);
    if (joint) {
      if (typeof joint.setJointValue === 'function') {
        joint.setJointValue(value);
      } else if (typeof joint.setAngle === 'function') {
        joint.setAngle(value);
      }
    }

    jointControls.update(name, value, fromUser);

    const source = options && options.source ? options.source : (fromUser ? 'user' : 'sim');
    if (source !== 'ros' && !(options && options.emit === false)) {
      emitCommand({
        type: 'joint',
        name,
        value,
        source,
        phase: options && options.phase ? options.phase : 'commit',
        stamp: performance.now()
      });
    }
  }

  function setGhostJoint(name, rad) {
    if (ghostAngles[name] === rad) return;
    ghostAngles[name] = rad;
    if (ghostRobot.visible) invalidateScene();
    if (name === 'gripper') {
      setGripperTravel(ghostRobot, rad);
      return;
    }
    const joint = getJoint(ghostRobot, name);
    if (!joint) return;
    if (typeof joint.setJointValue === 'function') {
      joint.setJointValue(rad);
    } else if (typeof joint.setAngle === 'function') {
      joint.setAngle(rad);
    }
  }

  function getJoint(root, name) {
    if (!root) return null;
    if (root.joints && root.joints[name]) return root.joints[name];
    return root.getObjectByName(name);
  }

  function moveToAngles(nextAngles, duration, options) {
    teachingPlayback = null;
    moveStartAngles = { ...currentAngles };
    targetAngles = { ...nextAngles };
    moveStart = performance.now();
    moveSource = options?.source;
    moveDuration = Math.max(duration || 850, 1);
    updateGhostTarget(nextAngles);
    setGhostDisplay(true);
    if (options && options.emitBatch) {
      emitJointBatch(nextAngles, options.source || 'trajectory-target', options.label || '', {
        durationMs: moveDuration
      });
    }
  }

  function updateMotion(now) {
    if (!moveStart) return;
    const t = clamp((now - moveStart) / moveDuration, 0, 1);
    const eased = t * t * (3 - 2 * t);
    jointDefs.forEach((joint) => {
      const start = moveStartAngles[joint.name] ?? currentAngles[joint.name];
      const end = targetAngles[joint.name] ?? start;
      setJoint(joint.name, start + (end - start) * eased, false, { source: 'trajectory', emit: false });
    });
    if (t >= 1) {
      moveStart = 0;
      setGhostDisplay(false);
    }
  }

  function updateGhostTarget(angles) {
    jointControls.setTargets(angles);
    if (!ghostRobot) return;
    jointDefs.forEach((joint) => setGhostJoint(joint.name, angles[joint.name] ?? 0));

    const pos = getTcpPosition(ghostRobot);
    if (pos) {
      targetGhost.position.copy(pos);
      targetGhost.userData.active = true;
      targetGhost.visible = false;
    }
  }

  function syncGhostToRobot() {
    if (!ghostRobot) return;
    jointDefs.forEach((joint) => setGhostJoint(joint.name, currentAngles[joint.name] ?? 0));
  }

  function generateTrajectory() {
    if (!robot || hasActiveMotion()) return;
    cancelTcpDrag();
    setGhostDisplay(false);
    // Snapshot the six arm joints before the first return-to-zero frame.
    const joints = Object.fromEntries(armNames.map(name => [name, currentAngles[name]]));
    emitCommand({
      type: 'execute-current-pose',
      joints,
      source: 'current-pose-command',
      label: t('adv.plan'),
      stamp: performance.now()
    });
  }

  function toggleDragMode() {
    dragMode = !dragMode;
    cancelTcpDrag();
    setGhostDisplay(false);

    els.toggleDrag?.setAttribute('aria-pressed', String(dragMode));
    els.tcpFrame.hidden = !dragMode;
    if (els.dragMarker) {
      els.dragMarker.classList.toggle('active', dragMode);
      els.dragMarker.classList.remove('dragging');
      if (!dragMode) els.dragMarker.style.display = 'none';
    }
    if (els.dragHud) {
      els.dragHud.classList.toggle('active', dragMode);
    }

    const pos = getTcpPosition(robot);
    if (pos) {
      dragTarget.copy(pos);
      showTargetGhost(pos);
    }
    invalidateScene();
    setDragStatus(dragMode ? t('sim.dragHint') : t('app.dragDisabled'));
  }

  function startTcpDrag(event) {
    if (!dragMode || !robot || draggingTcp || teachingPlayback || event.button !== 0 || event.isPrimary === false) return;
    event.preventDefault();
    event.stopPropagation();
    dragBounds = els.host.getBoundingClientRect();
    const handle = tcpGizmo.pick(event.clientX - dragBounds.left, event.clientY - dragBounds.top);
    // Preset/replay feedback animation may still own the solid robot even
    // after its ghost appears to have settled.  Give the ROS UI a synchronous
    // handoff point before the IK solver starts changing currentAngles.
    emitCommand({
      type: 'tcp-drag-start',
      source: 'tcp-drag',
      stamp: performance.now()
    });
    draggingTcp = true;
    dragMoved = false;
    dragPending = false;
    setGhostDisplay(true);
    dragSettling = false;
    dragTargetClamped = false;
    stopPath();
    moveStart = 0;
    dragPointerId = event.pointerId;
    dragLastTime = performance.now();
    dragCommandAngles = { ...currentAngles };
    const handoffTcp = getTcpPosition(robot);
    if (handoffTcp) {
      // Re-anchor an already-enabled TCP teaching session at the current
      // post-preset feedback pose.  The old dragTarget belongs to the previous
      // drag and must not become an implicit command on pointer-down.
      dragTarget.copy(handoffTcp);
      showTargetGhost(handoffTcp, false);
    }
    dragConstraint = null;
    if (handle && handoffTcp) {
      tcpLink(robot).getWorldQuaternion(tcpOrientation);
      updateDragMarker();
      dragConstraint = tcpGizmo.start(handle, event.clientX - dragBounds.left, event.clientY - dragBounds.top,
        handoffTcp, tcpOrientation);
    }
    dragPlane = dragConstraint ? null : createDragPlane();
    if (dragPlane) {
      const grab = screenToDragPlane(event.clientX, event.clientY, dragPlane);
      dragGrabOffset.copy(dragTarget).sub(grab || dragTarget);
    }
    setDragStatus(dragConstraint
      ? t(dragConstraint.kind === 'move' ? 'sim.slideAxis' : 'sim.turnAxis', { axis: dragConstraint.name })
      : t('app.dragTcp'));
    invalidateScene();
    recordTeachingWaypoint(true);
    if (els.dragMarker) {
      els.dragMarker.classList.add('dragging');
      els.dragMarker.setPointerCapture(event.pointerId);
    }
    // Wait for a real pointermove before solving IK.  Calling moveTcpDrag on
    // pointer-down uses screen coordinates captured before the preset-feedback
    // handoff and can create one false jump.
  }

  function advanceDrag(dt, source, constraint) {
    if (!kinematics) return null;
    const result = kinematics.step(dragCommandAngles || currentAngles, dragTarget, dt, constraint?.orientation, constraint?.kind === 'rotate');
    emitCommand({ type: 'tcp-target', target_ros: threeToRos(dragTarget) });
    // The ROS bridge throttles input per joint. Only publish the final
    // substep so a slow frame cannot leave the bridge on the first sample.
    if (hardwareFeedbackDriven) {
      if (!result.angles) return result;
      dragCommandAngles = { ...currentAngles, ...result.angles };
      updateGhostTarget(dragCommandAngles);
      setGhostDisplay(true);
      for (const name of armNames) {
        emitCommand({ type: 'joint', name, value: result.angles[name], phase: 'input', source });
      }
      recordTeachingWaypoint(false);
      return result;
    }
    if (result.angles) {
      const options = { source, emit: true, phase: 'input' };
      for (const name of armNames) setJoint(name, result.angles[name], false, options);
    }
    dragCommandAngles = { ...currentAngles };
    syncGhostToRobot();
    recordTeachingWaypoint(false);
    return result;
  }

  function moveTcpDrag(event) {
    if (!draggingTcp || event.pointerId !== dragPointerId || !robot) return;
    const now = performance.now();
    if (dragConstraint) {
      const rect = dragBounds ??= els.host.getBoundingClientRect();
      dragConstraint.move(event.clientX - rect.left, event.clientY - rect.top);
      const { position, start, kind } = dragConstraint;
      dragTarget.copy(position);
      dragTargetClamped = kind === 'move' && clampToWorkspaceEnvelope(position).clamped;
      if (dragTargetClamped) {
        // Stop at the workspace boundary along the selected axis. A radial
        // projection onto the envelope would move the other two coordinates.
        let lo = 0, hi = 1;
        for (let i = 0; i < 16; i++) {
          const mid = (lo + hi) / 2;
          if (clampToWorkspaceEnvelope(dragTarget.lerpVectors(start, position, mid)).clamped) hi = mid;
          else lo = mid;
        }
        dragTarget.lerpVectors(start, position, lo);
      }
      dragPending = true;
      dragSettleStart = now;
    } else {
      const hit = screenToDragPlane(event.clientX, event.clientY, dragPlane);
      if (!hit) return;
      const boundedTarget = clampToWorkspaceEnvelope(hit.add(dragGrabOffset));
      dragTarget.copy(boundedTarget.point);
      dragTargetClamped = boundedTarget.clamped;
      const dt = Math.min(0.05, Math.max(0.012, (now - dragLastTime) / 1000 || 0.016));
      dragLastTime = now;
      const result = advanceDrag(dt, 'drag');
      if (result) setDragStatus((dragTargetClamped ? t('sim.edgeSnap') : '') +
        t('sim.errorMm', { mm: (result.error * 1000).toFixed(1) }));
    }
    dragMoved = true;
    showTargetGhost(dragTarget, dragTargetClamped);
    invalidateScene();
  }

  function releaseDragPointer() {
    const id = dragPointerId;
    draggingTcp = false;
    dragPointerId = null;
    dragPlane = null;
    dragPending = false;
    tcpGizmo.release();
    els.dragMarker.classList.remove('dragging');
    if (id !== null && els.dragMarker.hasPointerCapture(id)) els.dragMarker.releasePointerCapture(id);
  }

  function cancelTcpDrag(event) {
    if (event?.pointerId != null && event.pointerId !== dragPointerId) return;
    if (!draggingTcp && !dragSettling) return;
    releaseDragPointer();
    dragSettling = false;
    dragTargetClamped = false;
    dragConstraint = null;
    dragCommandAngles = null;
    setGhostDisplay(false);
    setDragStatus(t('sim.dragHint'));
    invalidateScene();
  }

  function endTcpDrag(event) {
    if (!draggingTcp || event.pointerId !== dragPointerId) return;
    if (!dragMoved) {
      cancelTcpDrag();
      return;
    }
    releaseDragPointer();
    invalidateScene();
    const result = kinematics.step(dragCommandAngles || currentAngles, dragTarget, 0, dragConstraint?.orientation);
    if (!dragReached(result)) {
      dragSettling = true;
      dragSettleStart = performance.now();
      dragSettleLastTime = dragSettleStart;
      showDragProgress(result, 'settling');
      return;
    }
    finishDrag(result);
  }

  function updateDragMarker() {
    if (!dragMode || !els.dragMarker || !camera || !robot) return;
    // The full-size scene host and marker share the viewport's origin. Read
    // the renderer's CSS size without forcing layout after updating the HUD.
    const pos = (draggingTcp || dragSettling) ? dragTarget : tcpMarker.position;
    renderer.getSize(viewSize);
    const projected = pos.clone().project(camera);
    const x = ((projected.x + 1) / 2) * viewSize.x;
    const y = ((1 - projected.y) / 2) * viewSize.y;
    const visible = projected.z >= -1 && projected.z <= 1;
    els.dragMarker.style.display = visible ? 'block' : 'none';
    if (!visible) return;
    els.dragMarker.style.transform = `translate3d(${x}px, ${y}px, 0)`;
    tcpGizmo.layout(camera, viewSize, pos, dragConstraint?.orientation || tcpOrientation, x, y);
  }

  function dragReached(result) {
    return result.reached || (!dragConstraint && result.error <= DRAG_SETTLE_TARGET_ERROR);
  }

  function showDragProgress(result, phase) {
    const mm = (result.error * 1000).toFixed(1);
    if (!dragConstraint) {
      const key = phase === 'done' ? 'sim.doneMm' : phase === 'limited' ? 'sim.bestEffortMm' : 'sim.converging';
      setDragStatus(t(key, { mm }));
      return;
    }
    const { kind, name, amount, start } = dragConstraint;
    const turn = kind === 'rotate';
    const value = turn ? amount * RAD : Math.sign(amount) * start.distanceTo(dragTarget) * 1000;
    const delta = (turn ? 'R' : '') + name + ' ' + (value > 0 ? '+' : '') + value.toFixed(1) + (turn ? '°' : ' mm');
    const limited = phase === 'limited' || dragTargetClamped;
    const label = limited ? t('sim.poseLimited') : phase === 'done' ? t('sim.poseReached') :
      phase === 'settling' ? t('sim.poseMoving') : delta;
    const error = t('sim.poseError', { mm, deg: (result.angleError * RAD).toFixed(1) });
    setDragStatus(error, label, limited);
  }

  function finishDrag(result) {
    showDragProgress(result, dragReached(result) ? 'done' : 'limited');
    dragSettling = false;
    dragTargetClamped = false;
    dragConstraint = null;
    recordTeachingWaypoint(true);
    commitTcpDragTarget();
    setGhostDisplay(false);
    invalidateScene();
  }

  function updateDragSettling(now) {
    if (!dragMode || !robot) return;
    // Move towards an axis/rotation target once per frame, even if the
    // pointer pauses. A high polling-rate mouse must not speed up the arm.
    if (draggingTcp && dragPending) {
      const dt = clamp((now - dragLastTime) / 1000, 0, 0.05);
      if (!dt) return;
      dragLastTime = now;
      const result = advanceDrag(dt, 'drag', dragConstraint);
      const stalled = result.blocked || (now - dragSettleStart >= DRAG_SETTLE_TIMEOUT_MS && !result.reached);
      dragPending = !result.reached && !stalled;
      showDragProgress(result, stalled ? 'limited' : 'input');
      invalidateScene();
      return;
    }
    if (!dragSettling || draggingTcp) return;
    const dt = clamp((now - dragSettleLastTime) / 1000, dragConstraint ? 0 : 0.012, 0.05);
    if (!dt) return;
    dragSettleLastTime = now;
    const result = advanceDrag(dt, 'drag-settle', dragConstraint);
    if (result.blocked || dragReached(result) || now - dragSettleStart >= DRAG_SETTLE_TIMEOUT_MS) finishDrag(result);
    else showDragProgress(result, 'settling');
    invalidateScene();
  }

  function createDragPlane() {
    const tcp = getTcpPosition(robot) || new THREE.Vector3();
    const normal = new THREE.Vector3();
    camera.getWorldDirection(normal);
    return new THREE.Plane().setFromNormalAndCoplanarPoint(normal, tcp);
  }

  function commitTcpDragTarget() {
    const finalAngles = dragCommandAngles
      ? { ...dragCommandAngles }
      : { ...currentAngles };
    // TCP IK only controls the arm.  Re-sending the measured gripper value on
    // pointer-up can wake the J7 stream even though the user never touched it.
    delete finalAngles.gripper;
    emitJointBatch(finalAngles, 'tcp-drag-commit', 'TCP 拖拽', {
      // All intermediate commands have already been streamed.  This batch is
      // only the exact final endpoint; after publishing it, the solid model
      // must stay on measured feedback and the target ghost must not re-open.
      handoffToFeedback: hardwareFeedbackDriven
    });
    dragCommandAngles = null;
  }

  function screenToDragPlane(clientX, clientY, plane) {
    const rect = dragBounds ??= els.host.getBoundingClientRect();
    if (!rect.width || !rect.height) return null;
    dragPointer.set(
      ((clientX - rect.left) / rect.width) * 2 - 1,
      -((clientY - rect.top) / rect.height) * 2 + 1
    );
    dragRay.setFromCamera(dragPointer, camera);
    const hit = new THREE.Vector3();
    return dragRay.ray.intersectPlane(plane, hit);
  }

  function clampToWorkspaceEnvelope(pos) {
    const point = pos.clone();
    let clamped = false;
    const radius = Math.max(workspacePlanarReach, 0.05);
    const heightLimit = Math.max(workspaceVerticalReach, 0.05);

    if (point.y < 0) {
      point.y = 0;
      clamped = true;
    } else if (point.y > heightLimit) {
      point.y = heightLimit;
      clamped = true;
    }

    const verticalRatio = clamp(point.y / heightLimit, 0, 1);
    const planarLimit = Math.max(0.03, radius * Math.sqrt(Math.max(0, 1 - verticalRatio * verticalRatio)));
    const planar = Math.sqrt(point.x * point.x + point.z * point.z);
    if (planar > planarLimit) {
      const scale = planarLimit / planar;
      point.x *= scale;
      point.z *= scale;
      clamped = true;
    }

    return { point, clamped };
  }

  function updateDragErrorLine() {
    if (!dragErrorLine || !robot) return;
    const active = dragMode && (draggingTcp || dragSettling || dragTargetClamped);
    if (!active) {
      dragErrorLine.visible = false;
      return;
    }

    const tcp = tcpMarker.position;
    const error = tcp.distanceTo(dragTarget);
    if (error < 0.001) {
      dragErrorLine.visible = false;
      return;
    }

    const vertices = dragErrorLine.geometry.attributes.position;
    vertices.setXYZ(0, tcp.x, tcp.y, tcp.z);
    vertices.setXYZ(1, dragTarget.x, dragTarget.y, dragTarget.z);
    vertices.needsUpdate = true;
    dragErrorLine.material.opacity = clamp(error / 0.08, 0.28, 0.9);
    dragErrorLine.visible = true;
  }

  function showTargetGhost(pos, clamped) {
    if (!targetGhost || !pos) return;
    targetGhost.position.copy(pos);
    targetGhost.userData.active = true;
    targetGhost.userData.clamped = !!clamped;
    if (targetGhost.material && targetGhost.material.color) {
      targetGhost.material.color.set(clamped ? 0xff6b5f : 0xf2a541);
      targetGhost.material.opacity = clamped ? 0.95 : 0.85;
    }
    targetGhost.visible = false;
  }

  function setDragStatus(text, action = '', limited = false) {
    if (els.dragAction.textContent !== action) els.dragAction.textContent = action;
    els.dragHud.classList.toggle('limited', limited);
    if (els.dragStatus && els.dragStatus.textContent !== text) els.dragStatus.textContent = text;
  }

  let hardwareTeachLastStatusAt = 0;

  function selectedTeachingMode() {
    return els.teachHardwareMode?.value === 'endpoint' ? 'endpoint' : 'path';
  }

  function selectedTeachingPoints() {
    return teachingMode === 'endpoint' ? teachingWaypoints.slice(-1) : teachingWaypoints;
  }

  function beginHardwareTeaching() {
    if (teachingPlayback) {
      updateTeachingStatus('回放中，请先停止或等待完成');
      return false;
    }
    stopPath();
    moveStart = 0;
    gripperMotion = null;
    teachingRecording = true;
    teachingSource = 'hardware';
    teachingMode = selectedTeachingMode();
    teachingWaypoints = [];
    hardwareTeachOriginNs = null;
    hardwareTeachFallbackStart = performance.now();
    hardwareTeachLastStatusAt = 0;
    if (els.teachExportText) els.teachExportText.value = '';
    updateTeachingStatus();
    return true;
  }

  function appendHardwareTeachingSample(joints, stamp, gripperPosition) {
    if (!teachingRecording || teachingSource !== 'hardware') return false;
    const sample = {};
    armNames.forEach((name) => {
      const value = Number(joints && joints[name]);
      if (Number.isFinite(value)) sample[name] = value;
    });
    if (Object.keys(sample).length !== armNames.length) return false;
    const gripper = gripperPosition == null ? NaN : Number(gripperPosition);
    if (Number.isFinite(gripper)) sample.gripper = clamp(gripper, 0, GRIPPER_COMMAND_MAX);

    const fallbackElapsedMs = Math.max(0, performance.now() - hardwareTeachFallbackStart);
    const stampNs = rosStampToNs(stamp);
    let elapsedMs = fallbackElapsedMs;
    let rosStamp = null;
    if (stampNs !== null) {
      if (hardwareTeachOriginNs === null) hardwareTeachOriginNs = stampNs;
      const deltaNs = stampNs - hardwareTeachOriginNs;
      if (deltaNs >= 0n) {
        const stampElapsedMs = nanosecondsToMilliseconds(deltaNs);
        const allowedClockDriftMs = Math.max(250, fallbackElapsedMs * 0.25);
        if (Math.abs(stampElapsedMs - fallbackElapsedMs) <= allowedClockDriftMs) {
          elapsedMs = stampElapsedMs;
          rosStamp = nsToRosStamp(stampNs);
        }
      }
    }

    const point = {
      t: elapsedMs,
      joints: sample,
      source: 'hardware',
      raw: true,
      stamp: rosStamp
    };
    const previous = teachingWaypoints[teachingWaypoints.length - 1];
    const sameSourceStamp = previous
      && rosStamp
      && previous.stamp
      && rosStamp.sec === previous.stamp.sec
      && rosStamp.nanosec === previous.stamp.nanosec;
    if (teachingMode === 'endpoint') {
      teachingWaypoints = [point];
    } else if (sameSourceStamp) {
      teachingWaypoints[teachingWaypoints.length - 1] = point;
    } else {
      teachingWaypoints.push(point);
    }

    const now = performance.now();
    if (now - hardwareTeachLastStatusAt >= 120) {
      hardwareTeachLastStatusAt = now;
      updateTeachingStatus();
    }
    return true;
  }

  function endHardwareTeaching() {
    if (!teachingRecording || teachingSource !== 'hardware') return;
    teachingRecording = false;
    updateTeachingStatus();
  }

  function rosStampToNs(stamp) {
    const sec = Number(stamp && stamp.sec);
    const nanosec = Number(stamp && stamp.nanosec);
    if (!Number.isInteger(sec) || !Number.isInteger(nanosec) || sec < 0 || nanosec < 0 || nanosec > 999999999) return null;
    return BigInt(sec) * 1000000000n + BigInt(nanosec);
  }

  function nsToRosStamp(ns) {
    const sec = ns / 1000000000n;
    const nanosec = ns % 1000000000n;
    return { sec: Number(sec), nanosec: Number(nanosec) };
  }

  function nanosecondsToMilliseconds(ns) {
    const wholeMilliseconds = ns / 1000000n;
    const fractionalNanoseconds = ns % 1000000n;
    return Number(wholeMilliseconds) + Number(fractionalNanoseconds) / 1e6;
  }

  function toggleTeachingRecord() {
    if (teachingPlayback) {
      updateTeachingStatus('回放中，请先停止或等待完成');
      return;
    }
    if (teachingRecording && teachingSource === 'hardware') {
      // Both visible stop-recording buttons must finish the hardware session
      // through the ROS controller, which stops gravity compensation and homes.
      window.dispatchEvent(new CustomEvent('rebot-hardware-teach-finish'));
      return;
    }
    if (teachingRecording) {
      // Capture the release/final pose while recording is still active.
      recordTeachingWaypoint(true);
      teachingRecording = false;
    } else {
      teachingWaypoints = [];
      teachingSource = 'web';
      teachingMode = selectedTeachingMode();
      hardwareTeachOriginNs = null;
      teachingStart = performance.now();
      teachingLastSample = 0;
      teachingPlayback = null;
      teachingRecording = true;
      if (!dragMode) toggleDragMode();
      recordTeachingWaypoint(true);
      if (els.teachExportText) els.teachExportText.value = '';
    }
    updateTeachingStatus();
  }

  function recordTeachingWaypoint(force) {
    if (!teachingRecording || teachingSource !== 'web' || !robot) return;
    const now = performance.now();
    if (!force && now - teachingLastSample < TEACH_SAMPLE_INTERVAL_MS) return;

    const tcp = getTcpPosition(robot);
    if (!tcp) return;
    const last = teachingWaypoints[teachingWaypoints.length - 1];
    // A rotation can keep the TCP in place. Preserve the turn in the same
    // joint waypoint format, including intermediate samples and reversals.
    if (!force && last?.tcp && new THREE.Vector3(last.tcp.x, last.tcp.y, last.tcp.z).distanceTo(tcp) < TEACH_MIN_TCP_STEP &&
        !armNames.some(name => Math.abs(currentAngles[name] - last.joints[name]) >= DEG)) {
      return;
    }

    teachingLastSample = now;
    const ros = threeToRos(tcp);
    const point = {
      t: teachingMode === 'endpoint' ? 0 : Math.max(0, now - teachingStart),
      joints: { ...currentAngles },
      source: 'web',
      tcp: { x: tcp.x, y: tcp.y, z: tcp.z },
      tcp_ros: { x: ros.x, y: ros.y, z: ros.z }
    };
    if (teachingMode === 'endpoint') teachingWaypoints[0] = point;
    else teachingWaypoints.push(point);
    updateTeachingStatus();
  }

  function replayTeaching() {
    if (teachingPlayback) {
      updateTeachingStatus('回放中，请先停止或等待完成');
      return;
    }
    if (teachingRecording) {
      updateTeachingStatus('录制中不能回放，请先停止录制');
      return;
    }
    if (!teachingWaypoints.length || !robot) {
      updateTeachingStatus('没有可回放的 waypoint');
      return;
    }
    cancelTcpDrag();
    teachingRecording = false;
    stopPath();
    moveStart = 0;
    const replayPoints = prepareTeachingReplay(selectedTeachingPoints());
    const playback = {
      points: replayPoints,
      index: 0,
      startedAt: performance.now(),
      startAngles: { ...currentAngles },
      rosControlled: false,
      feedbackDriven: false,
      smoothed: true
    };
    teachingPlayback = playback;
    let claimedByController = false;
    emitCommand({
      type: 'teaching-replay',
      mode: teachingMode,
      waypoints: replayPoints,
      claim(options) {
        claimedByController = true;
        playback.rosControlled = true;
        playback.feedbackDriven = Boolean(options && options.feedbackDriven);
        updateTeachingStatus('示教轨迹已交给 ROS 执行');
      },
      complete(success, message) {
        if (teachingPlayback !== playback) return;
        playback.complete = true;
        if (playback.feedbackDriven || !success) teachingPlayback = null;
        updateTeachingStatus(
          message || (success ? '真机示教回放完成' : '真机示教回放失败')
        );
      },
      stamp: performance.now()
    });
    updateTeachingStatus(
      claimedByController ? '正在同步回放网页动画和真机轨迹' : '正在回放示教轨迹'
    );
  }

  function stopTeachingReplay() {
    if (!teachingPlayback) return;
    teachingPlayback = null;
    updateTeachingStatus('示教回放已停止');
  }

  function prepareTeachingReplay(sourcePoints) {
    const source = sourcePoints
      .filter((point) => point && point.joints)
      .map((point) => ({
        t: Number(point.t) || 0,
        joints: { ...point.joints },
        tcp: point.tcp ? { ...point.tcp } : null,
        tcp_ros: point.tcp_ros ? { ...point.tcp_ros } : null,
        raw: Boolean(point.raw),
        source: point.source,
        stamp: point.stamp ? { ...point.stamp } : null,
        time_from_start: point.time_from_start ? { ...point.time_from_start } : null
      }));
    if (teachingMode === 'endpoint') {
      if (!source.length) return source;
      const endpoint = source[source.length - 1];
      return [{
        ...endpoint,
        t: TEACH_ENDPOINT_DURATION_MS,
        stamp: null,
        time_from_start: null
      }];
    }
    if (source.length < 2) return source;

    const hasRecordedGripper = source.some((point) =>
      Number.isFinite(Number(point.joints.gripper))
    );
    if (hasRecordedGripper) {
      const firstGripper = source.find((point) =>
        Number.isFinite(Number(point.joints.gripper))
      ).joints.gripper;
      let heldGripper = Number(firstGripper);
      source.forEach((point) => {
        const value = Number(point.joints.gripper);
        if (Number.isFinite(value)) heldGripper = value;
        point.joints.gripper = heldGripper;
      });
    }
    const names = [
      ...armNames,
      ...(hasRecordedGripper ? ['gripper'] : [])
    ];

    const raw = source.every(point => point.raw || point.source === 'hardware');
    const firstTime = source[0].t;
    source.forEach((point, index) => {
      const earliest = index ? source[index - 1].t + (raw ? 0 : 1) : 0;
      point.t = Math.max(earliest, point.t - firstTime);
    });

    // Smooth sparse web waypoints before cubic interpolation. Encoder data
    // needs uniform time spacing before the same symmetric filter is applied.
    const points = raw ? source : smoothTeachingPoints(source, names);
    const sample = raw ? interpolateTeachingPoint : sampleTeachingSegment;
    const duration = Math.max(1, points[points.length - 1].t);
    const intervals = Math.min(
      TEACH_REPLAY_MAX_POINTS - 1,
      Math.ceil(duration * TEACH_REPLAY_SAMPLE_HZ / 1000)
    );
    const resampled = [];
    let segment = 0;
    // Integer indices avoid near-duplicate final points from floating-point
    // accumulation. Divide the recording into equal intervals including both ends.
    for (let i = 0; i < intervals; i += 1) {
      const t = duration * i / intervals;
      while (segment < points.length - 2 && points[segment + 1].t < t) segment += 1;
      resampled.push(sample(points, segment, t, names));
    }
    const last = points[points.length - 1];
    resampled.push({ ...last, joints: { ...last.joints }, t: duration,
      raw: false, stamp: null, time_from_start: null });

    const lead = 1000 * Math.max(
      0.15,
      maxArmJointDelta(currentAngles, resampled[0].joints) / TEACH_REPLAY_RETURN_SPEED_RAD_S
    );
    const replay = raw ? smoothTeachingPoints(resampled, names) : resampled;
    for (const point of replay) point.t += lead;
    return replay;
  }

  function smoothTeachingPoints(points, names) {
    return points.map((point, index) => {
      if (index === 0 || index === points.length - 1) return point;
      const joints = {};
      for (const name of names) {
        let weighted = 0;
        let totalWeight = 0;
        for (let offset = -2; offset <= 2; offset += 1) {
          const sampleIndex = clamp(index + offset, 0, points.length - 1);
          const value = Number(points[sampleIndex].joints[name]);
          if (!Number.isFinite(value)) continue;
          const weight = 3 - Math.abs(offset);
          weighted += value * weight;
          totalWeight += weight;
        }
        joints[name] = totalWeight ? weighted / totalWeight : Number(point.joints[name]) || 0;
      }
      return { ...point, joints };
    });
  }

  function interpolateTeachingPoint(points, index, sampleTime, names) {
    const left = points[index];
    const right = points[Math.min(points.length - 1, index + 1)];
    const span = Math.max(1, right.t - left.t);
    const ratio = clamp((sampleTime - left.t) / span, 0, 1);
    const joints = {};
    names.forEach((name) => {
      const start = Number(left.joints[name]);
      const end = Number(right.joints[name]);
      const safeStart = Number.isFinite(start) ? start : (Number.isFinite(end) ? end : 0);
      const safeEnd = Number.isFinite(end) ? end : safeStart;
      joints[name] = safeStart + (safeEnd - safeStart) * ratio;
    });
    return {
      t: sampleTime,
      joints,
      raw: false,
      stamp: null,
      time_from_start: null
    };
  }

  function sampleTeachingSegment(points, index, sampleTime, names) {
    const p0 = points[Math.max(0, index - 1)];
    const p1 = points[index];
    const p2 = points[Math.min(points.length - 1, index + 1)];
    const p3 = points[Math.min(points.length - 1, index + 2)];
    const span = Math.max(1, p2.t - p1.t);
    const u = clamp((sampleTime - p1.t) / span, 0, 1);
    const joints = {};
    names.forEach((name) => {
      const v0 = Number(p0.joints[name]) || 0;
      const v1 = Number(p1.joints[name]) || 0;
      const v2 = Number(p2.joints[name]) || 0;
      const v3 = Number(p3.joints[name]) || 0;
      const u2 = u * u;
      const u3 = u2 * u;
      const value = 0.5 * (
        2 * v1 +
        (-v0 + v2) * u +
        (2 * v0 - 5 * v1 + 4 * v2 - v3) * u2 +
        (-v0 + 3 * v1 - 3 * v2 + v3) * u3
      );
      joints[name] = clamp(value, Math.min(v1, v2), Math.max(v1, v2));
    });
    return { t: sampleTime, joints };
  }

  function maxArmJointDelta(left, right) {
    let maximum = 0;
    jointDefs.forEach((joint) => {
      if (joint.name === 'gripper') return;
      const a = Number(left && left[joint.name]);
      const b = Number(right && right[joint.name]);
      if (Number.isFinite(a) && Number.isFinite(b)) {
        maximum = Math.max(maximum, Math.abs(b - a));
      }
    });
    return maximum;
  }

  function updateTeachingPlayback(now) {
    if (!teachingPlayback) return;
    const playback = teachingPlayback;
    // In hardware mode the solid robot follows interpolated /joint_states.
    // Keep this object only as replay lifecycle state; never overwrite actual
    // feedback with the ideal local trajectory.
    if (playback.feedbackDriven) return;
    const points = playback.points;
    if (!points.length) {
      teachingPlayback = null;
      updateTeachingStatus('回放完成');
      return;
    }

    // Local preview uses the recording clock when feedback mirroring is off.
    const elapsed = Math.max(0, now - playback.startedAt);
    while (playback.index < points.length && elapsed >= Number(points[playback.index].t || 0)) {
      playback.index += 1;
    }

    if (playback.index >= points.length) {
      if (playback.rosControlled && !playback.complete) return;
      const finalPoint = points[points.length - 1];
      jointDefs.forEach((joint) => {
        const value = finalPoint.joints[joint.name];
        if (Number.isFinite(Number(value))) {
          setJoint(joint.name, Number(value), false, { source: 'teach-replay', emit: false });
        }
      });
      teachingPlayback = null;
      syncGhostToRobot();
      updateTeachingStatus('回放完成');
      return;
    }

    const right = points[playback.index];
    const left = playback.index > 0
      ? points[playback.index - 1]
      : { t: 0, joints: playback.startAngles };
    const leftTime = Math.max(0, Number(left.t) || 0);
    const rightTime = Math.max(leftTime + 1, Number(right.t) || leftTime + 1);
    const t = clamp((elapsed - leftTime) / (rightTime - leftTime), 0, 1);
    const eased = playback.smoothed
      ? t
      : t < 0.5
        ? 2 * t * t
        : 1 - Math.pow(-2 * t + 2, 2) / 2;
    jointDefs.forEach((joint) => {
      const start = left.joints[joint.name] ?? currentAngles[joint.name] ?? 0;
      const end = right.joints[joint.name] ?? start;
      setJoint(joint.name, start + (end - start) * eased, false, {
        source: 'teach-replay',
        emit: false
      });
    });
  }

  function exportTeachingWaypoints() {
    if (teachingRecording || teachingPlayback) {
      updateTeachingStatus('录制或回放中不能导出，请先停止');
      return;
    }
    if (!teachingWaypoints.length) {
      updateTeachingStatus('没有可导出的 waypoint');
      return;
    }
    const points = selectedTeachingPoints();
    const raw = points.every((point) => point.raw || point.source === 'hardware');
    const jointNames = raw ? armNames : jointDefs.map((joint) => joint.name);
    const firstStampNs = raw && points[0].stamp
      ? rosStampToNs(points[0].stamp)
      : null;
    const gripperRecorded = points.some((point) =>
      Number.isFinite(Number(point.joints && point.joints.gripper))
    );

    const payload = {
      format: raw ? 'rebotarm_dm_teach_v1' : 'rebotarm_ros_waypoints_v1',
      frame_id: 'base_link',
      joint_names: jointNames,
      count: points.length,
      source: raw ? 'hardware' : 'web',
      sample: raw ? 'raw' : 'web',
      mode: teachingMode,
      ...(raw ? { gripper_recorded: gripperRecorded } : {}),
      ...(teachingMode === 'endpoint' ? { duration_sec: TEACH_ENDPOINT_DURATION_MS / 1000 } : {}),
      waypoints: points.map((point) => ({
        time_from_start: teachingMode === 'endpoint' ? { sec: 0, nanosec: 0 } : waypointRosTime(point, firstStampNs),
        positions: jointNames.map((name) => point.joints[name] ?? 0),
        ...(Number.isFinite(Number(point.joints.gripper))
          ? { gripper_position: Number(point.joints.gripper) }
          : {}),
        ...(point.stamp ? { ros_stamp: point.stamp } : {}),
        ...(point.tcp_ros ? { tcp_ros: point.tcp_ros } : {})
      }))
    };
    const text = JSON.stringify(payload, null, 2);
    if (els.teachExportText) {
      els.teachExportText.value = text;
      els.teachExportText.focus();
      els.teachExportText.select();
    }
    if (navigator.clipboard && navigator.clipboard.writeText) {
      navigator.clipboard.writeText(text).catch(() => {});
    }
    downloadTeachJson(text);
    updateTeachingStatus(t('sim.exported', { n: points.length }));
  }

  function waypointRosTime(point, firstStampNs) {
    if (point.time_from_start && validRosStamp(point.time_from_start)) {
      return { ...point.time_from_start };
    }
    const stampNs = point.stamp ? rosStampToNs(point.stamp) : null;
    if (stampNs !== null && firstStampNs !== null) {
      const relativeNs = stampNs - firstStampNs;
      return nsToRosStamp(relativeNs);
    }
    const ms = Math.max(0, Number(point.t) || 0);
    return {
      sec: Math.floor(ms / 1000),
      nanosec: Math.round((ms % 1000) * 1e6)
    };
  }

  function downloadTeachJson(text) {
    const blob = new Blob([text], { type: 'application/json' });
    const url = URL.createObjectURL(blob);
    const link = document.createElement('a');
    const now = new Date();
    const pad = (value) => String(value).padStart(2, '0');
    link.href = url;
    link.download = `rebotarm-teach-${now.getFullYear()}${pad(now.getMonth() + 1)}${pad(now.getDate())}-${pad(now.getHours())}${pad(now.getMinutes())}${pad(now.getSeconds())}.json`;
    document.body.appendChild(link);
    link.click();
    link.remove();
    window.setTimeout(() => URL.revokeObjectURL(url), 1000);
  }

  async function importTeachingFile(file) {
    try {
      if (teachingRecording || teachingPlayback) {
        updateTeachingStatus('录制中不能导入，请先停止录制');
        return;
      }
      importTeachingText(await file.text());
    } catch (error) {
      updateTeachingStatus(t('sim.importFailed', { error: error.message || error }));
    }
  }

  function importTeachingText(text) {
    if (teachingRecording || teachingPlayback) {
      throw new Error('录制中不能导入，请先停止录制');
    }
    let payload;
    try {
      payload = JSON.parse(text);
    } catch (error) {
      throw new Error('JSON 解析失败');
    }
    if (!payload || typeof payload !== 'object' || Array.isArray(payload)) {
      throw new Error('示教 JSON 必须是对象');
    }

    const format = String(payload.format || '');
    if (format !== 'rebotarm_rs_teach_v1' && format !== 'rebotarm_dm_teach_v1' && format !== 'rebotarm_ros_waypoints_v1') {
      throw new Error('不支持的示教格式');
    }
    const jointNames = Array.isArray(payload.joint_names) ? payload.joint_names.map(String) : [];
    const uniqueNames = new Set(jointNames);
    const knownNames = new Set(jointDefs.map((joint) => joint.name));
    if (
      !jointNames.length ||
      uniqueNames.size !== jointNames.length ||
      jointNames.some((name) => !knownNames.has(name)) ||
      armNames.some((name) => !uniqueNames.has(name))
    ) {
      throw new Error('joint_names 不完整或不匹配');
    }

    const sourcePoints = Array.isArray(payload.waypoints) ? payload.waypoints : [];
    const importedMode = payload.mode === 'endpoint' ? 'endpoint' : 'path';
    const minimumPoints = importedMode === 'endpoint' ? 1 : 2;
    if (
      (Number.isInteger(payload.count) && payload.count !== sourcePoints.length) ||
      sourcePoints.length < minimumPoints
    ) {
      throw new Error('waypoint 数量不足或 count 不匹配');
    }

    const raw = payload.sample === 'raw' || payload.source === 'hardware';
    const points = [];
    const stampsSupplied = sourcePoints.map((point) => Boolean(point && point.ros_stamp != null));
    if (stampsSupplied.some(Boolean) && !stampsSupplied.every(Boolean)) {
      throw new Error('ros_stamp 必须在所有 waypoint 中成对出现');
    }
    let firstStampNs = null;
    let previousStampNs = null;
    sourcePoints.forEach((sourcePoint, index) => {
      const positions = Array.isArray(sourcePoint.positions) ? sourcePoint.positions : [];
      if (positions.length !== jointNames.length) {
        throw new Error(`第 ${index + 1} 点 positions 长度不匹配`);
      }
      const joints = {};
      jointNames.forEach((name, jointIndex) => {
        const value = positions[jointIndex];
        if (typeof value !== 'number' || !Number.isFinite(value)) {
          throw new Error(`第 ${index + 1} 点存在非数值`);
        }
        joints[name] = value;
      });
      if (sourcePoint.gripper_position != null) {
        const gripperPosition = sourcePoint.gripper_position;
        if (
          typeof gripperPosition !== 'number'
          || !Number.isFinite(gripperPosition)
          || gripperPosition < 0
          || gripperPosition > GRIPPER_COMMAND_MAX
        ) {
          throw new Error(`第 ${index + 1} 点夹爪位置无效`);
        }
        joints.gripper = gripperPosition;
      }

      if (sourcePoint.ros_stamp != null && !validRosStamp(sourcePoint.ros_stamp)) {
        throw new Error(`第 ${index + 1} 点 ros_stamp 无效`);
      }
      const stamp = sourcePoint.ros_stamp != null ? sourcePoint.ros_stamp : null;
      const time = validRosStamp(sourcePoint.time_from_start)
        ? sourcePoint.time_from_start
        : null;
      if (!time) throw new Error(`第 ${index + 1} 点 time_from_start 无效`);
      const timeNs = rosStampToNs(time);
      const stampNs = stamp ? rosStampToNs(stamp) : null;
      if (stampNs !== null) {
        if (previousStampNs !== null && stampNs <= previousStampNs) {
          throw new Error('ros_stamp 必须严格递增');
        }
        if (firstStampNs === null) firstStampNs = stampNs;
        const relativeNs = stampNs - firstStampNs;
        if (relativeNs !== timeNs) {
          throw new Error(`第 ${index + 1} 点 time_from_start 与 ros_stamp 不一致`);
        }
        previousStampNs = stampNs;
      }
      const elapsedMs = rosStampToMs(time);
      if (index && elapsedMs <= points[index - 1].t) {
        throw new Error('waypoint 时间必须严格递增');
      }
      points.push({
        t: elapsedMs,
        joints,
        source: raw ? 'hardware' : 'import',
        raw,
        stamp,
        time_from_start: { ...time }
      });
    });

    teachingRecording = false;
    teachingPlayback = null;
    teachingWaypoints = points;
    teachingSource = raw ? 'hardware' : 'import';
    teachingMode = importedMode;
    if (els.teachHardwareMode) els.teachHardwareMode.value = teachingMode;
    hardwareTeachOriginNs = null;
    if (els.teachExportText) els.teachExportText.value = text;
    updateTeachingStatus(t('sim.imported', { n: points.length }));
  }

  function validRosStamp(stamp) {
    return Boolean(stamp) && rosStampToNs(stamp) !== null;
  }

  function rosStampToMs(stamp) {
    const ns = rosStampToNs(stamp);
    if (ns === null) throw new Error('ROS 时间戳无效');
    return Number(ns / 1000n) / 1000;
  }

  function clearTeaching() {
    if (teachingRecording || teachingPlayback) {
      updateTeachingStatus('录制中不能清空，请先停止录制');
      return;
    }
    teachingRecording = false;
    teachingPlayback = null;
    teachingWaypoints = [];
    teachingSource = 'web';
    teachingMode = 'path';
    hardwareTeachOriginNs = null;
    if (els.teachExportText) els.teachExportText.value = '';
    updateTeachingStatus();
  }

  function updateTeachingStatus(message) {
    if (els.teachRecord) {
      els.teachRecord.textContent = teachingRecording ? t('sim.stopRecord') : t('teach.record');
      els.teachRecord.classList.toggle('active', teachingRecording);
    }
    if (els.teachHardwareRecord) {
      els.teachHardwareRecord.textContent = teachingRecording && teachingSource === 'hardware'
        ? t('sim.stopHardwareRecord')
        : t('teach.hardwareRecord');
      els.teachHardwareRecord.classList.toggle('active', teachingRecording && teachingSource === 'hardware');
    }
    if (els.teachHardwareMode) els.teachHardwareMode.disabled = teachingRecording || Boolean(teachingPlayback);
    if (!els.teachStatus) return;
    if (message) {
      els.teachStatus.textContent = message;
    } else if (teachingRecording) {
      els.teachStatus.textContent = teachingMode === 'endpoint'
        ? t('sim.endpointRecording')
        : teachingSource === 'hardware'
        ? t('sim.hardwareRecording', {
          n: teachingWaypoints.length,
          sec: (teachingWaypoints.length ? teachingWaypoints[teachingWaypoints.length - 1].t / 1000 : 0).toFixed(3)
        })
        : t('sim.recording', { n: teachingWaypoints.length });
    } else if (teachingPlayback) {
      els.teachStatus.textContent = t('sim.replaying');
    } else if (teachingWaypoints.length) {
      const duration = teachingWaypoints[teachingWaypoints.length - 1].t / 1000;
      const raw = teachingWaypoints.every((point) => point.raw || point.source === 'hardware');
      els.teachStatus.textContent = teachingMode === 'endpoint'
        ? t('sim.endpointRecorded')
        : raw
        ? t('sim.hardwareRecorded', { n: teachingWaypoints.length, sec: duration.toFixed(3) })
        : t('sim.recorded', { n: teachingWaypoints.length, sec: duration.toFixed(1) });
    } else {
      els.teachStatus.textContent = t('teach.status');
    }
  }

 function emitCommand(command) {
   commandListeners.forEach((listener) => {
     try {
       listener({ ...command });
     } catch (error) {
       console.warn('Command listener failed:', error);
     }
   });
 }

  function emitJointBatch(angles, source, label, options) {
    const joints = {};
    jointDefs.forEach((joint) => {
      if (typeof angles[joint.name] === 'number') {
        joints[joint.name] = angles[joint.name];
      }
    });
    if (!Object.keys(joints).length) return;
    emitCommand({
      type: 'joint-batch',
      joints,
      source,
      label,
      handoffToFeedback: Boolean(options && options.handoffToFeedback),
      duration_ms: options && Number.isFinite(Number(options.durationMs))
        ? Math.max(1, Number(options.durationMs))
        : 0,
      stamp: performance.now()
    });
  }

  function playPath() {
    const sequence = ['ready', 'left', 'inspect', 'forward', 'right', 'ready'];
    animation = { sequence, index: 0, nextAt: 0 };
  }

  function stopPath() {
    animation = null;
  }

  function isTaskSource(source) {
    return source !== 'init' && source !== 'ros';
  }

  function hasActiveMotion() {
    // Manual dragging has its own exit button. Mirroring feedback isn't a task.
    return Boolean(rosMotionActive || animation || teachingPlayback ||
      (moveStart && isTaskSource(moveSource)) ||
      (gripperMotion && isTaskSource(gripperMotion.source)));
  }

  function updateStopButton() {
    const active = hasActiveMotion();
    if (els.planTrajectory && els.planTrajectory.disabled !== active) els.planTrajectory.disabled = active;
    // Keep the Stop control reachable while a task runs.
    if (els.customPoses && els.customPoses.disabled !== active) els.customPoses.disabled = active;
    const hidden = !active;
    if (els.stopPath.hidden === hidden) return;
    if (hidden && document.activeElement === els.stopPath) {
      els.toggleDrag?.focus({ preventScroll: true });
    }
    els.stopPath.hidden = hidden;
  }

  function stopActiveMotion() {
    stopPath();
    teachingPlayback = null;
    moveStart = 0;
    gripperMotion = null;
    cancelTcpDrag();
    setGhostDisplay(false);
    if (dragMode) toggleDragMode();
    updateTeachingStatus();
    updateStopButton();
  }

  function updatePath(now) {
    if (!animation || moveStart || rosMotionActive) return;
    if (now < animation.nextAt) return;
    applyPreset(animation.sequence[animation.index]);
    animation.index = (animation.index + 1) % animation.sequence.length;
    animation.nextAt = now + 1350;
  }

  function updateTcpHud() {
    const pos = getTcpPosition(robot);
    if (!pos) return;
    tcpMarker.position.copy(pos);
    if (dragMode) {
      tcpLink(robot).getWorldQuaternion(tcpOrientation);
      // Fixed-axis ROS roll, pitch, yaw relative to the base. The inverse
      // solver uses quaternions, never these display-only Euler angles.
      tcpRpy.setFromQuaternion(THREE_TO_ROS_FRAME.clone().multiply(tcpOrientation), 'ZYX');
      els.tcpRpy.forEach((el, i) => {
        const angle = tcpRpy['xyz'[i]] * RAD;
        const next = (Math.abs(angle) < 0.05 ? 0 : angle).toFixed(1) + '°';
        if (el.textContent !== next) el.textContent = next;
      });
    }

    const ros = threeToRos(pos);
    const planar = Math.sqrt(ros.x * ros.x + ros.y * ros.y);
    const spatial = Math.sqrt(ros.x * ros.x + ros.y * ros.y + ros.z * ros.z);
    const coords = [ros.x, ros.y, ros.z];
    els.tcp.forEach((el, index) => {
      const next = String(Math.round(coords[index] * 1000));
      if (next !== el.textContent) el.textContent = next;
    });
    const reach = t('sim.reachText', { planar: Math.round(planar * 1000), workspace: Math.round(workspacePlanarReach * 1000), spatial: Math.round(spatial * 1000) });
    if (reach !== els.reach.textContent) els.reach.textContent = reach;
    els.reach.classList.toggle('out-of-reach', planar > workspacePlanarReach);
  }

  function tcpLink(root) {
    return root.getObjectByName('end_link') || root.getObjectByName('link6') || root;
  }

  function getTcpPosition(root) {
    return root ? tcpLink(root).getWorldPosition(new THREE.Vector3()) : null;
  }

  function threeToRos(v) {
    return { x: v.x, y: -v.z, z: v.y };
  }

  function getEndLink(root) {
    if (!root) return null;
    return root.getObjectByName('end_link') || root.getObjectByName('link6') || root;
  }

  function getFakeGraspPosition(root) {
    const link = getEndLink(root);
    if (!link) return null;
    link.updateWorldMatrix(true, false);
    return link.localToWorld(FAKE_GRASP_LOCAL_OFFSET.clone());
  }

 function updateCarriedObject() {
   if (!carriedObject || !carriedObject.mesh || !robot) return;
    if (mujocoObjectFeedbackSeen || mujocoPhysicsActive) return;
   const grip = getFakeGraspPosition(robot) || getTcpPosition(robot);
    if (!grip) return;
    invalidateScene(true);
    carriedObject.mesh.position.lerp(grip, 0.55);
    enforceTableCollision(carriedObject.mesh);
  }

  function hasFreshMujocoObjectFeedback() {
    return mujocoObjectFeedbackAt > 0 && performance.now() - mujocoObjectFeedbackAt < 500;
  }

  function getObjectHalfSize(mesh) {
    if (mesh && mesh.userData && mesh.userData.halfSize) {
      return mesh.userData.halfSize;
    }
    if (!mesh || !mesh.geometry) return new THREE.Vector3();
    if (!mesh.geometry.boundingBox) mesh.geometry.computeBoundingBox();
    const size = new THREE.Vector3();
    mesh.geometry.boundingBox.getSize(size);
    mesh.userData.halfSize = size.multiplyScalar(0.5);
    return mesh.userData.halfSize;
  }

  function isOverTable(mesh) {
    const half = getObjectHalfSize(mesh);
    const minX = TABLE_CENTER_X - TABLE_WIDTH / 2;
    const maxX = TABLE_CENTER_X + TABLE_WIDTH / 2;
    const minZ = -TABLE_DEPTH / 2;
    const maxZ = TABLE_DEPTH / 2;
    return mesh.position.x + half.x >= minX
      && mesh.position.x - half.x <= maxX
      && mesh.position.z + half.z >= minZ
      && mesh.position.z - half.z <= maxZ;
  }

  function enforceTableCollision(mesh) {
    if (!mesh || !isOverTable(mesh)) return;
    const minCenterY = TABLE_SURFACE_Y + getObjectHalfSize(mesh).y;
    if (mesh.position.y < minCenterY) mesh.position.y = minCenterY;
  }

  function clampObjectToTable(mesh) {
    const half = getObjectHalfSize(mesh);
    mesh.position.x = clamp(
      mesh.position.x,
      TABLE_CENTER_X - TABLE_WIDTH / 2 + half.x,
      TABLE_CENTER_X + TABLE_WIDTH / 2 - half.x
    );
    mesh.position.z = clamp(
      mesh.position.z,
      -TABLE_DEPTH / 2 + half.z,
      TABLE_DEPTH / 2 - half.z
    );
    mesh.position.y = TABLE_SURFACE_Y + half.y;
  }

  function resolveTaskObjectCollisions(mesh) {
    if (!mesh) return;
    const half = getObjectHalfSize(mesh);
    for (let pass = 0; pass < 4; pass += 1) {
      let moved = false;
      taskObjects.forEach((other) => {
        if (!other || other === mesh || (carriedObject && carriedObject.mesh === other)) return;
        const otherHalf = getObjectHalfSize(other);
        const dx = mesh.position.x - other.position.x;
        const dz = mesh.position.z - other.position.z;
        const overlapX = half.x + otherHalf.x - Math.abs(dx);
        const overlapZ = half.z + otherHalf.z - Math.abs(dz);
        if (overlapX <= 0 || overlapZ <= 0) return;
        if (overlapX < overlapZ) {
          mesh.position.x += (dx < 0 ? -1 : 1) * (overlapX + 0.003);
        } else {
          mesh.position.z += (dz < 0 ? -1 : 1) * (overlapZ + 0.003);
        }
        clampObjectToTable(mesh);
        moved = true;
      });
      if (!moved) break;
    }
  }

  function settleTaskObject(mesh) {
    if (!mesh) return;
    clampObjectToTable(mesh);
    resolveTaskObjectCollisions(mesh);
    mesh.userData.tableY = mesh.position.y;
    mesh.userData.restPosition = mesh.position.clone();
  }

  function applyMujocoObjectStates(objects) {
    if (!Array.isArray(objects)) return;
    let updated = false;
    objects.forEach((state) => {
      const color = MUJOCO_OBJECT_COLORS[String(state && state.name || '')];
      const mesh = color ? taskObjects.get(color) : null;
      const position = state && state.position;
      if (!mesh || !Array.isArray(position) || position.length < 3) return;
      const rosX = Number(position[0]);
      const rosY = Number(position[1]);
      const rosZ = Number(position[2]);
      if (![rosX, rosY, rosZ].every(Number.isFinite)) return;
      mesh.position.set(rosX, rosZ, -rosY);

      const quat = state.quat_wxyz;
      if (Array.isArray(quat) && quat.length >= 4) {
        const rosQuat = new THREE.Quaternion(
          Number(quat[1]),
          Number(quat[2]),
          Number(quat[3]),
          Number(quat[0])
        );
        if ([rosQuat.x, rosQuat.y, rosQuat.z, rosQuat.w].every(Number.isFinite)) {
          mesh.quaternion.copy(ROS_TO_THREE_FRAME)
            .multiply(rosQuat.normalize())
            .multiply(THREE_TO_ROS_FRAME);
        }
      }
     mesh.userData.restPosition = mesh.position.clone();
     updated = true;
   });
    // Receiving any message on the object_states topic means MuJoCo is
    // publishing object positions; take ownership even if no valid meshes
    // matched yet.  This closes the window before attachSimCarriedObject
    // runs during a visual grasp.
    mujocoObjectFeedbackSeen = true;
    if (updated) invalidateScene(true);
    mujocoObjectFeedbackAt = performance.now();
    if (updated && carriedObject) releaseObject({ settleOnTable: false });
 }

  function getSceneCollisionMap() {
    const objects = {};
    taskObjects.forEach((mesh, color) => {
      const position = threeToRos(mesh.position);
      const half = getObjectHalfSize(mesh);
      objects[color] = {
        position,
        size: { x: half.x * 2, y: half.z * 2, z: half.y * 2 },
        carried: Boolean(carriedObject && carriedObject.mesh === mesh)
      };
    });
    return {
      frame: 'base_link',
      mapping: 'three(x,y,z)=ros(x,z,-y)',
      source: mujocoObjectFeedbackSeen ? 'mujoco_object_states' : 'web_fallback',
      table: {
        center: { x: TABLE_CENTER_X, y: 0, z: TABLE_SURFACE_Y - 0.015 },
        size: { x: TABLE_WIDTH, y: TABLE_DEPTH, z: 0.03 },
        surface_z: TABLE_SURFACE_Y
      },
      objects
    };
  }

 function attachObject(color) {
   const key = String(color || '').toLowerCase();
   const mesh = taskObjects.get(key);
   if (!mesh) return false;
    if (mujocoObjectFeedbackSeen || mujocoPhysicsActive) return false;
   if (carriedObject && carriedObject.mesh !== mesh) {
     releaseObject({ settleOnTable: true });
   }
   carriedObject = { color: key, mesh };
   mesh.userData.fakeCarried = true;
   updateCarriedObject();
   return true;
 }

 function releaseObject(options) {
   if (!carriedObject || !carriedObject.mesh) {
     carriedObject = null;
     return false;
   }
   const mesh = carriedObject.mesh;
   invalidateScene(true);
   mesh.userData.fakeCarried = false;
   if (!options || options.settleOnTable !== false) {
      if (!mujocoObjectFeedbackSeen && !mujocoPhysicsActive) settleTaskObject(mesh);
   }
   carriedObject = null;
   return true;
 }

  function animate(now) {
    requestAnimationFrame(animate);
    if (!robot) return;
    const frameNow = now || performance.now();
    updateMotion(frameNow);
    updateGripperMotion(frameNow);
    updatePath(frameNow);
    updateTeachingPlayback(frameNow);
    updateDragSettling(frameNow);
    updateStopButton();
    if (teachingRecording && teachingSource !== 'hardware') recordTeachingWaypoint(false);
    updateCarriedObject();
    updateGhostVisibility();
    if (els.cameraDialog?.open) return;

    // Keep the motion clock running independently of how often WebGL paints.
    if (sceneDirty) {
      updateTcpHud();
      updateDragErrorLine();
      controls.update(tcpMarker.position.y);
      wristCamera.draw(renderer, scene, [ghostRobot, tcpMarker, envelopeGroup]);
      renderer.render(scene, camera);
      updateDragMarker();
      sceneDirty = false;
    }
    jointControls.layout(camera);
  }

  function resize() {
    dragBounds = null;
    camera.aspect = getAspect();
    // The bottom controls take vertical space on wide screens. Keep the same
    // horizontal clearance for the joint readouts in narrow views.
    camera.fov = 2 * Math.atan(Math.tan(23 * DEG) * Math.max(0.90, 1.22 / camera.aspect)) * RAD;
    camera.updateProjectionMatrix();
    renderer.setSize(els.host.clientWidth, els.host.clientHeight);
    invalidateScene();
  }

  function resetCamera() {
    if (!camera) return;
    invalidateScene();
    // Keep the work area and tool in view from the front right.
    camera.position.set(1.30, 0.635, -0.524);
    camera.lookAt(viewCenter);
    if (controls) {
      controls.target.copy(viewCenter);
      controls.sync();
    }
  }

  function getAspect() {
    return Math.max(1, els.host.clientWidth) / Math.max(1, els.host.clientHeight);
  }

  function clamp(value, min, max) {
    return Math.max(min, Math.min(max, value));
  }

  function setGripperWidth(widthM, options) {
    const target = clamp(widthM, 0, GRIPPER_COMMAND_MAX);
    const source = options && options.source ? options.source : 'gripper';
    const immediate = options && options.immediate;
    const emit = !(options && options.emit === false);

    gripperMotion = null;
    if (immediate) {
      setJoint('gripper', target, false, { source, emit });
      syncGhostToRobot();
      return;
    }

    gripperMotion = {
      start: currentAngles.gripper || 0,
      target,
      startedAt: performance.now(),
      duration: options && options.duration ? Math.max(Number(options.duration), 1) : GRIPPER_ANIMATION_MS,
      source,
      emit
    };
  }

  function updateGripperMotion(now) {
    if (!gripperMotion) return;

    const t = clamp((now - gripperMotion.startedAt) / gripperMotion.duration, 0, 1);
    const eased = t < 0.5 ? 2 * t * t : 1 - Math.pow(-2 * t + 2, 2) / 2;
    const value = gripperMotion.start + (gripperMotion.target - gripperMotion.start) * eased;
    setJoint('gripper', value, false, {
      source: gripperMotion.source,
      emit: gripperMotion.emit && t >= 1
    });
    syncGhostToRobot();

    if (t >= 1) gripperMotion = null;
  }

  window.reBotSim = {
    getAngles() {
      return { ...currentAngles };
    },
    getJointDefs() {
      return jointDefs.map((joint) => ({ ...joint }));
    },
    getTeachingWaypoints() {
      return selectedTeachingPoints().map((point) => ({
        ...point,
        joints: { ...point.joints },
        stamp: point.stamp ? { ...point.stamp } : null,
        time_from_start: point.time_from_start ? { ...point.time_from_start } : null,
        tcp_ros: point.tcp_ros ? { ...point.tcp_ros } : null
      }));
    },
    beginHardwareTeaching,
    appendHardwareTeachingSample,
    endHardwareTeaching,
    isTeachingReplayActive() {
      return Boolean(teachingPlayback);
    },
    stopTeachingReplay,
    importTeachingText,
    setAngles(angles, options) {
      if (!angles || typeof angles !== 'object') return;
      const source = options && options.source ? options.source : 'api';
      const forceFeedback = Boolean(options && options.forceFeedback);
      if (
        source === 'ros' &&
        !forceFeedback &&
        (teachingPlayback || moveStart || animation || draggingTcp || dragSettling || gripperMotion)
      ) return;
      if (options && options.animate) {
        if (source !== 'ros') {
          stopPath();
          teachingPlayback = null;
        }
        // Keep targets already in flight so feedback arriving joint-by-joint
        // converges as one transition instead of cancelling earlier joints.
        const nextAngles = { ...(moveStart ? targetAngles : currentAngles) };
        Object.entries(angles).forEach(([name, value]) => {
          if (Number.isFinite(Number(value))) nextAngles[name] = Number(value);
        });
        moveToAngles(nextAngles, Number(options.duration) || 420, {
          source,
          emitBatch: false
        });
        return;
      }
      if (source !== 'ros') {
        stopPath();
        teachingPlayback = null;
        moveStart = 0;
      }
      Object.entries(angles).forEach(([name, value]) => {
        setJoint(name, value, Boolean(options && options.preserveControls), options || {});
      });
      if (!(options && options.preserveGhost)) syncGhostToRobot();
    },
    setGripperWidth(widthM, options) {
      const source = options && options.source ? options.source : 'api';
      const forceFeedback = Boolean(options && options.forceFeedback);
      if (
        source === 'ros' &&
        !forceFeedback &&
        (teachingPlayback || moveStart || animation || draggingTcp || dragSettling || gripperMotion)
      ) return;
      if (source !== 'ros') {
        stopPath();
        teachingPlayback = null;
        moveStart = 0;
      }
      if (options && options.animate) {
        setGripperWidth(widthM, options);
      } else {
        setJoint(
          'gripper',
          clamp(widthM, 0, GRIPPER_COMMAND_MAX),
          Boolean(options && options.preserveControls),
          options || {}
        );
        if (!(options && options.preserveGhost)) syncGhostToRobot();
      }
    },
    setFeedbackTarget(angles) {
      if (!angles || typeof angles !== 'object') return;
      const target = { ...currentAngles };
      Object.entries(angles).forEach(([name, value]) => {
        if (Number.isFinite(Number(value))) target[name] = Number(value);
      });
      updateGhostTarget(target);
      setGhostDisplay(true);
    },
    setGhostVisible(visible) {
      setGhostDisplay(visible);
    },
    setHardwareFeedbackDriven(enabled) {
      hardwareFeedbackDriven = Boolean(enabled);
      if (hardwareFeedbackDriven) setGhostDisplay(false);
    },
    setRosMotionActive(active) {
      rosMotionActive = Boolean(active);
    },
    isGhostVisible() {
      return Boolean(ghostRobot && ghostRobot.visible);
    },
    getVisualDiagnostics() {
      const left = getJoint(robot, 'finger_left');
      const right = getJoint(robot, 'finger_right');
      const readJoint = (joint) => {
        const value = joint?.jointValue?.[0];
        return Number.isFinite(Number(value)) ? Number(value) : NaN;
      };
      return {
        mujocoSceneVisible: Boolean(mujocoSceneGroup && mujocoSceneGroup.visible),
        table: {
          centerX: TABLE_CENTER_X,
          width: TABLE_WIDTH,
          depth: TABLE_DEPTH,
          surfaceY: TABLE_SURFACE_Y,
          thickness: TABLE_THICKNESS
        },
        taskObjects: Object.fromEntries(
          Array.from(taskObjects.entries()).map(([key, mesh]) => [key, {
            x: mesh.position.x,
            y: mesh.position.y,
            z: mesh.position.z
          }])
        ),
        gripper: {
          pinionRad: readJoint(getJoint(robot, 'pinion_joint')),
          commandWidth: currentAngles.gripper,
          leftTravel: readJoint(left),
          rightTravel: readJoint(right)
        }
      };
    },
    generateTrajectory,
    setDragMode(enabled) {
      if (Boolean(enabled) !== dragMode) toggleDragMode();
    },
    getSceneCollisionMap,
    hasFreshMujocoObjectFeedback,
    hasMujocoObjectFeedbackOwnership() { return mujocoObjectFeedbackSeen; },
    setMujocoPhysicsActive(active) { mujocoPhysicsActive = Boolean(active); },
    isMujocoPhysicsActive() { return mujocoPhysicsActive; },
    attachObject(color) {
      return attachObject(color);
    },
    releaseObject(options) {
      return releaseObject(options || {});
    },
    getCarriedObject() {
      return carriedObject ? carriedObject.color : null;
    },
    syncMujocoObjectStates(objects) {
      applyMujocoObjectStates(objects);
    },
    getTcpPosition() {
      if (!robot) return null;
      const pos = getTcpPosition(robot);
      if (!pos) return null;
      return threeToRos(pos);
    },
    getGraspTcpPosition(feedbackAngles) {
      if (!robot) return null;
      const link = robot.getObjectByName('end_link');
      if (!link) return null;
      const useFeedback = feedbackAngles && armNames.every(
        (name) => Number.isFinite(Number(feedbackAngles[name]))
      );
      const offset = FAKE_GRASP_LOCAL_OFFSET;
      return threeToRos(kinematics.forward(useFeedback ? feedbackAngles : currentAngles, offset));
    },
    stopMotion() {
      stopActiveMotion();
    },
    onCommand(listener) {
      if (typeof listener !== 'function') return () => {};
      commandListeners.add(listener);
      return () => commandListeners.delete(listener);
    }
  };
  window.dispatchEvent(new Event('rebot-sim-api'));
  if (window.rebotI18n) {
    window.rebotI18n.onLangChange(() => {
      Object.entries(presets).forEach(([key, preset], index) => {
        const btn = els.presets && els.presets.children[index];
        if (btn) btn.textContent = t(preset.label);
      });
      if (typeof updateTeachingStatus === 'function') updateTeachingStatus();
      if (!draggingTcp && !dragSettling) {
        setDragStatus(dragMode ? t('sim.dragHint') : t('app.dragDisabled'));
      }
      if (robot && typeof updateTcpHud === 'function') updateTcpHud();
    });
  }



  function createOrbit(cam, dom, initialTarget) {
    let rotating = false;
    let panning = false;
    let lastX = 0;
    let lastY = 0;
    const target = initialTarget.clone();
    const spherical = new THREE.Spherical();
    const offset = new THREE.Vector3();
    const up = new THREE.Vector3();
    const toolOffset = new THREE.Vector3();
    let defaultDistance;
    let frameArm;

    function sync() {
      offset.copy(cam.position).sub(target);
      spherical.setFromVector3(offset);
      defaultDistance = spherical.radius;
      frameArm = true;
    }
    sync();

    // Fit the full handle above the TCP and the foot of the arm below it.
    // Only the default camera is framed. The projection stays fixed for the
    // entire gesture, and an explicit orbit, pan or zoom always takes priority.
    function frameTcp() {
      renderer.getSize(viewSize);
      const { x: width, y: height } = viewSize;
      if (!height || !width) return;
      // View tools live in the app bar. Only the narrow drag hint sits above the TCP.
      const toolbar = width <= 534 ? 52 : 8;
      const focal = height * 0.5 * cam.projectionMatrix.elements[5];
      const top = Math.max(0, height / 2 - tcpGizmo.extent(viewSize) - toolbar) / focal;
      const bottom = (height / 2 - Math.min(70, height * 0.18)) / focal;
      const direction = offset.setFromSpherical(spherical).normalize();
      up.set(0, 1, 0).addScaledVector(direction, -direction.y).normalize();
      toolOffset.subVectors(tcpMarker.position, initialTarget);
      const upper = toolOffset.dot(up) + top * toolOffset.dot(direction);
      const lower = -initialTarget.dot(up) + bottom * initialTarget.dot(direction);
      spherical.radius = Math.max(defaultDistance, (upper - lower) / (top + bottom));
      target.copy(initialTarget).addScaledVector(up, Math.max(0, upper - top * spherical.radius));
    }

    function beginOrbit(event) {
      if (draggingTcp || (event.currentTarget === els.dragMarker && event.button !== 2)) return;
      dom.setPointerCapture(event.pointerId);
      rotating = event.button === 0;
      panning = event.button === 2;
      lastX = event.clientX;
      lastY = event.clientY;
    }

    dom.addEventListener('pointermove', (event) => {
      const dx = event.clientX - lastX;
      const dy = event.clientY - lastY;
      lastX = event.clientX;
      lastY = event.clientY;

      if ((!rotating && !panning) || (!dx && !dy)) return;
      frameArm = false;
      invalidateScene();
      if (rotating) {
        spherical.theta -= dx * 0.006;
        spherical.phi = clamp(spherical.phi - dy * 0.006, 0.12, Math.PI - 0.08);
      }

      if (panning) {
        const distance = cam.position.distanceTo(target);
        const right = new THREE.Vector3();
        const up = new THREE.Vector3(0, 1, 0);
        cam.getWorldDirection(right).cross(up).normalize();
        target.add(right.multiplyScalar(-dx * distance * 0.0015));
        target.y += dy * distance * 0.0015;
      }
    });

    dom.addEventListener('lostpointercapture', () => {
      rotating = false;
      panning = false;
    });

    function zoom(event) {
      event.preventDefault();
      if (draggingTcp) return;
      frameArm = false;
      spherical.radius = clamp(spherical.radius * (event.deltaY > 0 ? 1.08 : 0.92), 0.24, 4);
      invalidateScene();
    }

    for (const surface of [dom, els.dragMarker]) {
      surface.addEventListener('pointerdown', beginOrbit);
      surface.addEventListener('wheel', zoom, { passive: false });
      surface.addEventListener('contextmenu', (event) => event.preventDefault());
    }

    return {
      target,
      sync,
      update(toolHeight) {
        if (frameArm && dragMode && !draggingTcp && !dragSettling) {
          frameTcp();
        } else if (frameArm && !dragMode) {
          const lift = THREE.MathUtils.smoothstep(toolHeight, 0.52, 0.81);
          target.copy(initialTarget);
          target.y = initialTarget.y + lift * 0.15;
          spherical.radius = defaultDistance * (1 + lift * 0.15);
        }
        offset.setFromSpherical(spherical);
        cam.position.copy(target).add(offset);
        cam.lookAt(target);
      }
    };
  }
})();
