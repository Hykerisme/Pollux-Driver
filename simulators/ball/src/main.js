import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import GUI from 'lil-gui';
import { MarblePhysics } from './physics.js';
import { SoundEngine } from './audio.js';
import { Input } from './input.js';
import { DishView, createBall, createTable } from './dish.js';
import './style.css';

const params = {
  paused: false,
  timeScale: 1,
  gravity: 9.81,
  substeps: 4,
  plateRadius: 0.15,
  plateDepth: 0.02,
  wallHeight: 0.025,
  ballRadius: 0.008,
  restitutionFloor: 0.45,
  restitutionWall: 0.6,
  frictionFloor: 0.4,
  frictionWall: 0.3,
  rollingResistance: 0.25,
  drag: 0.02,
  maxSpeed: 8,
  restitutionThreshold: 0.2,
  autoReset: true,
  maxTilt: 22,
  maxShift: 0.08,
  yawSpeed: 70,
  smoothing: 0.09,
  deadZone: 0.08,
  invertY: false,
  kickSpeed: 2.4,
  sound: true,
  volume: 0.7,
  rollingSound: true,
  trail: true,
};

const app = document.querySelector('#app');
const hint = document.querySelector('#sound-hint');

const renderer = new THREE.WebGLRenderer({
  antialias: true,
  powerPreference: 'high-performance',
});
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.05;
app.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x07090d);
scene.fog = new THREE.Fog(0x07090d, 1.1, 3.2);

const camera = new THREE.PerspectiveCamera(
  42,
  window.innerWidth / window.innerHeight,
  0.01,
  20,
);
camera.position.set(0.26, 0.23, 0.32);

const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0, 0, 0);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.minDistance = 0.18;
controls.maxDistance = 2.2;
controls.maxPolarAngle = Math.PI * 0.52;
controls.update();

const pmrem = new THREE.PMREMGenerator(renderer);
scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
scene.environmentIntensity = 0.65;

const hemi = new THREE.HemisphereLight(0xbcd4ff, 0x211a13, 0.55);
scene.add(hemi);

const keyLight = new THREE.DirectionalLight(0xfff0dc, 2.5);
keyLight.position.set(0.36, 0.62, 0.3);
keyLight.castShadow = true;
keyLight.shadow.mapSize.set(2048, 2048);
keyLight.shadow.camera.left = -0.45;
keyLight.shadow.camera.right = 0.45;
keyLight.shadow.camera.top = 0.45;
keyLight.shadow.camera.bottom = -0.45;
keyLight.shadow.camera.near = 0.05;
keyLight.shadow.camera.far = 2;
keyLight.shadow.bias = -0.0004;
keyLight.shadow.normalBias = 0.0015;
scene.add(keyLight);

const fillLight = new THREE.DirectionalLight(0x7f9dff, 0.6);
fillLight.position.set(-0.5, 0.25, -0.3);
scene.add(fillLight);

const table = createTable();
table.position.y = -0.5;
const dishView = new DishView();
dishView.rebuild(params);
dishView.group.position.set(0, 0, 0);
scene.add(table, dishView.group);

const ball = createBall();
ball.scale.setScalar(params.ballRadius);
scene.add(ball);

const physics = new MarblePhysics(params);
ball.position.copy(physics.pos);

const input = new Input();
input.deadZone = params.deadZone;
const audio = new SoundEngine();

const disk = {
  tiltX: 0,
  tiltZ: 0,
  yaw: 0,
  pos: new THREE.Vector3(),
  quat: new THREE.Quaternion(),
  vel: new THREE.Vector3(),
  spin: new THREE.Vector3(),
  prevPos: new THREE.Vector3(),
  prevQuat: new THREE.Quaternion(),
};
const euler = new THREE.Euler(0, 0, 0, 'YXZ');
const qDelta = new THREE.Quaternion();
const qInv = new THREE.Quaternion();

function updateDiskControl(dt, state) {
  const maxTilt = THREE.MathUtils.degToRad(params.maxTilt);
  const maxShift = params.maxShift;
  const flip = params.invertY ? -1 : 1;
  const targetPitch = state.tiltY * flip * maxTilt;
  const targetRoll = -state.tiltX * maxTilt;
  const targetX = state.moveX * maxShift;
  const targetZ = state.moveY * maxShift;

  disk.yaw +=
    state.yaw * THREE.MathUtils.degToRad(params.yawSpeed) * dt;

  const lambda = 1 / Math.max(params.smoothing, 0.01);
  disk.tiltX = THREE.MathUtils.damp(disk.tiltX, targetPitch, lambda, dt);
  disk.tiltZ = THREE.MathUtils.damp(disk.tiltZ, targetRoll, lambda, dt);
  disk.pos.x = THREE.MathUtils.damp(disk.pos.x, targetX, lambda, dt);
  disk.pos.z = THREE.MathUtils.damp(disk.pos.z, targetZ, lambda, dt);
  disk.pos.y = 0;

  euler.set(disk.tiltX, disk.yaw, disk.tiltZ, 'YXZ');
  disk.quat.setFromEuler(euler);

  if (dt > 1e-5) {
    disk.vel
      .copy(disk.pos)
      .sub(disk.prevPos)
      .divideScalar(dt);
    if (disk.vel.length() > 6) disk.vel.setLength(6);

    qDelta.copy(disk.quat).multiply(qInv.copy(disk.prevQuat).invert());
    if (qDelta.w < 0) {
      qDelta.x = -qDelta.x;
      qDelta.y = -qDelta.y;
      qDelta.z = -qDelta.z;
      qDelta.w = -qDelta.w;
    }
    const w = THREE.MathUtils.clamp(qDelta.w, -1, 1);
    const angle = 2 * Math.acos(w);
    const s = Math.sqrt(Math.max(1 - w * w, 0));
    if (angle > 1e-6 && s > 1e-6) {
      disk.spin.set(qDelta.x / s, qDelta.y / s, qDelta.z / s);
      disk.spin.multiplyScalar(angle / dt);
      if (disk.spin.length() > 30) disk.spin.setLength(30);
    } else {
      disk.spin.set(0, 0, 0);
    }
    disk.prevPos.copy(disk.pos);
    disk.prevQuat.copy(disk.quat);
  }

  dishView.group.position.copy(disk.pos);
  dishView.group.quaternion.copy(disk.quat);
}

const TRAIL_MAX = 600;
const trailPositions = new Float32Array(TRAIL_MAX * 3);
let trailCount = 0;
const trailGeo = new THREE.BufferGeometry();
trailGeo.setAttribute(
  'position',
  new THREE.BufferAttribute(trailPositions, 3).setUsage(
    THREE.DynamicDrawUsage,
  ),
);
trailGeo.setDrawRange(0, 0);
const trailLine = new THREE.Line(
  trailGeo,
  new THREE.LineBasicMaterial({
    color: 0x3f7f9e,
    transparent: true,
    opacity: 0.55,
    depthWrite: false,
  }),
);
trailLine.frustumCulled = false;
scene.add(trailLine);

function clearTrail() {
  trailCount = 0;
  trailGeo.setDrawRange(0, 0);
}
physics.onReset = clearTrail;

const trailLocal = new THREE.Vector3();
const trailInvQuat = new THREE.Quaternion();

function updateTrail() {
  if (!params.trail) {
    trailLine.visible = false;
    clearTrail();
    return;
  }
  trailLine.visible = true;

  trailInvQuat.copy(dishView.group.quaternion).invert();
  trailLocal
    .copy(physics.pos)
    .sub(dishView.group.position)
    .applyQuaternion(trailInvQuat);
  if (trailLocal.y > params.wallHeight + params.ballRadius * 2) return;

  if (trailCount > 0) {
    const i = (trailCount - 1) * 3;
    const dx = physics.pos.x - trailPositions[i];
    const dy = physics.pos.y - trailPositions[i + 1];
    const dz = physics.pos.z - trailPositions[i + 2];
    if (dx * dx + dy * dy + dz * dz < 2e-6) return;
  }
  if (trailCount >= TRAIL_MAX) {
    trailPositions.copyWithin(0, 3);
    trailCount = TRAIL_MAX - 1;
  }
  trailPositions[trailCount * 3] = physics.pos.x;
  trailPositions[trailCount * 3 + 1] = physics.pos.y;
  trailPositions[trailCount * 3 + 2] = physics.pos.z;
  trailCount++;
  trailGeo.setDrawRange(0, trailCount);
  trailGeo.attributes.position.needsUpdate = true;
}

const RIPPLE_LIFE = 0.38;
const rippleGeo = new THREE.RingGeometry(0.72, 1, 48);
const ripples = [];
for (let i = 0; i < 14; i++) {
  const mat = new THREE.MeshBasicMaterial({
    color: 0xa8e0ff,
    transparent: true,
    opacity: 0,
    blending: THREE.AdditiveBlending,
    depthWrite: false,
    side: THREE.DoubleSide,
  });
  const mesh = new THREE.Mesh(rippleGeo, mat);
  mesh.visible = false;
  mesh.frustumCulled = false;
  mesh.renderOrder = 3;
  scene.add(mesh);
  ripples.push({ mesh, life: 0 });
}
const ringNormal = new THREE.Vector3(0, 0, 1);

function spawnRipple(point, normal) {
  const slot = ripples.reduce(
    (best, r) => (r.life < best.life ? r : best),
    ripples[0],
  );
  slot.life = RIPPLE_LIFE;
  slot.max = RIPPLE_LIFE;
  slot.mesh.visible = true;
  slot.mesh.position.copy(point).addScaledVector(normal, 0.0006);
  slot.mesh.quaternion.setFromUnitVectors(ringNormal, normal);
  slot.mesh.scale.setScalar(params.ballRadius * 0.5);
  slot.mesh.material.opacity = 0.55;
}

function updateRipples(dt) {
  for (const r of ripples) {
    if (r.life <= 0) continue;
    r.life -= dt;
    if (r.life <= 0) {
      r.mesh.visible = false;
      continue;
    }
    const t = 1 - r.life / r.max;
    r.mesh.scale.setScalar(params.ballRadius * (0.5 + 2.8 * t));
    r.mesh.material.opacity = 0.55 * Math.pow(1 - t, 1.6);
  }
}

const ndc = new THREE.Vector3();
function panOf(point) {
  ndc.copy(point).project(camera);
  return THREE.MathUtils.clamp(ndc.x, -1, 1);
}

physics.onImpact = (impact) => {
  const pan = panOf(impact.point);
  if (impact.speed > 0.18) audio.impact(impact.speed, impact.type, pan);
  if (impact.speed > 0.35) spawnRipple(impact.point, impact.normal);
};

function dropBall() {
  physics.reset();
  clearTrail();
}
dropBall();

let audioPromise = null;
function enableAudio() {
  if (!audioPromise) {
    audioPromise = audio.ensure().then((ok) => {
      if (ok) hint.classList.add('hidden');
      audio.setEnabled(params.sound);
      return ok;
    });
  }
  return audioPromise;
}
window.addEventListener('pointerdown', enableAudio);
window.addEventListener('keydown', enableAudio);
hint.addEventListener('click', enableAudio);
audio.setEnabled(params.sound);

const gui = new GUI({ title: '参数面板' });

const fSim = gui.addFolder('模拟');
fSim.add(params, 'paused').name('暂停');
fSim.add(params, 'timeScale', 0.05, 2, 0.05).name('时间流速');
fSim.add({ drop: dropBall }, 'drop').name('重新投球');
fSim.add({ kick: () => physics.kick(params.kickSpeed) }, 'kick').name('轻推钢珠');

const fPhys = gui.addFolder('物理');
fPhys.add(params, 'gravity', 0, 30, 0.1).name('重力 m/s²');
fPhys.add(params, 'substeps', 1, 12, 1).name('子步数');
fPhys.add(params, 'drag', 0, 2, 0.01).name('空气阻力');
fPhys.add(params, 'maxSpeed', 1, 20, 0.5).name('速度上限');
fPhys.add(params, 'autoReset').name('掉出后自动复位');

const fHit = gui.addFolder('碰撞');
fHit.add(params, 'restitutionFloor', 0, 0.95, 0.01).name('底面恢复系数');
fHit.add(params, 'restitutionWall', 0, 0.95, 0.01).name('侧壁恢复系数');
fHit.add(params, 'frictionFloor', 0, 1.5, 0.01).name('底面摩擦');
fHit.add(params, 'frictionWall', 0, 1.5, 0.01).name('侧壁摩擦');
fHit.add(params, 'rollingResistance', 0, 3, 0.01).name('滚动阻力');
fHit.add(params, 'restitutionThreshold', 0, 1, 0.01).name('静止阈值');

const fDish = gui.addFolder('圆盘');
fDish.add(params, 'plateRadius', 0.08, 0.3, 0.005).name('半径 m').onChange(rebuildDish);
fDish.add(params, 'plateDepth', 0.002, 0.06, 0.001).name('凹陷深度 m').onChange(rebuildDish);
fDish.add(params, 'wallHeight', 0.002, 0.12, 0.002).name('侧壁高度 m').onChange(rebuildDish);

const fBall = gui.addFolder('钢珠');
fBall.add(params, 'ballRadius', 0.003, 0.02, 0.0005).name('半径 m');
fBall.add(params, 'kickSpeed', 0.5, 6, 0.1).name('轻推速度');

const fCtrl = gui.addFolder('手柄 / 键盘');
fCtrl.add(params, 'maxTilt', 0, 45, 1).name('最大倾角 °');
fCtrl.add(params, 'maxShift', 0, 0.2, 0.005).name('平移幅度 m');
fCtrl.add(params, 'yawSpeed', 0, 180, 5).name('旋转速度 °/s');
fCtrl.add(params, 'smoothing', 0.02, 0.4, 0.01).name('平滑时间 s');
fCtrl.add(params, 'deadZone', 0, 0.3, 0.01).name('摇杆死区').onChange((v) => (input.deadZone = v));
fCtrl.add(params, 'invertY').name('反转俯仰');

const fSound = gui.addFolder('声音');
fSound.add(params, 'sound').name('启用声音').onChange((on) => {
  if (on) enableAudio().then(() => audio.setEnabled(true));
  else audio.setEnabled(false);
});
fSound.add(params, 'volume', 0, 1, 0.01).name('音量').onChange((v) => audio.setVolume(v));
fSound.add(params, 'rollingSound').name('滚动声').onChange((v) => audio.setRollingEnabled(v));

const fView = gui.addFolder('显示');
fView.add(params, 'trail').name('运动轨迹');
fView.add({
  reset: () => {
    camera.position.set(0.26, 0.23, 0.32);
    controls.target.set(0, 0, 0);
    controls.update();
  },
}, 'reset').name('重置视角');

function rebuildDish() {
  dishView.rebuild(params);
}

const timer = new THREE.Timer();
timer.connect(document);
const hudSpeed = document.querySelector('#stat-speed');
const hudImpacts = document.querySelector('#stat-impacts');
const hudState = document.querySelector('#stat-state');
const hudPad = document.querySelector('#stat-pad');
let hudTimer = 0;

function updateHud(dt, state) {
  hudTimer += dt;
  if (hudTimer < 0.1) return;
  hudTimer = 0;
  hudSpeed.textContent = `${physics.vel.length().toFixed(2)} m/s`;
  hudImpacts.textContent = String(physics.impacts);
  hudState.textContent = physics.inContact ? '接触' : '空中';
  hudPad.textContent = state.padConnected ? '已连接' : '未连接';
  if (state.padConnected) hudPad.title = state.padName;
}

renderer.setAnimationLoop(() => {
  timer.update();
  const dt = Math.min(timer.getDelta(), 0.05);
  const state = input.sample();

  if (state.reset) dropBall();
  if (state.kick) physics.kick(params.kickSpeed);

  updateDiskControl(dt, state);

  physics.updateDisk(
    dishView.group.position,
    dishView.group.quaternion,
    disk.vel,
    disk.spin,
  );
  if (!params.paused) physics.step(dt * params.timeScale);

  ball.position.copy(physics.pos);
  ball.quaternion.copy(physics.quat);
  ball.scale.setScalar(params.ballRadius);

  updateTrail();
  updateRipples(dt);
  const pan = panOf(physics.pos);
  if (params.paused) audio.updateRolling(0, false, pan);
  else audio.updateRolling(physics.rollingSpeed, physics.inContact, pan);

  updateHud(dt, state);
  controls.update();
  renderer.render(scene, camera);
});

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

window.__marble = {
  params,
  physics,
  dishView,
  ball,
  camera,
  controls,
  audio,
  input,
  rebuildDish,
  dropBall,
};
