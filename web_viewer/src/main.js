import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js';
import { JOINTS, LINK_MESHES, JOINT_NAMES } from './robotModel.js';

// ---------- scene setup ----------
const container = document.getElementById('scene-container');
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xf0f2f5);

const camera = new THREE.PerspectiveCamera(45, 1, 0.01, 50);
camera.position.set(1.3, 1.1, 1.0);

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(window.devicePixelRatio);
container.appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0, 0, 0.4);
controls.enableDamping = true;

scene.add(new THREE.HemisphereLight(0xffffff, 0x444444, 1.2));
const dirLight = new THREE.DirectionalLight(0xffffff, 1.0);
dirLight.position.set(1, 1, 2);
scene.add(dirLight);

const axes = new THREE.AxesHelper(0.3); // X=red, Y=green, Z=blue
scene.add(axes);

// ---------- reference plane (choose one of the 3 axis-pair planes) ----------
function createPlaneMesh(size, axisU, axisV, color) {
  const h = size / 2;
  const vec = (u, v) => {
    const p = { x: 0, y: 0, z: 0 };
    p[axisU] = u; p[axisV] = v;
    return [p.x, p.y, p.z];
  };
  const c = [vec(-h, -h), vec(h, -h), vec(h, h), vec(-h, h)];
  const positions = new Float32Array([...c[0], ...c[1], ...c[2], ...c[0], ...c[2], ...c[3]]);
  const geom = new THREE.BufferGeometry();
  geom.setAttribute('position', new THREE.BufferAttribute(positions, 3));
  geom.computeVertexNormals();
  return new THREE.Mesh(geom, new THREE.MeshBasicMaterial({
    color, transparent: true, opacity: 0.15, side: THREE.DoubleSide, depthWrite: false,
  }));
}

function createGridLines(size, divisions, axisU, axisV, color) {
  const vec = (u, v) => {
    const p = { x: 0, y: 0, z: 0 };
    p[axisU] = u; p[axisV] = v;
    return new THREE.Vector3(p.x, p.y, p.z);
  };
  const h = size / 2;
  const step = size / divisions;
  const points = [];
  for (let i = 0; i <= divisions; i++) {
    const u = -h + i * step;
    points.push(vec(u, -h), vec(u, h));
    points.push(vec(-h, u), vec(h, u));
  }
  const geom = new THREE.BufferGeometry().setFromPoints(points);
  return new THREE.LineSegments(geom, new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.5 }));
}

const PLANE_DEFS = [
  { key: 'XY', axisU: 'x', axisV: 'y', color: 0x3b82f6, label: 'XY (mặt sàn, Z=0)' },
  { key: 'XZ', axisU: 'x', axisV: 'z', color: 0x10b981, label: 'XZ (Y=0)' },
  { key: 'YZ', axisU: 'y', axisV: 'z', color: 0xf59e0b, label: 'YZ (X=0)' },
];
const PLANE_SIZE = 1.6;
const planeGroups = {};
PLANE_DEFS.forEach(def => {
  const g = new THREE.Group();
  g.add(createPlaneMesh(PLANE_SIZE, def.axisU, def.axisV, def.color));
  g.add(createGridLines(PLANE_SIZE, 16, def.axisU, def.axisV, def.color));
  g.visible = def.key === 'XY';
  scene.add(g);
  planeGroups[def.key] = g;
});

const planeSelector = document.getElementById('plane-selector');
PLANE_DEFS.forEach(def => {
  const btn = document.createElement('button');
  btn.textContent = def.label;
  btn.className = 'plane-btn' + (def.key === 'XY' ? ' active' : '');
  btn.style.setProperty('--accent', `#${def.color.toString(16).padStart(6, '0')}`);
  btn.addEventListener('click', () => {
    PLANE_DEFS.forEach(d => { planeGroups[d.key].visible = (d.key === def.key); });
    planeSelector.querySelectorAll('.plane-btn').forEach(b => b.classList.remove('active'));
    btn.classList.add('active');
  });
  planeSelector.appendChild(btn);
});

// ---------- load robot ----------
const loader = new STLLoader();
const material = new THREE.MeshStandardMaterial({ color: 0xb8bcc2, metalness: 0.3, roughness: 0.5 });
const eeMaterial = new THREE.MeshStandardMaterial({ color: 0x3b82f6, metalness: 0.3, roughness: 0.5 });

function loadMesh(url) {
  return new Promise((resolve, reject) => {
    loader.load(url, (geometry) => resolve(geometry), undefined, reject);
  });
}

const linkGroups = {};   // link name -> THREE.Group whose local frame IS that link's frame
const jointGroups = {};  // joint name -> THREE.Group that applies the joint's rotation

async function buildRobot() {
  linkGroups['base_link'] = new THREE.Group();
  scene.add(linkGroups['base_link']);

  for (const joint of JOINTS) {
    const originGroup = new THREE.Group();
    originGroup.position.set(...joint.xyz);
    // URDF rpy is a fixed-axis (extrinsic) rotation R = Rz(yaw)*Ry(pitch)*Rx(roll).
    // THREE.Euler's 'ZYX' order produces exactly that matrix (verified
    // numerically against the URDF formula - 'XYZ' does NOT match).
    originGroup.rotation.set(joint.rpy[0], joint.rpy[1], joint.rpy[2], 'ZYX');
    linkGroups[joint.parent].add(originGroup);

    let frameForChild;
    if (joint.type === 'revolute') {
      const rotGroup = new THREE.Group();
      originGroup.add(rotGroup);
      jointGroups[joint.name] = rotGroup;
      frameForChild = rotGroup;
    } else {
      frameForChild = originGroup;
    }

    const childGroup = new THREE.Group();
    frameForChild.add(childGroup);
    linkGroups[joint.child] = childGroup;
  }

  // attach meshes
  for (const [linkName, url] of Object.entries(LINK_MESHES)) {
    const geometry = await loadMesh(url);
    geometry.computeVertexNormals();
    const mesh = new THREE.Mesh(geometry, linkName === 'end_effector' ? eeMaterial : material);
    linkGroups[linkName].add(mesh);
  }
}

// ---------- UI: sliders ----------
const panel = document.getElementById('controls');
const sliderState = {};

JOINT_NAMES.forEach((name, idx) => {
  const joint = JOINTS.find(j => j.name === name);
  const [lo, hi] = joint.limit;

  const row = document.createElement('div');
  row.className = 'joint-row';

  const label = document.createElement('label');
  label.textContent = `J${idx + 1}`;
  row.appendChild(label);

  const slider = document.createElement('input');
  slider.type = 'range';
  slider.min = lo;
  slider.max = hi;
  slider.step = 0.001;
  slider.value = 0;
  row.appendChild(slider);

  const valueLabel = document.createElement('span');
  valueLabel.className = 'value-label';
  valueLabel.textContent = '0.0°';
  row.appendChild(valueLabel);

  slider.addEventListener('input', () => {
    const rad = parseFloat(slider.value);
    sliderState[name] = rad;
    if (jointGroups[name]) jointGroups[name].rotation.z = rad;
    valueLabel.textContent = `${(rad * 180 / Math.PI).toFixed(1)}°`;
    updateReadout();
  });

  panel.appendChild(row);
  sliderState[name] = 0;
});

const resetBtn = document.getElementById('reset-btn');
resetBtn.addEventListener('click', () => {
  panel.querySelectorAll('input[type=range]').forEach((slider, idx) => {
    slider.value = 0;
    slider.dispatchEvent(new Event('input'));
  });
});

const readout = document.getElementById('ee-readout');
function updateReadout() {
  if (!linkGroups['end_effector']) return;
  const m = new THREE.Matrix4();
  linkGroups['end_effector'].updateWorldMatrix(true, false);
  m.copy(linkGroups['end_effector'].matrixWorld);
  const pos = new THREE.Vector3();
  const quat = new THREE.Quaternion();
  const scale = new THREE.Vector3();
  m.decompose(pos, quat, scale);
  const euler = new THREE.Euler().setFromQuaternion(quat, 'ZYX');
  readout.textContent =
    `End-effector position (m): x=${pos.x.toFixed(4)}  y=${pos.y.toFixed(4)}  z=${pos.z.toFixed(4)}\n` +
    `Orientation (rad, XYZ euler): r=${euler.x.toFixed(3)}  p=${euler.y.toFixed(3)}  y=${euler.z.toFixed(3)}`;
}

// ---------- resize + render loop ----------
function resize() {
  const w = container.clientWidth;
  const h = container.clientHeight;
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  renderer.setSize(w, h);
}
window.addEventListener('resize', resize);

buildRobot().then(() => {
  resize();
  updateReadout();
  animate();
});

function animate() {
  requestAnimationFrame(animate);
  controls.update();
  renderer.render(scene, camera);
}
