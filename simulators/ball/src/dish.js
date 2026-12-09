import * as THREE from 'three';

export function curvatureOf(R, d) {
  return (R * R + d * d) / (2 * Math.max(d, 1e-4));
}

function floorGeometry(R, d, segments = 128, rings = 32) {
  const Rc = curvatureOf(R, d);
  const yc = Rc - d;
  const positions = [0, yc - Rc, 0];
  const indices = [];

  for (let i = 1; i <= rings; i++) {
    const r = (R * i) / rings;
    const y = yc - Math.sqrt(Math.max(Rc * Rc - r * r, 0));
    for (let j = 0; j < segments; j++) {
      const a = (j / segments) * Math.PI * 2;
      positions.push(Math.cos(a) * r, y, Math.sin(a) * r);
    }
  }

  const start = (ring) => 1 + (ring - 1) * segments;
  for (let j = 0; j < segments; j++) {
    const j2 = (j + 1) % segments;
    indices.push(0, start(1) + j2, start(1) + j);
  }
  for (let i = 1; i < rings; i++) {
    for (let j = 0; j < segments; j++) {
      const j2 = (j + 1) % segments;
      const a = start(i) + j;
      const b = start(i) + j2;
      const c = start(i + 1) + j2;
      const e = start(i + 1) + j;
      indices.push(a, b, e, b, c, e);
    }
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute(
    'position',
    new THREE.Float32BufferAttribute(positions, 3),
  );
  geo.setIndex(indices);
  geo.computeVertexNormals();
  return geo;
}

function ballTexture() {
  const size = 512;
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = size;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = '#e9edf2';
  ctx.fillRect(0, 0, size, size);

  for (let i = 0; i < 220; i++) {
    const x = Math.random() * size;
    const y = Math.random() * size;
    const r = 1 + Math.random() * 9;
    const a = 0.03 + Math.random() * 0.08;
    ctx.fillStyle = `rgba(70, 82, 96, ${a})`;
    ctx.beginPath();
    ctx.arc(x, y, r, 0, Math.PI * 2);
    ctx.fill();
  }
  for (let i = 0; i < 26; i++) {
    const x = Math.random() * size;
    const y = Math.random() * size;
    ctx.fillStyle = `rgba(30, 38, 48, ${0.18 + Math.random() * 0.2})`;
    ctx.beginPath();
    ctx.arc(x, y, 1 + Math.random() * 2.5, 0, Math.PI * 2);
    ctx.fill();
  }

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 8;
  return tex;
}

export function createBall() {
  const geo = new THREE.SphereGeometry(1, 64, 48);
  const mat = new THREE.MeshStandardMaterial({
    color: 0xdfe6ee,
    metalness: 0.92,
    roughness: 0.2,
    map: ballTexture(),
    envMapIntensity: 1.25,
  });
  const mesh = new THREE.Mesh(geo, mat);
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  return mesh;
}

export function createTable() {
  const size = 512;
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = size;
  const ctx = canvas.getContext('2d');
  const grad = ctx.createRadialGradient(
    size / 2,
    size / 2,
    size * 0.05,
    size / 2,
    size / 2,
    size * 0.5,
  );
  grad.addColorStop(0, '#2b3442');
  grad.addColorStop(0.55, '#161c26');
  grad.addColorStop(1, '#07090d');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, size, size);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;

  const geo = new THREE.CircleGeometry(3, 96);
  const mat = new THREE.MeshStandardMaterial({
    map: tex,
    roughness: 0.95,
    metalness: 0,
  });
  const mesh = new THREE.Mesh(geo, mat);
  mesh.rotation.x = -Math.PI / 2;
  mesh.receiveShadow = true;
  return mesh;
}

export class DishView {
  constructor() {
    this.group = new THREE.Group();
    this.meshes = [];
    this.ceramic = new THREE.MeshStandardMaterial({
      color: 0xcac4b8,
      roughness: 0.58,
      metalness: 0.05,
      envMapIntensity: 0.6,
      side: THREE.DoubleSide,
    });
    this.underside = new THREE.MeshStandardMaterial({
      color: 0x8e8a80,
      roughness: 0.75,
      metalness: 0.05,
      envMapIntensity: 0.4,
      side: THREE.DoubleSide,
    });
    this.rim = new THREE.MeshStandardMaterial({
      color: 0xcbd2da,
      roughness: 0.28,
      metalness: 0.9,
      envMapIntensity: 1.1,
    });
  }

  rebuild(params) {
    for (const mesh of this.meshes) {
      this.group.remove(mesh);
      mesh.geometry.dispose();
    }
    this.meshes = [];

    const { plateRadius: R, plateDepth: d, wallHeight: H } = params;
    const thickness = 0.01;

    const floor = new THREE.Mesh(floorGeometry(R, d), this.ceramic);
    floor.receiveShadow = true;
    floor.name = 'floor';
    this._add(floor);

    const wall = new THREE.Mesh(
      new THREE.CylinderGeometry(R, R, H, 128, 1, true),
      this.ceramic,
    );
    wall.position.y = H / 2;
    wall.receiveShadow = true;
    this._add(wall);

    const outerBottom = -d - 0.02;
    const outer = new THREE.Mesh(
      new THREE.CylinderGeometry(
        R + thickness,
        R + thickness,
        H - outerBottom,
        96,
        1,
        true,
      ),
      this.underside,
    );
    outer.position.y = (H + outerBottom) / 2;
    outer.receiveShadow = true;
    outer.castShadow = true;
    this._add(outer);

    const bottom = new THREE.Mesh(
      new THREE.CircleGeometry(R + thickness, 96),
      this.underside,
    );
    bottom.rotation.x = Math.PI / 2;
    bottom.position.y = outerBottom;
    this._add(bottom);

    const lip = new THREE.Mesh(
      new THREE.TorusGeometry(R + thickness / 2, thickness * 0.55, 14, 128),
      this.rim,
    );
    lip.rotation.x = Math.PI / 2;
    lip.position.y = H;
    lip.castShadow = true;
    this._add(lip);
  }

  _add(mesh) {
    this.group.add(mesh);
    this.meshes.push(mesh);
  }
}
