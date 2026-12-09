import * as THREE from 'three';

// 刚性球在运动学圆盘上的碰撞。圆盘局部坐标：+Y 朝上，盘沿位于 y=0，
// 底面是以 S=(0, yc, 0) 为球心、半径 Rc 的球冠。碗内自由空间是球冠内侧，
// 约束为 |B - S| <= Rc - r，底面碰撞退化成一次球-球检测。
export class MarblePhysics {
  constructor(params) {
    this.params = params;
    this.pos = new THREE.Vector3();
    this.vel = new THREE.Vector3();
    this.spin = new THREE.Vector3();
    this.quat = new THREE.Quaternion();

    this.diskPos = new THREE.Vector3();
    this.diskQuat = new THREE.Quaternion();
    this.invDiskQuat = new THREE.Quaternion();
    this.diskVel = new THREE.Vector3();
    this.diskSpin = new THREE.Vector3();

    this.impacts = 0;
    this.inContact = false;
    this.floorContact = false;
    this.wallContact = false;
    this.rollingSpeed = 0;
    this.onImpact = null;
    this.onReset = null;

    this.reset();
  }

  get curvatureRadius() {
    const { plateRadius: R, plateDepth: d } = this.params;
    return (R * R + d * d) / (2 * Math.max(d, 1e-4));
  }

  get sphereCenterY() {
    return this.curvatureRadius - this.params.plateDepth;
  }

  updateDisk(pos, quat, vel, spin) {
    this.diskPos.copy(pos);
    this.diskQuat.copy(quat);
    this.invDiskQuat.copy(quat).invert();
    this.diskVel.copy(vel);
    this.diskSpin.copy(spin);
  }

  reset(height = 0.15) {
    this.pos
      .set(0, height, 0)
      .applyQuaternion(this.diskQuat)
      .add(this.diskPos);
    this.vel.set(0, 0, 0);
    this.spin.set(0, 0, 0);
    this.quat.identity();
    this.impacts = 0;
    this.inContact = false;
    this.floorContact = false;
    this.wallContact = false;
    this.rollingSpeed = 0;
    if (this.onReset) this.onReset();
  }

  kick(speed = 2.4) {
    const dir = new THREE.Vector3(
      this.pos.x - this.diskPos.x,
      0,
      this.pos.z - this.diskPos.z,
    );
    if (dir.lengthSq() < 1e-8) dir.set(1, 0, 0);
    dir.normalize();
    this.vel.addScaledVector(dir, speed);
    const roll = speed / Math.max(this.params.ballRadius, 1e-4);
    this.spin.x += dir.z * roll;
    this.spin.z -= dir.x * roll;
  }

  step(dt) {
    if (dt <= 0) return;
    const n = Math.max(1, Math.round(this.params.substeps));
    const h = dt / n;
    this.inContact = false;
    this.rollingSpeed = 0;
    for (let i = 0; i < n; i++) this._substep(h);

    if (!Number.isFinite(this.pos.x + this.pos.y + this.pos.z)) this.reset();
  }

  _substep(h) {
    const p = this.params;
    const prevFloor = this.floorContact;
    const prevWall = this.wallContact;
    const prevLocal = this.pos
      .clone()
      .sub(this.diskPos)
      .applyQuaternion(this.invDiskQuat);

    this.vel.y -= p.gravity * h;
    this.vel.multiplyScalar(Math.exp(-p.drag * h));
    this.pos.addScaledVector(this.vel, h);

    const w = this.spin.length();
    if (w > 1e-7) {
      const dq = new THREE.Quaternion().setFromAxisAngle(
        this.spin.clone().multiplyScalar(1 / w),
        w * h,
      );
      this.quat.premultiply(dq).normalize();
    }

    this._collide(prevFloor, prevWall, prevLocal);

    const max = p.maxSpeed;
    if (this.vel.lengthSq() > max * max) this.vel.setLength(max);

    if (this.inContact && p.rollingResistance > 0) {
      const k = Math.exp(-p.rollingResistance * h);
      this.vel.x *= k;
      this.vel.z *= k;
      this.spin.multiplyScalar(k);
    }
  }

  _collide(prevFloor, prevWall, prevLocal) {
    const p = this.params;
    const rb = p.ballRadius;
    const R = p.plateRadius;
    const Rc = this.curvatureRadius;
    this.floorContact = false;
    this.wallContact = false;
    const prevRh = Math.hypot(prevLocal.x, prevLocal.z);

    const local = this.pos
      .clone()
      .sub(this.diskPos)
      .applyQuaternion(this.invDiskQuat);
    const rh = Math.hypot(local.x, local.z);

    // 底面球冠
    const S = new THREE.Vector3(0, this.sphereCenterY, 0)
      .applyQuaternion(this.diskQuat)
      .add(this.diskPos);
    const delta = S.clone().sub(this.pos);
    const dist = delta.length();
    const limit = Rc - rb;
    if (rh <= R + 1e-6 && dist > 1e-6 && dist > limit) {
      const n = delta.multiplyScalar(1 / dist);
      this.pos.addScaledVector(n, dist - limit);
      this._resolve(
        n,
        this.pos.clone().addScaledVector(n, -rb),
        'floor',
        !prevFloor,
      );
      this.floorContact = true;
    }

    // 侧壁。用上一步半径做连续检测，避免快速球跳过薄壁。
    if (
      local.y < p.wallHeight &&
      prevRh <= R - rb + 1e-6 &&
      rh > R - rb &&
      rh > 1e-6
    ) {
      const nLocal = new THREE.Vector3(-local.x / rh, 0, -local.z / rh);
      const n = nLocal.applyQuaternion(this.diskQuat);
      this.pos.addScaledVector(n, rh - (R - rb));
      this._resolve(
        n,
        this.pos.clone().addScaledVector(n, -rb),
        'wall',
        !prevWall,
      );
      this.wallContact = true;
    }

    // 盘沿唇口
    if (rh > 1e-6) {
      const phi = Math.atan2(local.z, local.x);
      const lip = new THREE.Vector3(
        Math.cos(phi) * R,
        p.wallHeight,
        Math.sin(phi) * R,
      )
        .applyQuaternion(this.diskQuat)
        .add(this.diskPos);
      const off = this.pos.clone().sub(lip);
      const d = off.length();
      if (d > 1e-6 && d < rb) {
        const n = off.multiplyScalar(1 / d);
        this.pos.addScaledVector(n, rb - d);
        this._resolve(n, lip, 'wall', !prevWall);
        this.wallContact = true;
      }
    }

    this.inContact = this.floorContact || this.wallContact;
    if (this.inContact) {
      this.rollingSpeed = Math.max(this.rollingSpeed, this.vel.length());
    }

    if (p.autoReset) {
      const below =
        local.y < -p.plateDepth - 0.4 || rh > R + 0.35;
      if (below) this.reset();
    }
  }

  _resolve(n, contact, type, fresh) {
    const p = this.params;
    const rb = p.ballRadius;
    const isWall = type === 'wall';
    const e = isWall ? p.restitutionWall : p.restitutionFloor;
    const mu = isWall ? p.frictionWall : p.frictionFloor;

    const rVec = contact.clone().sub(this.pos);
    const vBall = this.vel
      .clone()
      .add(new THREE.Vector3().crossVectors(this.spin, rVec));
    const vDisk = this.diskVel
      .clone()
      .add(
        new THREE.Vector3().crossVectors(
          this.diskSpin,
          contact.clone().sub(this.diskPos),
        ),
      );
    const rel = vBall.sub(vDisk);
    const vn = rel.dot(n);

    if (vn > 0) return;

    const speed = -vn;
    const eEff = speed < p.restitutionThreshold ? 0 : e;
    const jn = -(1 + eEff) * vn;
    this.vel.addScaledVector(n, jn);

    const vt = rel.addScaledVector(n, -vn);
    const vtLen = vt.length();
    if (vtLen > 1e-6 && mu > 0) {
      const t = vt.multiplyScalar(1 / vtLen);
      // 实心球在接触点的等效质量 2/7 m（m=1）
      const jt = Math.min(vtLen * (2 / 7), mu * jn);
      const J = t.multiplyScalar(-jt);
      this.vel.add(J);
      const invI = 1 / (0.4 * rb * rb);
      this.spin.add(
        new THREE.Vector3().crossVectors(rVec, J).multiplyScalar(invI),
      );
    }

    if ((fresh || speed > 0.4) && speed > 0.06) {
      this.impacts++;
      if (this.onImpact) {
        this.onImpact({
          speed,
          type,
          point: contact.clone(),
          normal: n.clone(),
        });
      }
    }
  }
}
