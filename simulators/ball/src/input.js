function applyDeadZone(v, dz) {
  const a = Math.abs(v);
  if (a < dz) return 0;
  return Math.sign(v) * ((a - dz) / (1 - dz));
}

const clamp1 = (v) => Math.max(-1, Math.min(1, v));

export class Input {
  constructor() {
    this.keys = new Set();
    this.pending = { kick: false, reset: false };
    this.prevA = false;
    this.prevB = false;
    this.pad = null;
    this.padName = '';
    this.deadZone = 0.08;

    window.addEventListener('keydown', (e) => {
      if (
        ['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight', 'Space'].includes(
          e.code,
        )
      ) {
        e.preventDefault();
      }
      if (e.repeat) return;
      this.keys.add(e.code);
      if (e.code === 'Space') this.pending.kick = true;
      if (e.code === 'KeyR') this.pending.reset = true;
    });
    window.addEventListener('keyup', (e) => this.keys.delete(e.code));
    window.addEventListener('blur', () => this.keys.clear());

    const refresh = () => this._pollPad();
    window.addEventListener('gamepadconnected', refresh);
    window.addEventListener('gamepaddisconnected', refresh);
    this._pollPad();
  }

  _pollPad() {
    const pads = navigator.getGamepads ? navigator.getGamepads() : [];
    this.pad = null;
    for (const pad of pads) {
      if (pad && pad.connected) {
        this.pad = pad;
        this.padName = pad.id;
        break;
      }
    }
    if (!this.pad) {
      this.padName = '';
      this.prevA = false;
      this.prevB = false;
    }
  }

  sample() {
    const k = this.keys;
    let tiltX = (k.has('KeyD') ? 1 : 0) - (k.has('KeyA') ? 1 : 0);
    let tiltY = (k.has('KeyS') ? 1 : 0) - (k.has('KeyW') ? 1 : 0);
    let moveX =
      (k.has('ArrowRight') ? 1 : 0) - (k.has('ArrowLeft') ? 1 : 0);
    let moveY = (k.has('ArrowDown') ? 1 : 0) - (k.has('ArrowUp') ? 1 : 0);
    let yaw = (k.has('KeyE') ? 1 : 0) - (k.has('KeyQ') ? 1 : 0);
    let kick = this.pending.kick;
    let reset = this.pending.reset;
    this.pending.kick = false;
    this.pending.reset = false;

    const pad = this.pad;
    if (pad) {
      const a = pad.axes;
      const b = pad.buttons;
      tiltX += applyDeadZone(a[0] ?? 0, this.deadZone);
      tiltY += applyDeadZone(a[1] ?? 0, this.deadZone);
      moveX += applyDeadZone(a[2] ?? 0, this.deadZone);
      moveY += applyDeadZone(a[3] ?? 0, this.deadZone);
      yaw += (b[5]?.value ?? 0) - (b[4]?.value ?? 0);

      const aDown = !!b[0]?.pressed;
      const bDown = !!b[1]?.pressed;
      if (aDown && !this.prevA) kick = true;
      if (bDown && !this.prevB) reset = true;
      this.prevA = aDown;
      this.prevB = bDown;
    }

    return {
      tiltX: clamp1(tiltX),
      tiltY: clamp1(tiltY),
      moveX: clamp1(moveX),
      moveY: clamp1(moveY),
      yaw: clamp1(yaw),
      kick,
      reset,
      padConnected: !!pad,
      padName: this.padName,
    };
  }
}
