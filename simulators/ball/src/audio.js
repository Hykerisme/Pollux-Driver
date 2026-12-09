const clamp = (v, a, b) => Math.max(a, Math.min(b, v));

export class SoundEngine {
  constructor() {
    this.ctx = null;
    this.master = null;
    this.noise = null;
    this.enabled = true;
    this.volume = 0.7;
    this.rollingEnabled = true;
    this.rolling = null;
    this.lastImpact = -1;
  }

  async ensure() {
    if (!this.ctx) {
      const Ctx = window.AudioContext || window.webkitAudioContext;
      if (!Ctx) return false;
      this.ctx = new Ctx();
      const comp = this.ctx.createDynamicsCompressor();
      comp.threshold.value = -20;
      comp.ratio.value = 5;
      comp.attack.value = 0.003;
      comp.release.value = 0.18;

      this.master = this.ctx.createGain();
      this.master.gain.value = this.enabled ? this.volume : 0;
      this.master.connect(comp).connect(this.ctx.destination);

      this.noise = this._makeNoise(1.2);
      this._buildRolling();
    }
    if (this.ctx.state === 'suspended') {
      try {
        await this.ctx.resume();
      } catch {
        return false;
      }
    }
    return true;
  }

  _makeNoise(seconds) {
    const len = Math.floor(this.ctx.sampleRate * seconds);
    const buffer = this.ctx.createBuffer(1, len, this.ctx.sampleRate);
    const data = buffer.getChannelData(0);
    for (let i = 0; i < len; i++) data[i] = Math.random() * 2 - 1;
    return buffer;
  }

  _buildRolling() {
    const src = this.ctx.createBufferSource();
    src.buffer = this.noise;
    src.loop = true;

    const filter = this.ctx.createBiquadFilter();
    filter.type = 'bandpass';
    filter.frequency.value = 420;
    filter.Q.value = 0.9;

    const gain = this.ctx.createGain();
    gain.gain.value = 0;

    const pan = this.ctx.createStereoPanner();

    src.connect(filter).connect(gain).connect(pan).connect(this.master);
    src.start();
    this.rolling = { filter, gain, pan };
  }

  setEnabled(on) {
    this.enabled = on;
    if (!this.master) return;
    const t = this.ctx.currentTime;
    this.master.gain.setTargetAtTime(
      on ? this.volume : 0,
      t,
      0.05,
    );
  }

  setVolume(v) {
    this.volume = v;
    if (!this.master || !this.enabled) return;
    this.master.gain.setTargetAtTime(v, this.ctx.currentTime, 0.05);
  }

  setRollingEnabled(on) {
    this.rollingEnabled = on;
    if (!on) this.updateRolling(0, false, 0);
  }

  updateRolling(speed, active, pan = 0) {
    if (!this.rolling) return;
    const t = this.ctx.currentTime;
    const target =
      active && this.enabled && this.rollingEnabled
        ? Math.min(Math.max(speed, 0) * 0.028, 0.07)
        : 0;
    this.rolling.gain.gain.setTargetAtTime(target, t, 0.07);
    this.rolling.filter.frequency.setTargetAtTime(
      340 + Math.min(speed, 4) * 190,
      t,
      0.1,
    );
    this.rolling.pan.pan.setTargetAtTime(clamp(pan, -1, 1), t, 0.12);
  }

  impact(speed, type, pan = 0) {
    if (!this.ctx || !this.enabled) return;
    const now = this.ctx.currentTime;
    if (now - this.lastImpact < 0.024) return;
    this.lastImpact = now;

    const power = clamp(speed / 3.2, 0.08, 1);
    const g = Math.pow(power, 1.35) * 0.85;
    const wall = type === 'wall';

    const panner = this.ctx.createStereoPanner();
    panner.pan.value = clamp(pan, -1, 1);
    panner.connect(this.master);

    const src = this.ctx.createBufferSource();
    src.buffer = this.noise;
    src.playbackRate.value = 0.7 + Math.random() * 0.6;
    const band = this.ctx.createBiquadFilter();
    band.type = 'bandpass';
    band.Q.value = 1.2;
    band.frequency.value = (wall ? 2200 : 900) * (0.9 + Math.random() * 0.2);
    const nGain = this.ctx.createGain();
    const nDur = wall ? 0.065 : 0.1;
    nGain.gain.setValueAtTime(g * 0.9, now);
    nGain.gain.exponentialRampToValueAtTime(0.0001, now + nDur);
    src.connect(band).connect(nGain).connect(panner);
    src.start(now);
    src.stop(now + nDur + 0.02);

    const osc = this.ctx.createOscillator();
    osc.type = 'triangle';
    const base = wall ? 2500 : 1250;
    osc.frequency.setValueAtTime(base * (0.85 + Math.random() * 0.3), now);
    osc.frequency.exponentialRampToValueAtTime(base * 0.55, now + 0.09);
    const oGain = this.ctx.createGain();
    oGain.gain.setValueAtTime(g * 0.26, now);
    oGain.gain.exponentialRampToValueAtTime(0.0001, now + 0.12);
    osc.connect(oGain).connect(panner);
    osc.start(now);
    osc.stop(now + 0.14);

    if (!wall) {
      const thud = this.ctx.createOscillator();
      thud.type = 'sine';
      thud.frequency.setValueAtTime(175, now);
      thud.frequency.exponentialRampToValueAtTime(90, now + 0.1);
      const tGain = this.ctx.createGain();
      tGain.gain.setValueAtTime(g * 0.5, now);
      tGain.gain.exponentialRampToValueAtTime(0.0001, now + 0.13);
      thud.connect(tGain).connect(panner);
      thud.start(now);
      thud.stop(now + 0.15);
    }
  }
}
