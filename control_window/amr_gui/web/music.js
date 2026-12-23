// music.js - the robot's band, only in the "Rock show" look.
// It plays while the REAL robot moves (measured speed), and it is quiet when the robot stands still.
//   band   drums, bass, guitars       always while moving
//   lead   the singing guitar         while the robot follows a lane
//   change extra drums and guitar     while the robot changes the lane
//   end    the last chord             after FINISHED
// The song "Follow the Tape" was made only for this robot.
const PARTS = ['band', 'lead', 'change', 'end'];
const QUIET_AFTER = 0.4;            // s without movement -> the band stops

export class Music {
  constructor() {
    this.on = true; this.volume = 0.6; this.rock = false; this.playing = false;
    this.place = 0; this.lastMove = -9; this.ended = false; this.sound = {};
    try {
      const m = JSON.parse(localStorage.getItem('music') || '{}');
      if (typeof m.on === 'boolean') this.on = m.on;
      if (m.volume >= 0 && m.volume <= 1) this.volume = m.volume;
    } catch { /* not important */ }
    // A browser allows sound only after the first click or key.
    for (const e of ['pointerdown', 'keydown']) addEventListener(e, () => this.wake(), true);
  }

  save() { try { localStorage.setItem('music', JSON.stringify({ on: this.on, volume: this.volume })); } catch { /* not important */ } }

  wake() {
    if (!this.rock || !this.on) return;
    if (!this.ctx) {
      const C = window.AudioContext || window.webkitAudioContext;
      if (!C) return;
      const c = this.ctx = new C(), soft = c.createDynamicsCompressor();
      this.main = c.createGain(); this.main.gain.value = this.volume ** 2;
      this.ears = c.createAnalyser(); this.ears.fftSize = 512; this.ears.smoothingTimeConstant = 0.55;
      soft.threshold.value = -8; soft.ratio.value = 6; soft.attack.value = 0.003; soft.release.value = 0.12;
      this.main.connect(soft).connect(c.destination); this.main.connect(this.ears);
      this.load();
    }
    if (this.ctx.state === 'suspended') this.ctx.resume().catch(() => {});
  }

  load() {
    for (const p of PARTS) (async () => {
      for (let i = 0; i < 6 && !this.sound[p]; i++) {
        try {
          const r = await fetch(`music/${p}.ogg`);
          if (!r.ok) throw 0;
          this.sound[p] = await this.ctx.decodeAudioData(await r.arrayBuffer());
        } catch { await new Promise(f => setTimeout(f, 1500)); }
      }
    })();
  }

  get ready() { return this.ctx?.state === 'running' && this.sound.band && this.sound.lead && this.sound.change; }

  // called 20 times per second with the newest numbers
  update(s, theme) {
    const { run, twin: t, link } = s, now = performance.now() / 1000;
    this.rock = theme === 'rock';
    const live = link === 'on' && run.alive && run.state === 'running' && !t.finished;
    if (live && (Math.abs(t.v) > 0.03 || Math.abs(t.w) > 0.3)) this.lastMove = now;
    if (!run.alive && !t.finished) this.place = 0;                   // a new run starts the song again
    if (live) this.ended = false;
    const wanted = this.rock && this.on && live && t.moving && now - this.lastMove < QUIET_AFTER;

    if (wanted && !this.playing && this.ready) this.start();
    if (!wanted && this.playing) this.pause(t.finished ? 0.03 : 0.18);
    if (t.finished && !this.ended) {                                 // the last chord, one time
      this.ended = true;
      if (this.rock && this.on && this.heard && this.ready && this.sound.end) this.once('end');
      this.heard = false;
    }
    if (this.playing) {
      this.fade(this.gains.lead, t.changing ? 0 : 1, 0.06);
      this.fade(this.gains.change, t.changing ? 1 : 0, t.changing ? 0.02 : 0.15);
    }
  }

  fade(g, v, s) { g.gain.setTargetAtTime(v, this.ctx.currentTime, s); }

  start() {
    const c = this.ctx, at = c.currentTime + 0.03;
    this.gains = {}; this.sources = [];
    this.group = c.createGain(); this.group.gain.setValueAtTime(0, at); this.group.gain.linearRampToValueAtTime(1, at + 0.03);
    this.group.connect(this.main);
    for (const p of ['band', 'lead', 'change']) {                    // all three start together: always on the beat
      const s = c.createBufferSource(), g = c.createGain();
      s.buffer = this.sound[p]; s.loop = true; g.gain.value = p === 'change' ? 0 : 1;
      s.connect(g).connect(this.group); s.start(at, this.place % s.buffer.duration);
      this.gains[p] = g; this.sources.push(s);
    }
    this.began = at; this.playing = true; this.heard = true;
  }

  pause(s) {                                                         // remembers the place in the song
    const c = this.ctx, t = c.currentTime;
    this.place = (this.place + Math.max(0, t - this.began)) % this.sound.band.duration;
    this.group.gain.cancelScheduledValues(t); this.group.gain.setTargetAtTime(0, t, s / 3);
    for (const x of this.sources) x.stop(t + s * 2);
    this.playing = false;
  }

  once(p) { const s = this.ctx.createBufferSource(); s.buffer = this.sound[p]; s.connect(this.main); s.start(); }

  setOn(v) { this.on = v; this.save(); if (v) this.wake(); else if (this.playing) this.pause(0.1); }
  setVolume(v) { this.volume = v; this.save(); if (this.ctx) this.fade(this.main, v ** 2, 0.03); }

  // how strong is the bass drum now? 0..1, for the loudspeakers in the 3D picture
  beat() {
    if (!this.playing) return 0;
    const a = this.bins ||= new Uint8Array(this.ears.frequencyBinCount);
    this.ears.getByteFrequencyData(a);
    return Math.max(0, Math.min(1, ((a[0] + a[1]) / 510 - 0.62) * 3.2));
  }
}
