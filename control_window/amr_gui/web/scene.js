// scene.js - the 3D track and robot. Units: metres. x forward, y left, z up (like ROS).
import * as T from './lib/three.module.min.js';
import { OrbitControls } from './lib/OrbitControls.js';
import { GLTFLoader } from './lib/GLTFLoader.js';

const WHEEL_R = 0.0325, WHEEL_SEP = 0.365;          // the real robot
const CAD_WHEEL_R = 0.049;                          // wheel size in the SolidWorks files
const LIFT = 0.047;                                 // body height, so it does not touch the floor
const SENSOR = [0.225, 0.122], CAMERA = [0.23, 0.241, 0.617];
const TAPE = 0.016, BOX = [0.25, 0.25, 0.25];       // box size: only a guess, sonar can't measure it
const still = matchMedia('(prefers-reduced-motion: reduce)').matches;

const mat = (color, rough = 0.7, more = {}) => new T.MeshStandardMaterial({ color, roughness: rough, ...more });

function box3(x, y, z, material) {
  const m = new T.Mesh(new T.BoxGeometry(x, y, z), material);
  m.castShadow = m.receiveShadow = true;
  return m;
}

function floorPicture() {                           // 2 x 2 tiles, 40 cm each, dark red
  const c = Object.assign(document.createElement('canvas'), { width: 512, height: 512 });
  const g = c.getContext('2d');
  for (let i = 0; i < 4; i++) {
    g.fillStyle = ['#8f4a42', '#8a463f', '#8c4840', '#934d45'][i];
    g.fillRect((i % 2) * 256, (i >> 1) * 256, 256, 256);
  }
  g.strokeStyle = '#74382f'; g.lineWidth = 4;
  g.strokeRect(0, 0, 256, 256); g.strokeRect(256, 256, 256, 256);
  g.strokeRect(256, 0, 256, 256); g.strokeRect(0, 256, 256, 256);
  const t = new T.CanvasTexture(c);
  t.colorSpace = T.SRGBColorSpace; t.wrapS = t.wrapT = T.RepeatWrapping; t.anisotropy = 8;
  t.repeat.set(26 / 0.8, 14 / 0.8);
  return t;
}

function floorNumber(text) {
  const c = Object.assign(document.createElement('canvas'), { width: 128, height: 64 });
  const g = c.getContext('2d');
  g.fillStyle = '#f3c21b'; g.fillRect(0, 0, 128, 64);
  g.fillStyle = '#202326'; g.font = '600 44px Barlow, sans-serif'; g.textAlign = 'center';
  g.fillText(text, 64, 48);
  const t = new T.CanvasTexture(c); t.colorSpace = T.SRGBColorSpace;
  const m = new T.Mesh(new T.PlaneGeometry(0.2, 0.1), new T.MeshStandardMaterial({ map: t, roughness: 0.8 }));
  m.rotation.z = -Math.PI / 2;                      // readable from behind the robot
  return m;
}

// ------------------------------------------------------------------ night city
const canvasOf = (w, h) => { const c = Object.assign(document.createElement('canvas'), { width: w, height: h }); return [c, c.getContext('2d')]; };
const pictureOf = c => { const t = new T.CanvasTexture(c); t.colorSpace = T.SRGBColorSpace; t.anisotropy = 8; return t; };

function dusk() {                                   // sky: dark blue at the top, warm at the ground
  const [c, g] = canvasOf(16, 512), s = g.createLinearGradient(0, 0, 0, 512);
  [[0, '#0d1238'], [0.3, '#27206b'], [0.43, '#6b3a9c'], [0.5, '#ff8a5c'], [0.52, '#2a2360'], [1, '#14173d']].forEach(p => s.addColorStop(...p));
  g.fillStyle = s; g.fillRect(0, 0, 16, 512);
  return pictureOf(c);
}

function street() {                                 // printed comic paper: ink dots on dark asphalt
  const [c, g] = canvasOf(512, 512);
  g.fillStyle = '#2b2f63'; g.fillRect(0, 0, 512, 512);
  g.fillStyle = '#343a78';
  for (let y = 0; y < 16; y++) for (let x = 0; x < 16; x++) {
    const r = 5 + 5 * Math.sin((x + y) / 16 * Math.PI) ** 2;
    g.beginPath(); g.arc(x * 32 + (y % 2) * 16 + 8, y * 32 + 16, r, 0, 7); g.fill();
  }
  const t = pictureOf(c); t.wrapS = t.wrapT = T.RepeatWrapping; t.repeat.set(26 / 1.2, 14 / 1.2);
  return t;
}

function windows(seed) {                            // one house wall with some lights on
  const [c, g] = canvasOf(128, 256), rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
  g.fillStyle = ['#1a1e50', '#201c55', '#161b45'][seed % 3]; g.fillRect(0, 0, 128, 256);
  for (let y = 10; y < 246; y += 20) for (let x = 10; x < 118; x += 19) {
    const r = rnd();
    g.fillStyle = r < 0.38 ? '#ffd76a' : r < 0.46 ? '#6fe3ff' : '#2a2f6b'; g.fillRect(x, y, 10, 12);
  }
  return pictureOf(c);
}

function city() {
  const all = new T.Group(); let seed = 7; const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
  const walls = [11, 22, 33, 45].map(s => new T.MeshBasicMaterial({ map: windows(s) })), roof = new T.MeshBasicMaterial({ color: '#12153c' });
  const house = (x, y) => {
    const w = 1.1 + rnd() * 1.2, d = 1.1 + rnd() * 1.2, h = 1.4 + rnd() ** 1.6 * 5.5, m = walls[Math.floor(rnd() * 4)];
    const b = new T.Mesh(new T.BoxGeometry(w, d, h).rotateX(0), [m, m, m, m, roof, roof]);
    const uv = b.geometry.attributes.uv;            // stand the windows upright on the side walls
    for (const f of [0, 1]) for (let i = 0; i < 4; i++) { const k = f * 4 + i, u = uv.getX(k), v = uv.getY(k); uv.setXY(k, v, u); }
    b.position.set(x, y, h / 2 - 0.02); all.add(b);
  };
  for (let x = -6; x < 19; x += 1.9) { house(x + rnd() * 0.5, 5.2 + rnd() * 1.4); house(x + rnd() * 0.5, -5.6 - rnd() * 1.4); }
  for (let y = -4; y < 5; y += 1.9) { house(16.5 + rnd(), y); house(18.8 + rnd(), y + 0.8); house(-6.5 - rnd(), y); }
  return all;
}

// Pictures painted on the street. [file, x, y, size, paint colour, words, turned]
// turned = 1: you can read it from behind the robot. 0: from the side.
const MURALS = [
  ['tiko', 2.1, -2.0, 2.3, '#ffd21f', '', 0], ['boombox', 4.9, -1.75, 1.9, '#5dffc4', 'PLAY IT LOUD', 0],
  ['cassette', 7.4, -2.0, 1.7, '#ff5b3a', 'SIDE A', 0], ['skate', 9.7, -1.75, 1.8, '#ffd21f', 'ROLL ON!', 0],
  ['cassette', 0.9, 1.75, 1.4, '#ff5b3a', 'SIDE B', 1], ['tiko', 3.3, 1.95, 1.8, '#43dcff', '', 1], ['skate', 6.1, 1.8, 1.5, '#5dffc4', 'ROLL ON!', 1], ['boombox', 8.8, 1.9, 1.7, '#ffd21f', 'PLAY IT LOUD', 1],
];

async function art(file) {                         // try some times: a lost file must not stop the show
  for (let i = 0; ; i++) {
    const img = new Image(); img.src = `art/${file}.svg${i ? '?' + i : ''}`;
    try { await img.decode(); return img; } catch (e) { if (i > 4) throw e; await new Promise(r => setTimeout(r, 1200)); }
  }
}

const paintAll = (list, make, group, done) => list.forEach(async ([file, x, y, size, paint, words, turned], i) => {
  try {
    const m = new T.Mesh(new T.PlaneGeometry(size, size), new T.MeshBasicMaterial({ map: await make(file, paint, words, i + 1), transparent: true, opacity: 0.95, depthWrite: false }));
    m.position.set(x, y, 0.0012); if (turned) m.rotation.z = -Math.PI / 2;
    group.add(m); done();
  } catch { /* a floor without this picture is fine */ }
});

async function mural(file, paint, words, seed) {
  const [c, g] = canvasOf(768, 768), img = await art(file);
  let s = seed * 9301 + 7; const rnd = () => (s = (s * 16807) % 2147483647) / 2147483647;
  g.fillStyle = paint;                              // a round splash of paint with drops
  g.beginPath();
  for (let i = 0; i <= 72; i++) { const a = i / 72 * Math.PI * 2, r = 296 + 18 * Math.sin(a * 5 + seed) + 14 * Math.sin(a * 9 + seed * 2); g.lineTo(384 + Math.cos(a) * r, 384 + Math.sin(a) * r); }
  g.fill();
  for (let i = 0; i < 16; i++) { const a = rnd() * 7, r = 320 + rnd() * 50; g.beginPath(); g.arc(384 + Math.cos(a) * r, 384 + Math.sin(a) * r, 5 + rnd() * 14, 0, 7); g.fill(); }
  const big = words ? 440 : 600, k = Math.min(big / img.width, big / img.height), w = img.width * k, h = img.height * k;
  g.drawImage(img, 384 - w / 2, (words ? 345 : 384) - h / 2, w, h);
  if (words) {
    g.translate(384, 610); g.rotate(-0.06); g.textAlign = 'center'; g.lineJoin = 'round';
    let size = 92; do { g.font = `${size -= 4}px Bungee, sans-serif`; } while (g.measureText(words).width > 610);
    g.lineWidth = 26; g.strokeStyle = '#101331'; g.strokeText(words, 0, 0); g.fillStyle = '#fff'; g.fillText(words, 0, 0);
  }
  return pictureOf(c);
}

// ------------------------------------------------------------------ rock show
const POSTERS = [
  ['robot', 2.0, -2.0, 2.3, '#ffffff', 'STAY IN THE LANE', 0], ['wheel', 4.8, -1.8, 1.8, '#00b8a9', 'LOUD WHEELS', 0],
  ['scared', 7.3, -2.0, 2.0, '#ffd400', 'BOX? NO THANKS', 0], ['tape', 9.7, -1.8, 1.8, '#ff6a2b', 'FOLLOW THE TAPE', 0],
  ['tape', 0.9, 1.75, 1.4, '#ff6a2b', 'FOLLOW THE TAPE', 1], ['robot', 3.4, 1.95, 1.9, '#ffd400', 'STAY IN THE LANE', 1], ['wheel', 6.2, 1.8, 1.5, '#ffffff', 'LOUD WHEELS', 1], ['scared', 8.9, 1.9, 1.7, '#00b8a9', 'BOX? NO THANKS', 1],
];

function paperFloor() {                             // a big old photocopy: grey paper, ink dots, dirt
  const [c, g] = canvasOf(1024, 1024); let q = 5; const rnd = () => (q = (q * 16807) % 2147483647) / 2147483647;
  g.fillStyle = '#d9d5cb'; g.fillRect(0, 0, 1024, 1024);
  g.fillStyle = 'rgba(40,38,34,.13)';
  for (let y = 0; y < 64; y++) for (let x = 0; x < 64; x++) {
    const k = Math.max(0, Math.sin(x / 64 * Math.PI * 2) * Math.cos(y / 64 * Math.PI * 2));
    if (k > 0.05) { g.beginPath(); g.arc(x * 16 + (y % 2) * 8, y * 16, k * 7, 0, 7); g.fill(); }
  }
  for (let i = 0; i < 900; i++) { g.fillStyle = `rgba(20,20,20,${rnd() * 0.35})`; g.fillRect(rnd() * 1024, rnd() * 1024, 1 + rnd() * 3, 1 + rnd() * 2); }
  const t = pictureOf(c); t.wrapS = t.wrapT = T.RepeatWrapping; t.repeat.set(26 / 2.6, 14 / 2.6);
  return t;
}

function stageSky() {                               // dark hall with coloured lamps behind the speakers
  const [c, g] = canvasOf(2048, 1024);
  g.fillStyle = '#17161a'; g.fillRect(0, 0, 2048, 1024);
  for (let i = 0; i < 8; i++) {
    const x = i * 256 + 128, col = ['#ffd400', '#ff6a2b', '#00b8a9'][i % 3], l = g.createLinearGradient(0, 120, 0, 540);
    l.addColorStop(0, col); l.addColorStop(1, 'rgba(23,22,26,0)'); g.globalAlpha = 0.5; g.fillStyle = l;
    g.beginPath(); g.moveTo(x - 8, 120); g.lineTo(x + 8, 120); g.lineTo(x + 130, 540); g.lineTo(x - 130, 540); g.fill();
    g.globalAlpha = 1; g.fillStyle = '#fff'; g.beginPath(); g.arc(x, 118, 13, 0, 7); g.fill();
  }
  const t = pictureOf(c); t.mapping = T.EquirectangularReflectionMapping;
  return t;
}

function speakers() {                               // towers of loudspeakers around the track
  const all = new T.Group(), side = new T.MeshStandardMaterial({ color: '#232226', roughness: 0.8 });
  const front = ['#ffd400', '#e9e6de', '#ff6a2b'].map(col => {
    const [c, g] = canvasOf(256, 256);
    g.fillStyle = '#232226'; g.fillRect(0, 0, 256, 256); g.strokeStyle = '#4b4a50'; g.lineWidth = 8; g.strokeRect(6, 6, 244, 244);
    [['#0f0f11', 100], ['#39383d', 88], ['#1b1a1e', 68], [col, 30]].forEach(([f, r]) => { g.fillStyle = f; g.beginPath(); g.arc(128, 128, r, 0, 7); g.fill(); });
    return new T.MeshStandardMaterial({ map: pictureOf(c), roughness: 0.8 });
  });
  const tower = (x, y, n, turn, k) => {
    for (let i = 0; i < n; i++) {
      const b = new T.Mesh(new T.BoxGeometry(1.15, 0.9, 1.05), [side, side, side, front[(k + i) % 3], side, side]);
      b.position.set(x, y, 0.53 + i * 1.07); b.rotation.z = turn; all.add(b);
    }
  };
  let k = 0;
  for (let x = -4; x < 16; x += 1.35, k++) { tower(x, 4.7, 2 + (k * 7) % 3, 0, k); tower(x, -5.2, 2 + (k * 5) % 3, Math.PI, k); }
  for (let y = -4; y < 4.6; y += 1.35, k++) tower(16, y, 3 + (k * 3) % 3, -Math.PI / 2, k);
  all.userData.front = front;
  return all;
}

function cutOut(g, words, y, wide, seed) {          // letters cut out of newspapers
  let q = seed * 7919 + 3; const rnd = () => (q = (q * 16807) % 2147483647) / 2147483647;
  const fonts = ['Bungee, sans-serif', 'Georgia, serif', 'Barlow, sans-serif', '"Courier New", monospace'], pairs = [['#141414', '#fff'], ['#fff', '#141414'], ['#ffd400', '#141414'], ['#efece4', '#141414']];
  const size = Math.min(84, wide / words.length / 0.78), step = size * 0.78;
  [...words].forEach((l, i) => {
    if (l === ' ') return;
    const [bg, ink] = pairs[Math.floor(rnd() * 4)], w = size * 0.8, h = size * 1.12;
    g.save(); g.translate(384 + (i - (words.length - 1) / 2) * step, y + (rnd() - 0.5) * size * 0.2); g.rotate((rnd() - 0.5) * 0.28);
    g.fillStyle = bg; g.strokeStyle = '#141414'; g.lineWidth = 3; g.fillRect(-w / 2, -h / 2, w, h); g.strokeRect(-w / 2, -h / 2, w, h);
    g.fillStyle = ink; g.font = `700 ${size * 0.86}px ${fonts[Math.floor(rnd() * 4)]}`; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(l, 0, size * 0.05); g.restore();
  });
}

async function poster(file, paper, words, seed) {   // torn paper, taped to the floor
  const [c, g] = canvasOf(768, 768), img = await art(file);
  let q = seed * 9301 + 7; const rnd = () => (q = (q * 16807) % 2147483647) / 2147483647;
  const torn = (m, col) => {
    g.fillStyle = col; g.beginPath(); const e = () => m + rnd() * 13;
    for (let i = 0; i < 40; i++) g.lineTo(m + i / 40 * (768 - 2 * m), e());
    for (let i = 0; i < 40; i++) g.lineTo(768 - e(), m + i / 40 * (768 - 2 * m));
    for (let i = 0; i < 40; i++) g.lineTo(768 - m - i / 40 * (768 - 2 * m), 768 - e());
    for (let i = 0; i < 40; i++) g.lineTo(e(), 768 - m - i / 40 * (768 - 2 * m));
    g.fill();
  };
  g.translate(384, 384); g.rotate((rnd() - 0.5) * 0.12); g.translate(-384, -384);
  torn(42, '#141414'); torn(54, '#f7f4ec'); torn(66, paper);
  g.save(); g.beginPath(); g.rect(82, 82, 604, 604); g.clip(); g.fillStyle = 'rgba(20,20,20,.16)';
  for (let y = 0; y < 42; y++) for (let x = 0; x < 42; x++) { const k = Math.hypot(x - 21, y - 19) / 30; g.beginPath(); g.arc(x * 16 + 60, y * 16 + 60, k * k * 9, 0, 7); g.fill(); }
  g.restore();
  const k = Math.min(500 / img.width, 400 / img.height), w = img.width * k, h = img.height * k;
  g.drawImage(img, 384 - w / 2, 320 - h / 2, w, h);
  cutOut(g, words, 612, 570, seed);
  g.fillStyle = 'rgba(30,30,32,.92)';               // black tape on two corners
  for (const [x, y, a] of [[90, 90, -0.8], [678, 678, -0.8]]) { g.save(); g.translate(x, y); g.rotate(a); g.fillRect(-85, -21, 170, 42); g.restore(); }
  return pictureOf(c);
}

function burst(text) {                              // comic star with a word
  const [c, g] = canvasOf(512, 384);
  const star = (k, col) => {
    g.fillStyle = col; g.beginPath();
    for (let i = 0; i < 28; i++) { const r = i % 2 ? 0.62 : 0.9 + 0.1 * Math.sin(i * 5), a = i / 28 * Math.PI * 2; g.lineTo(256 + Math.cos(a) * 250 * r * k, 192 + Math.sin(a) * 188 * r * k); }
    g.fill();
  };
  star(1, '#101331'); star(0.93, '#ffffff'); star(0.8, '#ffd21f');
  g.translate(256, 192); g.rotate(-0.12); g.textAlign = 'center'; g.textBaseline = 'middle'; g.font = '104px Bungee, sans-serif';
  g.lineWidth = 22; g.lineJoin = 'round'; g.strokeStyle = '#101331'; g.strokeText(text, 0, 6); g.fillStyle = '#ff5b3a'; g.fillText(text, 0, 6);
  return new T.SpriteMaterial({ map: pictureOf(c), depthTest: false, transparent: true });
}

export class Scene {
  constructor(canvas) {
    this.canvas = canvas;
    this.gl = new T.WebGLRenderer({ canvas, antialias: true });
    this.gl.shadowMap.enabled = true;
    this.gl.shadowMap.type = T.PCFSoftShadowMap;
    this.scene = new T.Scene();
    this.scene.background = new T.Color('#dfe4e6');
    this.scene.fog = new T.Fog('#dfe4e6', 9, 19);
    this.cam = new T.PerspectiveCamera(42, 1, 0.05, 60);
    this.mouse = new OrbitControls(this.cam, canvas);
    Object.assign(this.mouse, { maxPolarAngle: 1.5, minDistance: 0.5, maxDistance: 14, enableDamping: !still, enablePan: false });

    const world = this.world = new T.Group();       // turn ROS axes into three.js axes
    world.rotation.x = -Math.PI / 2;
    this.scene.add(world);

    this.sky = new T.HemisphereLight('#ffffff', '#a86a60', 2.1);
    this.scene.add(this.sky);
    this.sun = new T.DirectionalLight('#fff6e6', 2.4);
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(2048, 2048);
    Object.assign(this.sun.shadow.camera, { left: -2, right: 2, top: 2, bottom: -2, near: 0.5, far: 9 });
    this.sun.shadow.bias = -0.0004; this.sun.shadow.normalBias = 0.01;
    this.scene.add(this.sun, this.sun.target);

    const floor = this.floor = new T.Mesh(new T.PlaneGeometry(26, 14), new T.MeshStandardMaterial({ map: floorPicture(), roughness: 0.55 }));
    floor.position.set(5, 0, 0); floor.receiveShadow = true;
    world.add(floor);
    this.labFloor = floor.material.map;

    this.track = new T.Group(); this.boxes = new T.Group();
    world.add(this.track, this.boxes);
    this.makeLive();
    this.makeRobot();
    this.makeTrail();

    this.want = { x: 0, y: 0, th: 0 };              // newest place from the Pi
    this.at = { x: 0, y: 0, th: 0 };                // what we draw (moves smoothly)
    this.view = 'behind';
    this.theme = 'lab'; this.around = null;
    this.setTrack(1, 0.41, 10.7);
    this.setView('behind', true);
    new ResizeObserver(() => this.resize()).observe(canvas.parentElement);
    this.resize();
  }

  makeRobot() {
    const r = this.robot = new T.Group();
    this.world.add(r);
    const load = new GLTFLoader(), grey = mat('#cfd3d6', 0.55, { metalness: 0.1 }), dark = mat('#25282b', 0.8);
    const add = (file, parent, material, after, tries = 6) => load.load(`models/${file}.glb`, g => {
      g.scene.traverse(o => { if (o.isMesh) { o.geometry.computeVertexNormals(); o.material = material; o.castShadow = true; o.receiveShadow = true; } });
      after(g.scene); parent.add(g.scene); this.changed = true;
    }, undefined, () => { if (tries) setTimeout(() => add(file, parent, material, after, tries - 1), 1500); });
    grey.flatShading = true;
    add('body', r, grey, m => { m.position.z = LIFT; this.body = m; this.paintRobot(); });
    this.wheels = [[1, 'wheel_left'], [-1, 'wheel_right']].map(([side, file]) => {
      const w = new T.Group();
      w.position.set(0, side * WHEEL_SEP / 2, WHEEL_R);
      add(file, w, dark, m => m.scale.set(WHEEL_R / CAD_WHEEL_R, 0.7, WHEEL_R / CAD_WHEEL_R));
      const mark = box3(0.034, 0.003, 0.006, mat('#f3c21b')); // shows that the wheel turns
      mark.position.set(0.011, side * 0.0145, 0); w.add(mark);
      r.add(w);
      return w;
    });
    // front ultrasonic: small blue board with two silver "eyes"
    const us = new T.Group(); us.position.set(SENSOR[0] + 0.012, 0, SENSOR[1]);
    us.add(box3(0.004, 0.045, 0.02, mat('#1c5fb0')));
    for (const s of [-1, 1]) {
      const eye = new T.Mesh(new T.CylinderGeometry(0.008, 0.008, 0.012, 20), mat('#d9dde0', 0.3, { metalness: 0.7 }));
      eye.rotation.z = Math.PI / 2; eye.position.set(0.008, s * 0.013, 0); us.add(eye);
    }
    r.add(us);
    // camera, looking down to the floor
    const cam = new T.Group(); cam.position.set(CAMERA[0], 0, CAMERA[1]); cam.rotation.y = CAMERA[2];
    cam.add(box3(0.03, 0.07, 0.03, mat('#202326', 0.4)));
    const lens = new T.Mesh(new T.CylinderGeometry(0.01, 0.01, 0.01, 20), mat('#1c5fb0', 0.15));
    lens.rotation.z = Math.PI / 2; lens.position.x = 0.019; cam.add(lens);
    r.add(cam);
    const post = box3(0.014, 0.014, 0.1, mat('#202326', 0.6)); post.position.set(CAMERA[0] - 0.012, 0, CAMERA[1] - 0.055); r.add(post);

    // the piece of floor that the camera looks at (0.40 to 1.10 m)
    this.look = new T.Mesh(new T.PlaneGeometry(0.7, 0.8), new T.MeshBasicMaterial({ color: '#7fc4ff', transparent: true, opacity: 0.2, depthWrite: false }));
    this.look.position.set(0.75, 0, 0.003); r.add(this.look);
    // the sound beam of the ultrasonic
    this.beam = new T.Mesh(new T.ConeGeometry(0.13, 1, 28, 1, true).translate(0, -0.5, 0).rotateZ(Math.PI / 2),
      new T.MeshBasicMaterial({ color: '#f3c21b', transparent: true, opacity: 0.33, side: T.DoubleSide, depthWrite: false }));
    this.beam.position.set(SENSOR[0] + 0.02, 0, SENSOR[1]); r.add(this.beam);
    this.beam.visible = false;
  }

  makeLive() {                                      // the box that the ultrasonic sees right now
    const g = this.liveBox = new T.Group();
    const b = this.liveSolid = new T.Mesh(new T.BoxGeometry(...BOX), new T.MeshStandardMaterial({ color: '#d9a768', roughness: 0.9, transparent: true, opacity: 0.72 }));
    b.castShadow = true;
    const e = new T.LineSegments(new T.EdgesGeometry(b.geometry), new T.LineBasicMaterial({ color: '#ffffff' }));
    const [c, ctx] = canvasOf(320, 128); this.tag = ctx;
    const t = this.tagPicture = pictureOf(c);
    const s = this.tagSprite = new T.Sprite(new T.SpriteMaterial({ map: t, depthTest: false, transparent: true }));
    s.scale.set(0.36, 0.144, 1); s.position.z = 0.24; s.renderOrder = 6;
    g.add(b, e, s); g.visible = false; this.world.add(g);
  }

  setLive(live) {
    this.liveBox.visible = !!live;
    if (!live) return;
    const p = this.liveBox.position, x = live.x + BOX[0] / 2;
    if (!this.liveOn || Math.abs(p.x - x) > 0.5) p.set(x, live.y, BOX[2] / 2);
    else p.x += (x - p.x) * 0.35;                   // small jumps of the sensor look calm
    this.liveOn = true;
    const word = live.d.toFixed(2) + ' m';
    if (word === this.tagWord) return;
    this.tagWord = word;
    const g = this.tag;
    g.clearRect(0, 0, 320, 128); g.fillStyle = '#101331'; g.fillRect(0, 8, 320, 112); g.fillStyle = '#fff'; g.fillRect(8, 16, 304, 96);
    g.fillStyle = '#101331'; g.font = '600 78px Barlow, sans-serif'; g.textAlign = 'center'; g.fillText(word, 160, 92);
    this.tagPicture.needsUpdate = true;
  }

  makeTrail() {
    this.trailGeo = new T.BufferGeometry();
    this.trailMax = 4000;
    this.trailGeo.setAttribute('position', new T.BufferAttribute(new Float32Array(this.trailMax * 6), 3));
    const m = this.trailMesh = new T.Mesh(this.trailGeo, new T.MeshBasicMaterial({ color: '#9fd0ff', side: T.DoubleSide }));
    m.frustumCulled = false;
    this.world.add(m);
    this.setTrail([]);
  }

  setTrail(points) { this.trail = []; this.trailGeo.setDrawRange(0, 0); points.forEach(p => this.addTrail(p)); }

  addTrail([x, y]) {                                // a 2 cm wide ribbon on the floor
    const n = this.trail.length, old = this.trail[n - 1];
    if (n >= this.trailMax) return;
    this.trail.push([x, y]);
    let nx = 0, ny = 1;
    if (old) { const l = Math.hypot(x - old[0], y - old[1]) || 1; nx = -(y - old[1]) / l; ny = (x - old[0]) / l; }
    this.trailGeo.attributes.position.array.set([x + nx * 0.01, y + ny * 0.01, 0.0025, x - nx * 0.01, y - ny * 0.01, 0.0025], n * 6);
    this.trailGeo.attributes.position.needsUpdate = true;
    if (n) { const i = this.index ||= []; i.length = (n - 1) * 6; const a = n * 2; i.push(a - 2, a - 1, a, a, a - 1, a + 1); this.trailGeo.setIndex(i); this.trailGeo.setDrawRange(0, i.length); }
    this.changed = true;
  }

  setTrack(task, lane, goal) {
    const name = [task, lane, goal].join();
    if (name === this.trackName) return;
    this.trackName = name; this.lane = lane; this.goal = goal; this.changed = true;
    this.track.clear();
    const black = mat('#17191b', 0.45), from = -0.6, to = goal + 0.6;
    const edges = task === 2 ? [-0.5, 0.5, 1.5] : [-0.5, 0.5];
    for (const e of edges) {
      const t = new T.Mesh(new T.PlaneGeometry(to - from, TAPE), black);
      t.position.set((from + to) / 2, e * lane, 0.0015); t.receiveShadow = true; this.track.add(t);
      if (this.theme === 'night') for (const s of [-1, 1]) {          // thin light on both sides of the black tape
        const l = new T.Mesh(new T.PlaneGeometry(to - from, 0.006), new T.MeshBasicMaterial({ color: '#43dcff' }));
        l.position.set((from + to) / 2, e * lane + s * (TAPE / 2 + 0.003), 0.0016); this.track.add(l);
      }
    }
    const metre = goal / (Math.floor(goal) || goal);   // the last sign (10 m) stands at the finish line, see shown() in app.js
    for (let m = 1; m * metre <= goal + 0.001; m++) {  // metre signs beside the track
      const s = floorNumber(m + ' m'); s.position.set(m * metre, -lane / 2 - 0.16, 0.0015); this.track.add(s);
    }
    const end = new T.Mesh(new T.PlaneGeometry(0.03, edges.length * lane + 0.1), mat('#f3c21b', 0.8));
    end.position.set(goal, (edges[0] + edges.at(-1)) / 2 * lane, 0.001); this.track.add(end);
    if (this.view === 'all') this.setView('all');
  }

  setBoxes(list) {
    const name = JSON.stringify(list.map(b => [b.x, b.lane]));
    if (name === this.boxName) return;
    this.boxName = name; this.changed = true;
    this.boxes.clear();
    for (const b of list) {
      const g = new T.Group();
      g.add(box3(...BOX, mat('#b98b57', 0.9)));
      const strip = box3(BOX[0] + 0.002, 0.05, BOX[2] + 0.002, mat('#d8b98d', 0.5)); g.add(strip);
      g.position.set(b.x + BOX[0] / 2, b.y, BOX[2] / 2);
      if (this.theme !== 'lab') {
        const s = new T.Sprite(this.boxWord); s.scale.set(0.34, 0.255, 1); s.position.set(0, 0, 0.3); s.renderOrder = 5; g.add(s);
      }
      this.boxes.add(g);
    }
  }

  // Everything that belongs to one look. Built only when you choose it the first time.
  buildLook(name) {
    const around = name === 'night' ? city() : speakers(), art = new T.Group();
    paintAll(name === 'night' ? MURALS : POSTERS, name === 'night' ? mural : poster, art, () => { this.changed = true; });
    const glow = new T.PointLight(name === 'night' ? '#43dcff' : '#ffd400', name === 'night' ? 0.7 : 0.5, 1.6, 1.6); glow.position.set(0, 0, 0.03);
    this.world.add(around, art); this.robot.add(glow);
    this.boxWord ||= burst('BOX!');
    return { around, art, glow, sky: name === 'night' ? dusk() : stageSky(), floor: name === 'night' ? street() : paperFloor() };
  }

  beat(v) {                                         // the loudspeakers shine with the bass drum
    if (this.theme !== 'rock' || !this.looks?.rock || v === this.lastBeat) return;
    this.lastBeat = v;
    for (const m of this.looks.rock.around.userData.front) m.color.setScalar(1 + v * 1.6);
    this.changed = true;
  }

  paintRobot() {                                    // rock show: the real colours, black with a yellow top
    if (!this.body) return;
    this.body.traverse(o => {
      if (!o.isMesh) return;
      o.userData.plain ||= o.material;
      if (!o.userData.rock) {
        const m = o.userData.rock = new T.MeshStandardMaterial({ roughness: 0.5, flatShading: true });
        m.onBeforeCompile = k => {                  // below the line: black. Above: yellow.
          k.vertexShader = k.vertexShader.replace('#include <common>', '#include <common>\nvarying float vHigh;').replace('#include <begin_vertex>', '#include <begin_vertex>\nvHigh = position.z;');
          k.fragmentShader = k.fragmentShader.replace('#include <common>', '#include <common>\nvarying float vHigh;').replace('#include <color_fragment>', '#include <color_fragment>\ndiffuseColor.rgb = vHigh > 0.106 ? vec3(1.0, 0.58, 0.0) : vec3(0.025, 0.025, 0.03);');
        };
      }
      o.material = this.theme === 'rock' ? o.userData.rock : o.userData.plain;
    });
  }

  async setTheme(name) {
    this.theme = name;
    const fancy = name !== 'lab', rock = name === 'rock', L = this.looks ||= {};
    if (fancy && !L[name]) {
      try { await document.fonts.load('104px Bungee'); } catch { /* another font is fine */ }
      if (this.theme !== name) return;
      L[name] ||= this.buildLook(name);
    }
    for (const n in L) L[n].around.visible = L[n].art.visible = L[n].glow.visible = n === name;
    this.around = fancy ? L[name].around : null;
    this.scene.background = fancy ? L[name].sky : new T.Color('#dfe4e6');
    this.scene.fog.color.set({ night: '#2a2360', rock: '#3a3836', lab: '#dfe4e6' }[name]);
    this.floor.material.map = fancy ? L[name].floor : this.labFloor; this.floor.material.needsUpdate = true;
    const [sky, ground, si, sun, su, trail] = { night: ['#c4caff', '#4b3a8c', 1.7, '#ffe0cf', 2.5, '#5dffc4'], rock: ['#ffffff', '#8a857a', 1.5, '#fff4d6', 2.6, '#ff6a2b'], lab: ['#ffffff', '#a86a60', 2.1, '#fff6e6', 2.4, '#9fd0ff'] }[name];
    this.sky.color.set(sky); this.sky.groundColor.set(ground); this.sky.intensity = si; this.sun.color.set(sun); this.sun.intensity = su;
    this.trailMesh.material.color.set(trail);
    this.paintRobot();
    this.trackName = this.boxName = '';
    const t = this.last || { task: 1, lane: this.lane, goal: this.goal, boxes: [] };
    this.setTrack(t.task, t.lane, t.goal); this.setBoxes(t.boxes);
    this.setView(this.view);
  }

  // newest numbers from the Pi
  update(t, live) {
    this.last = { task: t.task, lane: t.lane_width, goal: t.goal, boxes: t.boxes };
    this.setTrack(t.task, t.lane_width, t.goal);
    this.setBoxes(t.boxes);
    if (!t.live) this.liveOn = false;
    this.setLive(t.live);
    this.want = { x: t.x, y: t.y, th: t.th };
    if (Math.hypot(t.x - this.at.x, t.y - this.at.y) > 0.6) this.jump = true;
    this.look.visible = live && !!t.lane;
    this.look.material.color.set(t.changing ? '#d5dbde' : t.lane?.valid ? '#7fc4ff' : '#ff5a4a');
    const d = live && t.task === 2 && t.front ? t.front.d : null;
    this.beam.visible = d !== null && d !== undefined;
    if (this.beam.visible) {
      this.beam.scale.set(d, Math.max(0.15, d), Math.max(0.15, d));
      this.beam.material.color.set(t.front.hit ? '#ff5a4a' : '#f3c21b');
    }
    this.changed = true;
  }

  target() { if (this.theme !== 'lab' && this.view === 'behind') return new T.Vector3(this.at.x + 0.45, 0.4, -this.at.y);
    return this.view === 'all' ? new T.Vector3(this.goal / 2, 0, -this.lane / 2) : new T.Vector3(this.at.x + 0.12, 0.08, -this.at.y); }

  setView(name) {
    this.view = name;
    const t = this.target(), wide = Math.max(1, 1.9 / (this.cam.aspect || 1.9));
    const night = this.theme !== 'lab';
    const from = { behind: [-1.25, 0.85, 0.42], side: [0.15, 0.5, 1.5], above: [-0.01, 2.1, 0], all: [0, 4.6 * wide, 6.6 * wide] }[name];
    if (night && name === 'behind') from.splice(0, 3, -2.05, 0.42, 0.42);       // lower, so we see the city
    this.tagSprite.scale.set(name === 'all' ? 0.8 : 0.36, name === 'all' ? 0.32 : 0.144, 1); this.tagSprite.position.z = name === 'all' ? 0.36 : 0.24;
    if (night && name === 'all') from.splice(0, 3, 0, 2.9 * wide, 7.2 * wide);
    this.mouse.target.copy(t);
    this.cam.position.set(t.x + from[0], t.y + from[1], t.z + from[2]);
    this.scene.fog.far = name === 'all' ? 60 : night ? 34 : 19; this.scene.fog.near = name === 'all' ? 30 : 9;
    if (this.around) this.around.children.forEach(b => { b.visible = name !== 'all' || b.position.y > 0; });   // no houses in front of the camera
    this.mouse.update(); this.changed = true;
  }

  resize() {
    const { clientWidth: w, clientHeight: h } = this.canvas.parentElement;
    if (!w || !h) return;
    this.gl.setPixelRatio(Math.min(devicePixelRatio, 2));
    this.gl.setSize(w, h, false);
    this.cam.aspect = w / h; this.cam.updateProjectionMatrix();
    if (this.view === 'all') this.setView('all');
    this.changed = true;
  }

  frame(dt) {
    const a = this.at, b = this.want, k = this.jump ? 1 : 1 - Math.exp(-dt * 9);
    this.jump = false;
    const turn = Math.atan2(Math.sin(b.th - a.th), Math.cos(b.th - a.th)) * k;
    const mx = (b.x - a.x) * k, my = (b.y - a.y) * k;
    const moving = Math.abs(mx) + Math.abs(my) + Math.abs(turn) > 1e-6;
    a.x += mx; a.y += my; a.th += turn;
    this.robot.position.set(a.x, a.y, 0); this.robot.rotation.z = a.th;
    const go = mx * Math.cos(a.th) + my * Math.sin(a.th);
    this.wheels[0].rotation.y += (go - turn * WHEEL_SEP / 2) / WHEEL_R;
    this.wheels[1].rotation.y += (go + turn * WHEEL_SEP / 2) / WHEEL_R;

    if (this.view !== 'all') {                      // the camera walks with the robot
      const t = this.target(), step = t.clone().sub(this.mouse.target);
      this.mouse.target.copy(t); this.cam.position.add(step);
    }
    const orbit = this.mouse.update();
    const s = this.robot.position;
    this.sun.target.position.set(s.x + 0.4, 0, -s.y);
    this.sun.position.set(s.x - 1.2, 4, -s.y + 1.8);
    if (moving || orbit || this.changed) { this.changed = false; this.gl.render(this.scene, this.cam); }
  }
}
