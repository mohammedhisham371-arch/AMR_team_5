// app.js - buttons, numbers, ruler and terminal. The 3D view is in scene.js.
import { Scene } from './scene.js';
import { Music } from './music.js';

const $ = id => document.getElementById(id);
const key = document.querySelector('meta[name=key]').content;
let S = null;                       // the newest state from the laptop program
let scene = null;
try { scene = new Scene($('view')); } catch (e) { console.error(e); }

async function send(what, data = {}) {
  let a;
  try {
    const r = await fetch('/' + what, { method: 'POST', headers: { 'X-Key': key }, body: JSON.stringify(data) });
    a = await r.json();
  } catch { a = { error: 'The GUI program is closed. Start it again in the WSL terminal.' }; }
  message(a.ok ? '' : a.error || 'That did not work. Close this window and open the GUI again.');
  return a;
}
function message(text) { $('message').textContent = text; $('message').hidden = !text; }

// ------------------------------------------------------------------ the look: night city, rock show or lab
function look(name) {
  document.body.className = name;
  document.querySelectorAll('#themes button').forEach(b => b.setAttribute('aria-pressed', b.dataset.theme === name));
  $('tiko').querySelector('img').src = name === 'rock' ? 'art/robot.svg' : 'art/tiko.svg';
  scene?.setTheme(name);
  if (S) draw();
  try { localStorage.setItem('look', name); } catch { /* not important */ }
}
document.querySelectorAll('#themes button').forEach(b => { b.onclick = () => look(b.dataset.theme); });
let saved = null;
try { saved = localStorage.getItem('look'); } catch { /* not important */ }


// ------------------------------------------------------------------ music (only in the rock show)
const music = new Music();
function musicButton() { $('music-on').textContent = music.on ? 'Music on' : 'Music off'; $('music-on').setAttribute('aria-pressed', music.on); }
$('music-on').onclick = () => { music.setOn(!music.on); musicButton(); };
$('volume').value = Math.round(music.volume * 100);
$('volume').oninput = e => { music.setVolume(e.target.value / 100); if (!music.on) { music.setOn(true); musicButton(); } };
musicButton();

// ------------------------------------------------------------------ connect
let trust = false;
$('login').onsubmit = async e => {
  e.preventDefault();
  $('connect').disabled = true; $('connect').textContent = 'Connecting…';
  const a = await send('connect', { host: $('host').value, user: $('user').value, password: $('password').value, trust });
  trust = !!a.fingerprint;
  $('trust').hidden = !trust; $('finger').textContent = a.fingerprint || '';
  if (trust) message('');
  if (a.ok) $('password').value = '';
  $('connect').disabled = false; $('connect').textContent = trust ? 'Trust this Pi and connect' : 'Connect';
};
$('host').oninput = () => { trust = false; $('trust').hidden = true; $('connect').textContent = 'Connect'; };
$('disconnect').onclick = () => send('disconnect');

// ------------------------------------------------------------------ run / stop
const chosen = () => +document.querySelector('[name=task]:checked').value;
let hold = false;                   // wait for the answer of Run
$('run').onclick = async () => { hold = true; draw(); await send('start', { task: chosen() }); hold = false; draw(); };
$('stop').onclick = () => send('stop');
document.querySelectorAll('[name=task]').forEach(r => { r.onchange = draw; });
addEventListener('keydown', e => { if (e.key === 'Escape' && !$('stop').hidden) send('stop'); });
addEventListener('beforeunload', e => { if (S?.run.alive) e.preventDefault(); });

document.querySelectorAll('#views button').forEach(b => {
  b.onclick = () => {
    document.querySelectorAll('#views button').forEach(o => o.setAttribute('aria-pressed', o === b));
    scene?.setView(b.dataset.view);
  };
});

// ------------------------------------------------------------------ the distance that we SHOW
// The wheel counter runs a little too far: the robot stops at 10.7 on the counter for the 10 m track.
// The window shows the track as 10 m, so every distance ALONG THE TRACK is made smaller by 10 / 10.7.
// Only the picture changes. The robot, its settings and the terminal text keep the real counter number.
const roundGoal = goal => Math.floor(goal) || goal;                  // 10.7 -> 10
function shown(d, goal) {
  const v = d * roundGoal(goal) / goal;
  return Math.abs(d - goal) < 0.2 && d > goal ? roundGoal(goal) : v;  // rolled a few cm after the finish line
}

// ------------------------------------------------------------------ what is the robot doing?
function sentence(s) {
  const { run, twin: t, link } = s, n = run.task, side = t.in_lane;
  if (link === 'lost') return ['Connection to the Pi is lost', run.alive ? 'The robot may still be driving. Trying again every 2 seconds.' : 'Trying again every 2 seconds.', 1];
  if (link === 'connecting') return ['Connecting to the Pi…', ''];
  if (link === 'off') return ['Not connected', 'Type the Pi password on the left.'];
  if (run.state === 'starting' || (run.state === 'running' && !t.moving)) return [`Starting Task ${n}`, run.age < 20 ? `Wait, do not press Stop yet. The robot needs about 15 s. Now: ${Math.floor(run.age)} s` : `The camera does not see the lane yet. Put the robot between the two tapes. ${Math.floor(run.age)} s`];
  if (run.state === 'stopping') return ['Stopping', 'Closing the programs on the Pi.'];
  if (t.finished) return [`Task ${n} finished`, t.finished.replace('FINISHED! ', '').replace(/Drove ([\d.]+) m/, (_, d) => `Drove ${shown(+d, t.goal).toFixed(2)} m`)];
  if (run.state === 'running') {
    if (t.changing) { const b = t.boxes.at(-1); return [`Changing to the ${t.to_lane} lane`, b ? `Box seen at ${b.d.toFixed(2)} m` : '']; }
    const stopped = t.cmd && Math.abs(t.cmd.v) < 0.01;
    if (stopped) return ['Waiting, the lane is not clear', t.lane?.reason ? `Camera: ${t.lane.reason}` : 'No new camera picture.', 1];
    if (!t.lane) return ['No numbers from the robot', 'Read the terminal below.', 1];
    return [`Following the ${n === 2 ? side + ' ' : ''}lane`, t.live ? `Something is ${t.live.d.toFixed(2)} m in front` : n === 2 && !t.boxes.length ? 'Looking for the first box' : ''];
  }
  if (run.state === 'stopped') return [`Task ${n} stopped`, `The robot drove ${shown(t.d, t.goal).toFixed(2)} m.`];
  if (run.state === 'crashed') return [`Task ${n} closed by itself`, 'Read the last lines in the terminal below.', 1];
  if (run.state === 'ended') return [`Task ${n} ended`, 'It ended while the connection was lost.'];
  return ['Ready', 'Put the robot on the start point, then press Run.'];
}

function tikoSays(s) {
  const { run, twin: t, link } = s;
  const rock = document.body.className === 'rock';
  if (link === 'lost') return 'Hey! Where is the Pi?';
  if (link !== 'on') return rock ? 'I am the star! Connect me.' : 'Hi, I am Tiko! Connect me.';
  if (run.state === 'starting' || (run.state === 'running' && !t.moving)) return rock ? 'Sound check…' : 'Skates on…';
  if (run.state === 'stopping' || run.state === 'stopped') return 'OK, I stop!';
  if (t.finished) return rock ? 'Thank you, good night!' : 'We did it!';
  if (run.state === 'crashed') return 'Ouch. Read the terminal.';
  if (run.state !== 'running') return rock ? 'Pick a song!' : 'Pick a task!';
  if (t.changing) return `Rolling ${t.to_lane}!`;
  if (t.cmd && Math.abs(t.cmd.v) < 0.01) return 'I cannot see the lane!';
  if (t.live) return `Box ahead! ${t.live.d.toFixed(1)}\u00a0m`;
  return rock ? 'Keep the rhythm!' : 'Smooth ride!';
}

const text = (id, v) => { if ($(id).textContent !== v) $(id).textContent = v; };

function draw() {
  if (!S) return;
  const { run, twin: t, link } = S, on = link === 'on';
  const busy = hold || run.alive || ['starting', 'stopping'].includes(run.state);
  $('login').hidden = link === 'on' || link === 'lost';
  $('online').hidden = !$('login').hidden;
  $('online').classList.toggle('lost', link === 'lost');
  text('online-word', S.demo ? 'Demo, no real robot' : on ? 'Connected' : 'Connection lost');
  text('online-name', S.demo ? 'Practice numbers from the laptop' : `${S.user}@${S.host}`);
  $('disconnect').hidden = busy;

  document.querySelectorAll('[name=task]').forEach(r => { r.disabled = busy; if (busy && run.task && !hold) r.checked = +r.value === run.task; });
  for (const n of [1, 2]) {
    const f = S.tasks[n];
    if (f?.speed) text('facts' + n, `${f.speed} m/s, stops at ${roundGoal(f.goal)} m` + (n === 2 && f.trigger ? `, box at ${f.trigger * 100} cm` : ''));
  }
  const n = chosen(), missing = on && S.tasks[n] && !S.tasks[n].ok;
  $('run').hidden = busy && !hold; $('stop').hidden = !busy || hold;
  $('run').disabled = !on || hold || missing;
  text('run', hold ? 'Starting…' : `Run Task ${n}`);
  text('stop', run.state === 'stopping' ? 'Stopping…' : 'Stop the robot');
  text('hint', !on && link !== 'lost' ? 'Connect to the Pi first.' : missing ? `real_task${n}.launch.py is not on the Pi. Copy and build it first.`
    : busy ? 'Or press Esc. Keep a hand near the power switch.' : 'The robot starts to move about 15 seconds after you press.');
  if (S.problem) message(S.problem);

  const [now, why, bad] = sentence(S);
  text('now', now); text('why', why); $('says').classList.toggle('bad', !!bad);

  text('tiko-says', tikoSays(S));
  music.update(S, document.body.className);
  const live = run.alive && on, showTask = busy || run.state !== 'idle' ? run.task || n : n;
  const lane = live ? t.lane : null, front = live ? t.front : null;
  text('n-speed', `${(live ? t.v : 0).toFixed(2)} m/s`);
  text('n-lane', t.changing ? 'Changing' : t.in_lane === 'left' ? 'Left' : showTask === 2 ? 'Right' : 'One lane');
  text('n-side', lane?.valid && !t.changing ? `${Math.abs(lane.lat * 100).toFixed(1)} cm ${lane.lat > 0 ? 'right' : 'left'}` : 'No data');
  $('front-row').hidden = showTask !== 2;
  text('n-front', !front ? 'No data' : front.d === null ? 'Nothing near' : `${front.d.toFixed(2)} m`);

  // before a run, show the track of the chosen task
  const f = S.tasks[n], idle = run.state === 'idle' || (!busy && n !== run.task);
  const picture = idle ? { ...t, task: n, x: 0, y: 0, th: 0, d: 0, boxes: [], live: null, lane: null, front: null, changing: false,
    goal: f?.goal || t.goal, lane_width: f?.lane_width || t.lane_width } : t;
  if (idle !== wasIdle) { scene?.setTrail(idle ? [] : trail); wasIdle = idle; }
  if (!live) picture.live = null;
  scene?.update(picture, live);
  const s = m => shown(m, picture.goal);
  ruler({ goal: roundGoal(picture.goal), d: s(picture.d), boxes: picture.boxes.map(b => ({ ...b, x: s(b.x) })),
    live: picture.live && { ...picture.live, x: s(picture.live.x) } });
}
let wasIdle = null, trail = [];

// ------------------------------------------------------------------ the measuring tape
let rulerName = '';
function ruler(t) {
  const W = $('ruler').clientWidth, pad = 24, end = Math.ceil(t.goal), px = (W - 2 * pad - 30) / end;
  const name = [W, t.d.toFixed(2), t.goal, JSON.stringify([t.boxes, t.live])].join('|');
  if (name === rulerName || W < 100) return;
  rulerName = name;
  const X = m => pad + m * px, d = Math.min(t.d, end), top = 26, h = 30;
  let o = `<rect x="${X(0)}" y="${top + h - 3}" width="${end * px}" height="3" fill="#b9c2c7"/>`;
  o += `<clipPath id="out"><rect x="0" y="0" width="${X(d)}" height="74"/></clipPath>`;
  let ticks = '', plain = '';
  for (let i = 0; i <= end * 10; i++) {
    const x = X(i / 10), big = i % 10 === 0;
    if (!big && px < 45 && i % 5) continue;
    ticks += `<path d="M${x} ${top}v${big ? h : i % 5 ? 7 : 12}" stroke="#202326" stroke-width="${big ? 1.6 : 1}"/>`;
    if (big && i) { ticks += `<text x="${x - 5}" y="${top + 24}" text-anchor="end">${i / 10}</text>`; plain += `<text x="${x - 5}" y="${top + 22}" text-anchor="end" fill="#7a868e">${i / 10}</text>`; }
    if (big) plain += `<path d="M${x} ${top + h - 10}v10" stroke="#8d989f"/>`;
  }
  o += plain;
  o += `<g clip-path="url(#out)"><rect x="0" y="${top}" width="${X(d)}" height="${h}" fill="#f3c21b"/>${ticks}</g>`;
  o += `<path d="M${X(t.goal)} ${top - 8}v${h + 8}" stroke="#202326" stroke-width="3"/><text x="${X(t.goal) - 6}" y="16" text-anchor="end">Finish ${t.goal} m</text>`;
  for (const b of t.boxes) o += `<rect x="${X(b.x)}" y="${top - 17}" width="15" height="15" fill="#b98b57"/><text x="${X(b.x) + 20}" y="${top - 5}">Box, ${b.lane} lane</text>`;
  if (t.live) o += `<rect x="${X(t.live.x)}" y="${top - 17}" width="14" height="14" fill="#fff" stroke="#b98b57" stroke-width="2.5" stroke-dasharray="4 2"/><text x="${X(t.live.x) + 20}" y="${top - 5}">Seen now</text>`;
  o += `<rect x="${X(d) - 2}" y="${top - 4}" width="5" height="${h + 8}" fill="#202326"/>`;
  const right = X(d) + 80 < W && !(Math.abs(t.goal - d) * px < 78);
  o += `<text x="${X(d) + (right ? 9 : -9)}" y="70" text-anchor="${right ? 'start' : 'end'}" style="font-size:17px">${t.d.toFixed(2)} m</text>`;
  $('ruler').innerHTML = o;
  $('ruler').setAttribute('aria-label', `The robot drove ${t.d.toFixed(2)} of ${t.goal} metres`);
}

// ------------------------------------------------------------------ terminal
const box = $('lines');
const IMPORTANT = /GO!|FINISHED|LANE CHANGE|Lane change DONE|(DRIVE|GO)_|NOT VALID|\[hardware\]|started/;
let ending = false;                 // Stop was pressed: the programs are closing
function addLines(lines) {
  if (!lines.length) return;
  box.querySelector('.empty')?.remove();
  const bottom = box.scrollHeight - box.scrollTop - box.clientHeight < 40, f = document.createDocumentFragment();
  for (const l of lines) {
    const d = document.createElement('div');
    const m = l.match(/^\[([\w./-]+?)(?:-\d+)?\] (?:\[(\w+)\] \[[\d.]+\] \[[^\]]+\]: )?(.*)$/);
    if (/\[(ERROR|FATAL)\]|Traceback|Error:/.test(l)) d.className = 'error';
    else if (/\[WARN(ING)?\]/.test(l)) d.className = 'warn';
    else if (IMPORTANT.test(m ? m[3] : l)) d.className = 'key';
    if (m) { const i = document.createElement('i'); i.textContent = m[1] + '  '; d.append(i, m[3]); } else d.textContent = l;
    if (ending) d.className = 'end';
    d.dataset.raw = l;
    f.append(d);
    if (!ending && l.includes('user interrupted with ctrl-c')) {
      ending = true;
      d.className = 'end';
      const note = document.createElement('div');
      note.className = 'key'; note.textContent = 'Stop. The programs are closing now. The grey lines below are normal, not a problem.';
      f.append(note);
    }
  }
  box.append(f);
  while (box.childElementCount > 4000) box.firstElementChild.remove();
  if (bottom) box.scrollTop = box.scrollHeight;
}
function clearLines() { ending = false; box.innerHTML = '<div class="empty">The text of the Pi terminal appears here after you press Run.</div>'; }
clearLines();
$('important').onchange = e => { box.classList.toggle('only', e.target.checked); box.scrollTop = box.scrollHeight; };
$('save').onclick = () => {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([[...box.children].filter(d => d.dataset.raw !== undefined).map(d => d.dataset.raw).join('\n')], { type: 'text/plain' }));
  a.download = (S?.run.log || 'amr_terminal.log'); a.click();
};
$('bar').onpointerdown = e => {     // pull the bar up or down to change the size
  if (e.target.closest('label, button')) return;
  const y = e.clientY, h = $('terminal').offsetHeight;
  $('bar').setPointerCapture(e.pointerId);
  $('bar').onpointermove = m => document.documentElement.style.setProperty('--term', Math.max(44, Math.min(innerHeight - 300, h + y - m.clientY)) + 'px');
  $('bar').onpointerup = () => { $('bar').onpointermove = null; };
};

look(['lab', 'rock', 'night'].includes(saved) ? saved : 'night');

// ------------------------------------------------------------------ news from the laptop program
const news = new EventSource('/events?key=' + key);
let first = true;
news.addEventListener('state', e => {
  S = JSON.parse(e.data);
  if (first) { first = false; $('host').value = S.host; $('user').value = S.user; if (S.demo) $('password').placeholder = 'Not needed in the demo'; if (S.run.task) document.querySelector(`[name=task][value="${S.run.task}"]`).checked = true; }
  text('logname', S.run.log || '');
  draw();
});
news.addEventListener('trail', e => { trail = JSON.parse(e.data); if (!wasIdle) scene?.setTrail(trail); });
news.addEventListener('point', e => { const p = JSON.parse(e.data); trail.push(p); if (!wasIdle) scene?.addTrail(p); });
news.addEventListener('clear', clearLines);
news.addEventListener('log', e => addLines(JSON.parse(e.data)));
let waiting = false;
news.onerror = () => {
  if (S) { S.link = 'off'; draw(); }                 // the band stops too
  message('The GUI program is closed. Start it again in the WSL terminal. This window comes back by itself.');
  if (waiting) return;
  waiting = true;
  const look4 = setInterval(async () => {           // the program is back? load the page again
    try { if ((await fetch('/', { cache: 'no-store', signal: AbortSignal.timeout(3000) })).ok) { clearInterval(look4); S = null; location.reload(); } } catch { /* not yet */ }
  }, 2000);
};

let before = performance.now();
function loop(now) { scene?.beat(music.beat()); scene?.frame(Math.min(0.1, (now - before) / 1000)); before = now; if (!window.freeze) requestAnimationFrame(loop); }
requestAnimationFrame(loop);
window.gui = { scene, music, state: () => S, loop };
