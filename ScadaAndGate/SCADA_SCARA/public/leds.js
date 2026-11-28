'use strict';

const LED_COUNT = 4;
const LOG_LINES = 100;

const $conn = document.getElementById('conn');
const $leds = document.getElementById('leds');
const $error = document.getElementById('error');
const $log = document.getElementById('log');
const $buttons = document.querySelectorAll('.actions button');

let current = { connected: false, leds: Array(LED_COUNT).fill(false) };

const ledButtons = Array.from({ length: LED_COUNT }, (_, i) => {
  const btn = document.createElement('button');
  btn.className = 'led btn btn-outline-secondary';
  btn.innerHTML = `<span class="dot"></span><span>LED ${i + 1}</span><small></small>`;
  btn.addEventListener('click', () => post({ led: i + 1, on: !current.leds[i] }));
  $leds.appendChild(btn);
  return btn;
});

function render(state) {
  current = state;
  $conn.textContent = state.connected ? `conectado a ${state.esp}` : 'sin conexión';
  $conn.className = `badge ${state.connected ? 'text-bg-success' : 'text-bg-danger'}`;
  ledButtons.forEach((btn, i) => {
    const on = state.leds[i];
    btn.classList.toggle('on', on);
    btn.setAttribute('aria-pressed', String(on));
    btn.querySelector('small').textContent = on ? 'ON' : 'OFF';
    btn.disabled = !state.connected;
  });
  $buttons.forEach((b) => { b.disabled = !state.connected; });
}

function showError(message) {
  $error.hidden = !message;
  $error.textContent = message || '';
}

async function api(method, body) {
  try {
    const res = await fetch('/api/leds', {
      method,
      headers: { 'Content-Type': 'application/json' },
      body: body ? JSON.stringify(body) : undefined,
    });
    const data = await res.json();
    if (!res.ok) throw new Error(data.error || `HTTP ${res.status}`);
    showError('');
    render(data);
  } catch (err) {
    showError(err.message);
  }
}

const post = (body) => api('POST', body);

document.getElementById('all-on').addEventListener('click', () => post({ mask: 0x0f, value: 0x0f }));
document.getElementById('all-off').addEventListener('click', () => post({ mask: 0x0f, value: 0x00 }));
document.getElementById('read').addEventListener('click', () => api('GET'));

function logFrame({ dir, hex }) {
  const line = document.createElement('div');
  line.className = dir === 'TX' ? 'text-info' : 'text-success';
  line.textContent = `${new Date().toLocaleTimeString()}  ${dir}  ${hex}`;
  $log.appendChild(line);
  while ($log.childElementCount > LOG_LINES) $log.firstChild.remove();
  $log.scrollTop = $log.scrollHeight;
}

const events = new EventSource('/api/events');
events.addEventListener('state', (e) => render(JSON.parse(e.data)));
events.addEventListener('frame', (e) => logFrame(JSON.parse(e.data)));
events.onerror = () => render({ ...current, connected: false });

render(current);
