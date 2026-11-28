'use strict';

// Panel, Estadísticas, Alarmas y Sensores con el estado real de la planta.
// El servidor lo lee del gateway ESP32 por TCP/UNER y lo manda como evento SSE
// `planta` (ver server/server.js). Los botones mandan POST /api/ciclo, /api/emergencia
// y /api/velocidad, que el gateway escribe por Modbus en los robots.
// vista2d.js recibe un objeto con la misma forma que tenía el simulador (mock.js).

const $ = (id) => document.getElementById(id);
const vista = crearVista2D($('vista2d'));

// 'on' = verde, 'off' = rojo, 'idle' = gris (colores de Bootstrap).
const COLOR = { on: 'text-bg-success', off: 'text-bg-danger', idle: 'text-bg-secondary' };
// estado_rutina (40007).
const RUTINA = ['En reposo', 'Buscando pieza', 'Tomando pieza', 'Trasladando', 'Dejando pieza',
  'Esperando', 'Volviendo', 'Movimiento manual', 'Homing'];
const PARADA = ['-', 'final axial', 'final de giro', 'motor A sin pulsos', 'motor B sin pulsos',
  'límite de giro', 'fondo del recorrido', 'botón de emergencia', 'emergencia Modbus'];
const MAX_ALARMAS = 50;

let enlace = false;      // TCP con el ESP32
let espDir = '';
let planta = null;       // último evento `planta`
let velocidad = 50;
const alarmas = [];      // { hora, texto }, la más nueva primero
let activas = new Set(); // condiciones de alarma activas en la lectura anterior

function setBadge(el, texto, clase) {
  el.textContent = texto;
  el.className = `badge ${COLOR[clase]}`;
}

// Indicador grande: un icono, un valor y su color.
function setIndicador(id, icono, texto, color) {
  $(`${id}-icono`).className = `bi ${icono} fs-2 ${color}`;
  $(id).textContent = texto;
  $(id).className = `fs-5 fw-semibold ${color}`;
}

const uno = (v) => (Number.isFinite(v) ? v.toFixed(1) : '-');

function textoEstado(r) {
  if (!enlace || !r || !r.online) return 'Sin conexión';
  if (r.error === 1) return 'Emergencia';
  if (r.error) return `Error ${r.error}`;
  return RUTINA[r.estadoRutina] || `Rutina ${r.estadoRutina}`;
}

// Apertura del gripper para el dibujo y su texto: mm si el robot la informa (40015);
// si no, el ángulo del servo del bloque de sensores.
function gripper(r, s) {
  if (r && r.gripper > 0) return { mm: r.gripper, texto: `${uno(r.gripper)} mm` };
  if (s) return { mm: 40, texto: `${uno(s.servo[2].angulo)}°${s.servo[2].activo ? '' : ' (off)'}` };
  return { mm: 40, texto: '-' };
}

// Estado con la forma que espera vista2d.js.
function estadoVista() {
  const sis = planta && planta.sistema;
  const robots = [0, 1].map((i) => {
    const r = planta && planta.robots[i];
    const s = planta && planta.sensores[i];
    return {
      online: Boolean(enlace && r && r.online),
      estado: textoEstado(r),
      q1: r ? r.q1 : 90,
      q2: r ? r.q2 : 0,
      z: r ? r.z : 0,
      gripper: gripper(r, s).mm,
      progreso: 0,
    };
  });
  const pieza = (i) => {
    const r = planta && planta.robots[i];
    return r && r.online && r.pieza ? { cat: Math.max(0, Math.min(2, (r.categoria || 2) - 1)) } : null;
  };
  return {
    ciclo: Boolean(sis && sis.ciclo === 1),
    emergencia: Boolean(sis && sis.ciclo === 2),
    zonaIOcupada: Boolean(sis && sis.zonaI),
    robots,
    piezaR1: pieza(0),
    piezaI: null,
    piezaR2: pieza(1),
    categorias: sis ? sis.categorias : [0, 0, 0],
  };
}

function renderRobot(n, robot, r, s) {
  const parado = !robot.online || robot.estado === 'En reposo';
  setBadge($(`r${n}-estado`), robot.estado, robot.estado === 'Emergencia' || robot.estado.startsWith('Error') ? 'off' : parado ? 'idle' : 'on');
  const punta = herramientaEn(LAYOUT.robots[n - 1], robot.q1, robot.q2);
  $(`r${n}-x`).textContent = robot.online ? Math.round(punta.x) : '-';
  $(`r${n}-y`).textContent = robot.online ? Math.round(punta.y) : '-';
  $(`r${n}-z`).textContent = robot.online ? uno(r.z) : '-';
  $(`r${n}-gripper`).textContent = robot.online ? gripper(r, s).texto : '-';
  $(`r${n}-angulos`).textContent = robot.online ? `θ1 ${uno(r.q1)}° · θ2 ${uno(r.q2)}° · giro ${uno(r.rot)}°` : '';
}

function renderAlarmas() {
  const lista = $('alarmas');
  lista.replaceChildren();
  if (alarmas.length === 0) {
    const vacio = document.createElement('li');
    vacio.className = 'list-group-item text-body-secondary';
    vacio.textContent = 'Sin alarmas';
    lista.appendChild(vacio);
    return;
  }
  for (const a of alarmas) {
    const item = document.createElement('li');
    item.className = 'list-group-item';
    const icono = document.createElement('i');
    icono.className = 'bi bi-exclamation-triangle-fill text-danger me-2';
    item.append(icono, `${a.hora}  ${a.texto}`);
    lista.appendChild(item);
  }
}

// Condiciones de alarma de la lectura actual; se registran solo cuando aparecen.
function revisarAlarmas() {
  const ahora = new Set();
  if (!enlace) ahora.add('ESP32 desconectado');
  else if (planta) {
    if (planta.sistema && planta.sistema.ciclo === 2) ahora.add('Parada de emergencia');
    planta.robots.forEach((r, i) => {
      const n = `Robot ${i + 1}`;
      if (!r || !r.online) { ahora.add(`${n}: sin respuesta Modbus`); return; }
      if (r.error === 1) ahora.add(`${n}: parada de emergencia`);
      else if (r.error === 3) ahora.add(`${n}: PCF8574 sin respuesta (finales y botón de emergencia)`);
      else if (r.error) ahora.add(`${n}: error ${r.error}`);
      const s = planta.sensores[i];
      if (!s) return;
      if (s.encoder[0].raw === null) ahora.add(`${n}: encoder del hombro no responde`);
      if (s.encoder[1].raw === null) ahora.add(`${n}: encoder del codo no responde`);
      if (s.finales.hombro) ahora.add(`${n}: final del hombro pulsado`);
      if (s.finales.codo) ahora.add(`${n}: final del codo pulsado`);
    });
  }
  const hora = new Date().toLocaleTimeString();
  for (const texto of ahora) if (!activas.has(texto)) alarmas.unshift({ hora, texto });
  alarmas.length = Math.min(alarmas.length, MAX_ALARMAS);
  activas = ahora;
  $('alarmas-cuenta').textContent = ahora.size || '';
}

function fila(nombre, valor) {
  return `<tr><td class="text-body-secondary">${nombre}</td><td class="text-end">${valor}</td></tr>`;
}
const punto = (on, clase = 'text-warning') => `<i class="bi bi-circle-fill ${on ? clase : 'text-body-tertiary'}"></i>`;

function tof(t) {
  if (!t.responde) return 'no responde';
  if (t.sinMedida) return 'sin medida';
  if (t.fuera) return 'fuera de rango';
  return `${t.mm} mm`;
}

function renderSensores(i) {
  const cuerpo = $(`sens${i + 1}`);
  const r = planta && planta.robots[i];
  const s = planta && planta.sensores[i];
  if (!enlace || !r || !r.online) {
    cuerpo.innerHTML = '<p class="text-body-secondary mb-0">Sin conexión con el robot.</p>';
    return;
  }
  let h = '<table class="table table-sm mb-0"><tbody>';
  h += fila('Estado', textoEstado(r));
  h += fila('Punta X / Y (local)', `${uno(r.x)} / ${uno(r.y)} mm`);
  h += fila('θ1 / θ2', `${uno(r.q1)}° / ${uno(r.q2)}°`);
  h += fila('Z / giro del gripper', `${uno(r.z)} mm / ${uno(r.rot)}°`);
  h += fila('Velocidad hombro / codo', `${r.velHombro} % / ${r.velCodo} %`);
  h += fila('Error cartesiano', `${uno(r.errorCart)} mm`);
  h += fila('Pieza sujeta', r.pieza ? 'sí' : 'no');
  if (!s) {
    h += '</tbody></table><p class="text-body-secondary small mt-2 mb-0">El robot no tiene el bloque de sensores (40041..40064).</p>';
    cuerpo.innerHTML = h;
    return;
  }
  const f = s.finales;
  h += fila('Finales', `${punto(f.hombro)} hombro ${punto(f.codo)} codo ${punto(f.axial)} axial ${punto(f.giro)} giro`);
  h += fila('Emergencia', `${punto(f.emergBoton, 'text-danger')} botón ${punto(f.emergModbus, 'text-danger')} Modbus ${punto(f.pcf, 'text-success')} PCF8574`);
  h += fila('TOF1 / TOF2', `${tof(s.tof[0])} / ${tof(s.tof[1])}`);
  h += fila('Encoder hombro', s.encoder[0].raw === null ? 'no responde' : `raw ${s.encoder[0].raw} · imán ${s.encoder[0].iman}`);
  h += fila('Encoder codo', s.encoder[1].raw === null ? 'no responde' : `raw ${s.encoder[1].raw} · imán ${s.encoder[1].iman}`);
  ['Hombro', 'Codo'].forEach((nombre, k) => {
    const l = s.lazo[k];
    h += fila(`Lazo ${nombre.toLowerCase()} (${l.activo ? 'ON' : 'off'})`, `${uno(l.angulo)}° → ${uno(l.objetivo)}°`);
  });
  h += fila('Servos hombro / codo / gripper', s.servo.map((v) => `${uno(v.angulo)}°${v.activo ? '' : ' (off)'}`).join(' / '));
  h += fila('Motores A / B', `${s.motores.a} / ${s.motores.b} flancos${s.motores.moviendo ? ' (moviendo)' : ''}${s.motores.topeZ ? '' : ' · sin tope Z'}`);
  h += fila('Última parada del extremo', PARADA[s.extParada] || s.extParada);
  h += fila('Homing hombro / codo / extremo', `${s.homing.hombro} / ${s.homing.codo} / ${s.homing.extremo}${s.ir ? ' · ir en curso' : ''}`);
  h += fila('Modbus: ID / pedidos / CRC mal', `${r.role} / ${s.modbusOk} / ${s.modbusCrc}`);
  h += fila('Encendido hace', `${s.segundos} s`);
  cuerpo.innerHTML = `${h}</tbody></table>`;
}

function renderPanel() {
  const e = estadoVista();
  const sis = planta && planta.sistema;

  $('enlace').textContent = enlace ? `ESP32 ${espDir}` : `ESP32 sin conexión${espDir ? ` (${espDir})` : ''}`;
  $('enlace').className = `badge ms-auto border-0 ${enlace ? 'text-bg-success' : 'text-bg-danger'}`;

  if (!enlace || !sis) setIndicador('t-ciclo', 'bi-wifi-off', 'Sin datos', 'text-body-secondary');
  else if (e.emergencia) setIndicador('t-ciclo', 'bi-exclamation-octagon-fill', 'Emergencia', 'text-danger');
  else if (e.ciclo) setIndicador('t-ciclo', 'bi-play-circle-fill', 'En curso', 'text-success');
  else setIndicador('t-ciclo', 'bi-pause-circle-fill', 'Detenido', 'text-body-secondary');

  if (e.zonaIOcupada) setIndicador('t-zona', 'bi-lock-fill', 'Ocupada', 'text-warning');
  else setIndicador('t-zona', 'bi-unlock-fill', 'Libre', 'text-success');

  const cicloSeg = sis && sis.cicloMs ? (sis.cicloMs / 1000).toFixed(1) : null;
  $('t-piezas').textContent = sis ? sis.piezas : '-';
  $('t-tiempo').textContent = cicloSeg === null ? '-' : `${cicloSeg} s`;

  $('velocidad-valor').textContent = `${velocidad}%`;
  $('b-iniciar').disabled = !enlace || e.ciclo || e.emergencia;
  $('b-detener').disabled = !enlace || !e.ciclo;
  $('b-emergencia').disabled = !enlace;
  $('b-emergencia-icono').className = e.emergencia ? 'bi bi-arrow-counterclockwise' : 'bi bi-exclamation-octagon-fill';
  $('b-emergencia-texto').textContent = e.emergencia ? 'Rearmar' : 'Parada de emergencia';

  [1, 2].forEach((n) => renderRobot(n, e.robots[n - 1], planta && planta.robots[n - 1], planta && planta.sensores[n - 1]));

  $('s-piezas').textContent = sis ? sis.piezas : 0;
  $('s-ciclo').textContent = cicloSeg ?? '-';
  e.categorias.forEach((n, i) => { $(`s-cat${i}`).textContent = n; });

  revisarAlarmas();
  renderAlarmas();
  renderSensores(0);
  renderSensores(1);
  vista.dibujar(e);
}

async function comando(nombre, v) {
  const msg = $('cmd-msg');
  msg.textContent = 'enviando…';
  msg.className = 'small text-body-secondary';
  try {
    const res = await fetch(`/api/${nombre}`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ v }),
    });
    const data = await res.json();
    if (!res.ok) throw new Error(data.error || (data.ack === 0 ? 'ningún robot confirmó' : `HTTP ${res.status}`));
    const quien = ['R1', 'R2'].filter((_, i) => data.ack & (1 << i)).join(' y ');
    msg.textContent = `${nombre} = ${data.valor}: confirmó ${quien}`;
    msg.className = 'small text-success';
  } catch (err) {
    msg.textContent = `${nombre}: ${err.message}`;
    msg.className = 'small text-danger';
  }
}

$('b-iniciar').addEventListener('click', () => comando('ciclo', 1));
$('b-detener').addEventListener('click', () => comando('ciclo', 0));
$('b-emergencia').addEventListener('click', () => {
  const sis = planta && planta.sistema;
  comando('emergencia', sis && sis.ciclo === 2 ? 0 : 1);
});
$('velocidad').addEventListener('input', (e) => {
  velocidad = Number(e.target.value);
  $('velocidad-valor').textContent = `${velocidad}%`;
});
$('velocidad').addEventListener('change', () => comando('velocidad', velocidad));

// Conexión al ESP32: el botón de la barra abre el diálogo; se guarda en el servidor (esp.json).
$('m-esp').addEventListener('show.bs.modal', async () => {
  $('esp-msg').textContent = '';
  try {
    const c = await (await fetch('/api/esp')).json();
    $('esp-host').value = c.host;
    $('esp-port').value = c.port;
  } catch { /* se queda con lo que haya */ }
});
$('f-esp').addEventListener('submit', async (ev) => {
  ev.preventDefault();
  $('esp-msg').className = 'small mt-2 text-body-secondary';
  $('esp-msg').textContent = 'Conectando…';
  try {
    const res = await fetch('/api/esp', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ host: $('esp-host').value.trim(), port: Number($('esp-port').value) }),
    });
    const data = await res.json();
    if (!res.ok) throw new Error(data.error || `HTTP ${res.status}`);
    bootstrap.Modal.getInstance($('m-esp')).hide();
  } catch (err) {
    $('esp-msg').className = 'small mt-2 text-danger';
    $('esp-msg').textContent = err.message;
  }
});

const eventos = new EventSource('/api/events');
eventos.addEventListener('state', (e) => {
  const s = JSON.parse(e.data);
  enlace = s.connected;
  espDir = s.esp;
  renderPanel();
});
eventos.addEventListener('planta', (e) => {
  planta = JSON.parse(e.data);
  renderPanel();
});
eventos.onerror = () => {
  enlace = false;
  renderPanel();
};

renderPanel();
