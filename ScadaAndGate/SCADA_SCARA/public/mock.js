'use strict';

// Simulador del sistema, para armar la interfaz sin el ESP32.
// Entrega lo que más adelante llegará del ESP: ángulos, Z y gripper de cada brazo,
// piezas, contadores y alarmas. panel.js y vista2d.js solo leen `mock.estado`.
//
// Un ciclo es una lista de pasos (PASOS). En cada paso los dos brazos se mueven a
// una nueva pose, interpolando los ángulos de las juntas. R1 ya busca la
// siguiente pieza mientras R2 transporta la anterior (pasos 4 a 7 se repiten).

const ZARRIBA = 50;
const ZSUELTA = 10;
const ZABAJO = 0;
const ABIERTO = 60; // apertura del gripper, mm
const CERRADO = 30;

const [ROBOT1, ROBOT2] = LAYOUT.robots;
const PUNTO_A = LAYOUT.A;
const PUNTO_I = LAYOUT.I;

function pose(robot, punto, z, gripper) {
  return { ...angulosPara(robot, punto), z, gripper };
}

const INICIO = { q1: 90, q2: 0, z: ZARRIBA, gripper: ABIERTO }; // HOME: brazo extendido
const ESPERA_R2 = pose(ROBOT2, { x: 60, y: 60 }, ZARRIBA, ABIERTO);

// Estas dos dependen de la categoría de la pieza que lleva R2, así que se calculan al empezar el paso.
const sobreB = (m) => pose(ROBOT2, LAYOUT.B[m.estado.piezaR2.cat], ZARRIBA, CERRADO);
const enB = (m) => pose(ROBOT2, LAYOUT.B[m.estado.piezaR2.cat], ZSUELTA, ABIERTO);

// dur: segundos a velocidad 100 %. fin: evento al terminar el paso (ver _fin).
const PASOS = [
  { dur: 1.5, zonaI: false,
    r1: ['Buscando pieza', pose(ROBOT1, PUNTO_A, ZARRIBA, ABIERTO)],
    r2: ['Esperando pieza', ESPERA_R2] },
  { dur: 1.2, zonaI: false, fin: 'tomaR1',
    r1: ['Tomando pieza', pose(ROBOT1, PUNTO_A, ZABAJO, CERRADO)],
    r2: ['Esperando pieza', ESPERA_R2] },
  { dur: 2.0, zonaI: true,
    r1: ['Trasladando a I', pose(ROBOT1, PUNTO_I, ZARRIBA, CERRADO)],
    r2: ['Esperando pieza', ESPERA_R2] },
  { dur: 1.2, zonaI: true, fin: 'dejaI',
    r1: ['Dejando pieza en I', pose(ROBOT1, PUNTO_I, ZSUELTA, ABIERTO)],
    r2: ['Esperando pieza', ESPERA_R2] },
  // Desde acá el ciclo se repite.
  { dur: 2.0, zonaI: true, fin: 'tomaR2',
    r1: ['Buscando pieza', pose(ROBOT1, PUNTO_A, ZARRIBA, ABIERTO)],
    r2: ['Tomando pieza', pose(ROBOT2, PUNTO_I, ZSUELTA, CERRADO)] },
  { dur: 2.2, zonaI: false, fin: 'tomaR1',
    r1: ['Tomando pieza', pose(ROBOT1, PUNTO_A, ZABAJO, CERRADO)],
    r2: ['Trasladando a B', sobreB] },
  { dur: 2.0, zonaI: true, fin: 'dejaB',
    r1: ['Trasladando a I', pose(ROBOT1, PUNTO_I, ZARRIBA, CERRADO)],
    r2: ['Dejando pieza en B', enB] },
  { dur: 1.6, zonaI: true, fin: 'dejaI',
    r1: ['Dejando pieza en I', pose(ROBOT1, PUNTO_I, ZSUELTA, ABIERTO)],
    r2: ['Volviendo a espera', ESPERA_R2] },
];
const PASO_REPETIR = 4;

const mock = {
  paso: 0,
  t: 0,           // tiempo dentro del paso, en segundos a velocidad 100 %
  relojCiclo: 0,  // segundos reales desde la última pieza terminada
  desde: null,    // poses al empezar el paso
  hasta: null,    // poses a las que va

  estado: {
    ciclo: false,
    emergencia: false,
    zonaIOcupada: false,
    velocidad: 50,
    robots: [
      { estado: 'Detenido', ...INICIO, progreso: 0 },
      { estado: 'Detenido', ...INICIO, progreso: 0 },
    ],
    piezaR1: null, // { cat } mientras la lleva el gripper
    piezaI: null,  // { cat, ang } apoyada en la zona I
    piezaR2: null,
    piezas: 0,
    cicloSeg: null,
    categorias: [0, 0, 0], // corta, media, larga
    alarmas: [],
  },

  iniciar() {
    if (!this.estado.emergencia) this.estado.ciclo = true;
  },

  detener() {
    this.estado.ciclo = false;
  },

  emergencia() {
    this.estado.ciclo = false;
    this.estado.emergencia = true;
    this.estado.alarmas.unshift({ hora: new Date().toLocaleTimeString(), texto: 'Parada de emergencia' });
  },

  rearmar() {
    this.estado.emergencia = false;
  },

  setVelocidad(porcentaje) {
    this.estado.velocidad = porcentaje;
  },

  // `dt` en segundos reales desde la llamada anterior.
  tick(dt) {
    const s = this.estado;
    this._textos();
    if (!s.ciclo || s.velocidad === 0) return;

    this.relojCiclo += dt;
    this.t += (dt * s.velocidad) / 100;

    let paso = PASOS[this.paso];
    if (this.t >= paso.dur) {
      this._moverRobots(1);
      this._fin(paso.fin);
      this.paso = this.paso === PASOS.length - 1 ? PASO_REPETIR : this.paso + 1;
      this.t = 0;
      this._empezarPaso();
      paso = PASOS[this.paso];
    }
    this._moverRobots(this.t / paso.dur);
    s.zonaIOcupada = paso.zonaI;
  },

  _empezarPaso() {
    const paso = PASOS[this.paso];
    this.desde = this.estado.robots.map(({ q1, q2, z, gripper }) => ({ q1, q2, z, gripper }));
    this.hasta = [paso.r1[1], paso.r2[1]].map((p) => (typeof p === 'function' ? p(this) : p));
  },

  // `avance` va de 0 a 1 dentro del paso; la curva suaviza arranque y frenado.
  _moverRobots(avance) {
    const e = avance * avance * (3 - 2 * avance);
    this.estado.robots.forEach((robot, i) => {
      for (const k of ['q1', 'q2', 'z', 'gripper']) {
        robot[k] = this.desde[i][k] + (this.hasta[i][k] - this.desde[i][k]) * e;
      }
      robot.progreso = avance * 100;
    });
  },

  _fin(evento) {
    const s = this.estado;
    if (evento === 'tomaR1') {
      s.piezaR1 = { cat: Math.floor(Math.random() * 3) };
    } else if (evento === 'dejaI') {
      const r1 = s.robots[0];
      s.piezaI = { ...s.piezaR1, ang: r1.q1 + r1.q2 };
      s.piezaR1 = null;
    } else if (evento === 'tomaR2') {
      s.piezaR2 = s.piezaI;
      s.piezaI = null;
    } else if (evento === 'dejaB') {
      s.categorias[s.piezaR2.cat] += 1;
      s.piezas += 1;
      s.piezaR2 = null;
      s.cicloSeg = Math.round(this.relojCiclo * 10) / 10;
      this.relojCiclo = 0;
    }
  },

  _textos() {
    const s = this.estado;
    s.robots.forEach((robot, i) => {
      if (s.emergencia) robot.estado = 'Emergencia';
      else if (!s.ciclo) robot.estado = 'Detenido';
      else robot.estado = PASOS[this.paso][i === 0 ? 'r1' : 'r2'][0];
    });
  },
};

mock._empezarPaso();
