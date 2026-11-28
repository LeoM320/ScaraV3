'use strict';

// Geometría de la celda y cinemática de los brazos. Unidades: mm y grados.
//
// Marco del mundo: origen en la zona I, donde se cruzan las áreas de trabajo de
// los dos robots. +X a la derecha y +Y hacia arriba en la vista en planta.
//
// Cada brazo usa la cinemática del firmware (README de reference/): θ1 desde +X,
// θ2 relativo al primer eslabón, antihorario positivo. Las bases no están giradas,
// así que el marco local de cada robot es el del mundo trasladado a su base.

const L1 = 200;
const L2 = 200;
const R_MIN = 285; // espacio de trabajo operativo (R_MIN_OP_MM y R_MAX_OP_MM de config.h)
const R_MAX = 380;

// Los robots se acomodan a mano en cada montaje: acá se cambia dónde están.
// `codo` es la rama de la cinemática inversa (-1 o +1) y tiene que dejar θ1 dentro de 0°..180°.
const LAYOUT = {
  robots: [
    { nombre: 'Robot 1', base: { x: -300, y: -140 }, codo: -1 },
    { nombre: 'Robot 2', base: { x: 300, y: -140 }, codo: 1 },
  ],
  A: { x: -230, y: 150 },               // donde R1 toma la pieza (frente de la guía)
  guiaLargo: 200,                       // la guía sigue hacia -X desde A
  I: { x: 0, y: 0 },                    // zona de transferencia
  zonaITam: 80,
  B: [                                  // un sector por categoría: corta, media, larga
    { x: 250, y: 160 },
    { x: 330, y: 160 },
    { x: 410, y: 160 },
  ],
  sectorTam: { ancho: 80, alto: 100 },
};

const aRad = (grados) => (grados * Math.PI) / 180;
const aGrados = (rad) => (rad * 180) / Math.PI;

// Posición del codo en el mundo.
function codoEn(robot, q1) {
  return {
    x: robot.base.x + L1 * Math.cos(aRad(q1)),
    y: robot.base.y + L1 * Math.sin(aRad(q1)),
  };
}

// Cinemática directa: posición de la herramienta en el mundo.
function herramientaEn(robot, q1, q2) {
  return {
    x: robot.base.x + L1 * Math.cos(aRad(q1)) + L2 * Math.cos(aRad(q1 + q2)),
    y: robot.base.y + L1 * Math.sin(aRad(q1)) + L2 * Math.sin(aRad(q1 + q2)),
  };
}

// Cinemática inversa para llevar la herramienta a `punto` (en el mundo).
function angulosPara(robot, punto) {
  const dx = punto.x - robot.base.x;
  const dy = punto.y - robot.base.y;
  const c = (dx * dx + dy * dy - L1 * L1 - L2 * L2) / (2 * L1 * L2);
  const q2 = robot.codo * aGrados(Math.acos(Math.min(1, Math.max(-1, c))));
  const q1 = aGrados(
    Math.atan2(dy, dx) - Math.atan2(L2 * Math.sin(aRad(q2)), L1 + L2 * Math.cos(aRad(q2)))
  );
  return { q1, q2 };
}
