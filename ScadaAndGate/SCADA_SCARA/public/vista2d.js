'use strict';

// Vista en planta (2D) de la celda, dibujada en SVG. Unidades del dibujo = mm.
// Geometría y cinemática en cinematica.js; el estado lo arma panel.js con los datos del ESP32.
//
// El SVG tiene +Y hacia abajo, así que la geometría va dentro de un grupo espejado
// (`mundo`) y los textos en otro grupo sin espejar, con la Y cambiada de signo.

const SVG_NS = 'http://www.w3.org/2000/svg';
const NOMBRES_CAT = ['Corta', 'Media', 'Larga'];
const LARGO_PIEZA = [50, 90, 130]; // largo dibujado de cada categoría, mm
const ANCHO_PIEZA = 28;
const COLA_A = [40, 60, 50];       // piezas esperando en la guía

function nodo(tag, atributos, padre) {
  const n = document.createElementNS(SVG_NS, tag);
  for (const [clave, valor] of Object.entries(atributos)) n.setAttribute(clave, valor);
  if (padre) padre.appendChild(n);
  return n;
}

function texto(padre, x, y, contenido, clase = '') {
  const t = nodo('text', { x, y: -y, class: `v-texto ${clase}`, 'text-anchor': 'middle' }, padre);
  t.textContent = contenido;
  return t;
}

// Rectángulo de pieza centrado en el origen; se coloca con `colocarPieza`.
function crearPieza(padre, clase = 'v-pieza') {
  return nodo('rect', { class: clase, height: ANCHO_PIEZA, y: -ANCHO_PIEZA / 2, visibility: 'hidden' }, padre);
}

function colocarPieza(rect, pieza, x, y, angulo) {
  if (!pieza) {
    rect.setAttribute('visibility', 'hidden');
    return;
  }
  const largo = LARGO_PIEZA[pieza.cat];
  rect.setAttribute('visibility', 'visible');
  rect.setAttribute('class', `v-pieza cat${pieza.cat}`);
  rect.setAttribute('width', largo);
  rect.setAttribute('x', -largo / 2);
  rect.setAttribute('transform', `translate(${x} ${y}) rotate(${angulo})`);
}

function crearAlcance(padre, robot, numero) {
  const id = `clip-r${numero}`;
  const { x, y } = robot.base;
  const anillo = (r) =>
    `M ${x + r} ${y} A ${r} ${r} 0 1 0 ${x - r} ${y} A ${r} ${r} 0 1 0 ${x + r} ${y} Z`;
  const clip = nodo('clipPath', { id }, padre);
  nodo('rect', { x: x - R_MAX, y, width: 2 * R_MAX, height: R_MAX }, clip); // solo adelante de la base
  nodo('path', { class: `v-alcance robot-${numero}`, 'fill-rule': 'evenodd', d: anillo(R_MAX) + anillo(R_MIN), 'clip-path': `url(#${id})` }, padre);
}

function crearBrazo(mundo, etiquetas, robot, numero) {
  const g = nodo('g', { class: `robot-${numero}` }, mundo);
  const eslabon1 = nodo('line', { class: 'v-eslabon' }, g);
  const eslabon2 = nodo('line', { class: 'v-eslabon' }, g);
  nodo('circle', { class: 'v-junta', cx: robot.base.x, cy: robot.base.y, r: 28 }, g);
  const codo = nodo('circle', { class: 'v-junta', r: 13 }, g);
  const pinza = nodo('path', { class: 'v-pinza' }, g);
  const punta = nodo('circle', { class: 'v-punta' }, g);
  const pieza = crearPieza(g);
  texto(etiquetas, robot.base.x, robot.base.y - 55, robot.nombre, `robot-${numero}`);
  return { eslabon1, eslabon2, codo, pinza, punta, pieza };
}

function dibujarBrazo(brazo, robot, datos, pieza) {
  const codo = codoEn(robot, datos.q1);
  const punta = herramientaEn(robot, datos.q1, datos.q2);
  const fi = aRad(datos.q1 + datos.q2); // hacia dónde apunta el antebrazo
  const d = { x: Math.cos(fi), y: Math.sin(fi) };
  const n = { x: -d.y, y: d.x };
  const h = datos.gripper / 2;
  const f = 16; // mitad del largo de los dedos

  brazo.eslabon1.setAttribute('x1', robot.base.x);
  brazo.eslabon1.setAttribute('y1', robot.base.y);
  brazo.eslabon1.setAttribute('x2', codo.x);
  brazo.eslabon1.setAttribute('y2', codo.y);
  brazo.eslabon2.setAttribute('x1', codo.x);
  brazo.eslabon2.setAttribute('y1', codo.y);
  brazo.eslabon2.setAttribute('x2', punta.x);
  brazo.eslabon2.setAttribute('y2', punta.y);
  brazo.codo.setAttribute('cx', codo.x);
  brazo.codo.setAttribute('cy', codo.y);

  // Dos dedos a los lados de la herramienta, separados por la apertura del gripper.
  const dedo = (lado) => {
    const cx = punta.x + n.x * h * lado;
    const cy = punta.y + n.y * h * lado;
    return `M ${cx - d.x * f} ${cy - d.y * f} L ${cx + d.x * f} ${cy + d.y * f}`;
  };
  brazo.pinza.setAttribute('d', `${dedo(1)} ${dedo(-1)}`);

  brazo.punta.setAttribute('cx', punta.x);
  brazo.punta.setAttribute('cy', punta.y);
  brazo.punta.setAttribute('r', 6 + Math.max(0, datos.z) * 0.1); // más alto = más grande
  brazo.eslabon1.parentNode.style.opacity = datos.online === false ? 0.3 : 1; // robot sin respuesta
  colocarPieza(brazo.pieza, pieza, punta.x, punta.y, datos.q1 + datos.q2);
}

function crearVista2D(contenedor) {
  const svg = nodo('svg', { viewBox: '-700 -290 1400 520', role: 'img', 'aria-label': 'Vista en planta de los dos robots' });
  const mundo = nodo('g', { transform: 'scale(1 -1)' }, svg);
  const etiquetas = nodo('g', {}, svg);
  const { A, I, B, robots, guiaLargo, zonaITam, sectorTam } = LAYOUT;

  // Área de trabajo de cada robot.
  robots.forEach((robot, i) => crearAlcance(mundo, robot, i + 1));

  // Zona A: guía y piezas esperando.
  nodo('line', { class: 'v-guia', x1: A.x + 30, y1: A.y, x2: A.x + 30 - guiaLargo, y2: A.y }, mundo);
  let borde = A.x + 20;
  for (const largo of COLA_A) {
    nodo('rect', { class: 'v-pieza cola', x: borde - largo, y: A.y - ANCHO_PIEZA / 2, width: largo, height: ANCHO_PIEZA }, mundo);
    borde -= largo + 10;
  }
  texto(etiquetas, A.x - 70, A.y + 40, 'A · guía de piezas');

  // Zona I: transferencia, origen de coordenadas.
  const zonaI = nodo('rect', { class: 'v-zona', x: I.x - zonaITam / 2, y: I.y - zonaITam / 2, width: zonaITam, height: zonaITam }, mundo);
  nodo('path', { class: 'v-eje', d: `M ${I.x - 12} ${I.y} H ${I.x + 12} M ${I.x} ${I.y - 12} V ${I.y + 12}` }, mundo);
  const piezaI = crearPieza(mundo);
  texto(etiquetas, I.x, I.y - zonaITam / 2 - 14, 'I · origen (0, 0)');

  // Zona B: un sector por categoría.
  const cuentas = B.map((c, k) => {
    nodo('rect', { class: `v-sector cat${k}`, x: c.x - sectorTam.ancho / 2, y: c.y - sectorTam.alto / 2, width: sectorTam.ancho, height: sectorTam.alto }, mundo);
    texto(etiquetas, c.x, c.y + sectorTam.alto / 2 + 22, NOMBRES_CAT[k]);
    return texto(etiquetas, c.x, c.y - 8, '0', 'v-cuenta');
  });
  texto(etiquetas, B[1].x, B[1].y + sectorTam.alto / 2 + 52, 'B · clasificación');

  const brazos = robots.map((robot, i) => crearBrazo(mundo, etiquetas, robot, i + 1));

  contenedor.replaceChildren(svg);

  return {
    dibujar(estado) {
      zonaI.classList.toggle('ocupada', estado.zonaIOcupada);
      colocarPieza(piezaI, estado.piezaI, I.x, I.y, estado.piezaI ? estado.piezaI.ang : 0);
      robots.forEach((robot, i) => {
        dibujarBrazo(brazos[i], robot, estado.robots[i], i === 0 ? estado.piezaR1 : estado.piezaR2);
      });
      estado.categorias.forEach((n, k) => { cuentas[k].textContent = n; });
    },
  };
}
