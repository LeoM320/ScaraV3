'use strict';

// Comandos UNER del gateway ESP32 (GATEWAY_ESP32/main/tcp.c). Los registros viajan crudos:
// los decodifica la página (index.html), así el mapa de registros está en un solo lugar.

const CMD = {
  GET_ROBOT: 0x20, // [robot]                   -> [robot, online, 24 x u16 LE]
  GET_WIFI: 0x24,  // vacío                     -> JSON de la red del ESP
  GET_REDES: 0x25, // vacío                     -> JSON de las redes que ve (~2 s)
  ESCRIBIR: 0x30,  // [robot, reg u16, val u16] -> [robot, 1 confirmó / 0 no]
  SET_WIFI: 0x34,  // [ssid 0 clave 0 ip]       -> [1 guardada / 0 inválida]
  ERROR: 0xff,     // respuesta: [cmd_origen, código]
};

const ERR = {
  UNKNOWN_CMD: 0x01,
  BAD_LENGTH: 0x02,
  BAD_CHECKSUM: 0x03,
  BAD_PARAM: 0x04,
};

const REGS = 24; // registros que el gateway lee de cada robot (40001..40024, mapa del acuerdo)

// GET_ROBOT -> { robot, online, n, reg[24] }
function decodeRobot(p) {
  if (p.length !== 2 + 2 * REGS) throw new Error(`GET_ROBOT: ${p.length} bytes, se esperaban ${2 + 2 * REGS}`);
  return {
    robot: p[0],
    online: p[1] !== 0,
    n: REGS,
    reg: Array.from({ length: REGS }, (_, i) => p.readUInt16LE(2 + 2 * i)),
  };
}

// ESCRIBIR: payload del pedido.
function escribirPayload(robot, reg, valor) {
  const b = Buffer.alloc(5);
  b[0] = robot;
  b.writeUInt16LE(reg, 1);
  b.writeUInt16LE(valor & 0xffff, 3);
  return b;
}

module.exports = { CMD, ERR, REGS, decodeRobot, escribirPayload };
