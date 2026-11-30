'use strict';

// ESP32 simulado: servidor TCP que habla UNER con los comandos del gateway. Sirve para probar
// el SCADA sin hardware: el robot 1 mueve el brazo y el robot 2 no responde (offline).
//
//   npm run sim

const net = require('node:net');
const { encode, UnerParser, toHex } = require('./uner');
const { CMD, ERR, REGS } = require('./commands');

// Registros crudos del robot 1 (mapa del acuerdo, Src/registros.h). Posiciones en los ejes del
// robot (origen en el hombro), mm x10.
function robotSimulado(t, reg) {
  const q1 = 60 + 30 * Math.sin(t / 3);
  const q2 = 70 + 25 * Math.sin(t / 2);
  const r = (d) => (d * Math.PI) / 180;
  const u = (v) => Math.round(v * 10) & 0xffff;
  const marcha = reg[5] === 1;                // inicio_ciclo (lo escribe la HMI)
  reg[0] = reg[0] || 1;                       // rol
  reg[1] = 0;                                 // error
  reg[2] = marcha && Math.sin(t / 3) > 0 ? 1 : 0;  // pieza
  reg[3] = marcha && Math.sin(t / 3) > 0.8 ? 1 : 0; // en la zona I
  reg[4] = reg[2];                            // sync CAN
  reg[8] = 0;                                 // accion
  reg[10] = marcha ? 20 : 0;
  reg[11] = marcha ? 30 : 0;
  reg[19] = u(200 * Math.cos(r(q1)) + 200 * Math.cos(r(q1 + q2)));
  reg[20] = u(200 * Math.sin(r(q1)) + 200 * Math.sin(r(q1 + q2)));
  reg[21] = u(q1);
  reg[22] = u(q2);
  reg[23] = u(1.5);
}

function createSimulator({ log = () => {} } = {}) {
  const inicio = Date.now();
  const regs = [new Array(REGS).fill(0), new Array(REGS).fill(0)];

  const server = net.createServer((socket) => {
    const parser = new UnerParser();
    const send = (cmd, payload) => socket.write(encode(cmd, payload));
    log(`cliente conectado: ${socket.remoteAddress}:${socket.remotePort}`);

    socket.on('data', (chunk) => {
      for (const { cmd, payload } of parser.push(chunk)) {
        if (![CMD.GET_ROBOT, CMD.GET_WIFI].includes(cmd)) log(`RX cmd=0x${cmd.toString(16)} [${toHex(payload)}]`);
        if (cmd === CMD.GET_ROBOT) {
          const n = payload[0];
          if (payload.length !== 1) { send(CMD.ERROR, [cmd, ERR.BAD_LENGTH]); continue; }
          if (n !== 1 && n !== 2) { send(CMD.ERROR, [cmd, ERR.BAD_PARAM]); continue; }
          if (n === 1) robotSimulado((Date.now() - inicio) / 1000, regs[0]);
          const p = Buffer.alloc(2 + 2 * REGS);
          p[0] = n;
          p[1] = n === 1 ? 1 : 0;
          regs[n - 1].forEach((v, i) => p.writeUInt16LE(v, 2 + 2 * i));
          send(cmd, p);
        } else if (cmd === CMD.ESCRIBIR) {
          if (payload.length !== 5) { send(CMD.ERROR, [cmd, ERR.BAD_LENGTH]); continue; }
          const n = payload[0];
          const i = payload.readUInt16LE(1) - 40001;
          const ok = n === 1 && i >= 0 && i < REGS;
          if (ok) regs[0][i] = payload.readUInt16LE(3);
          send(cmd, [n, ok ? 1 : 0]);
        } else if (cmd === CMD.GET_WIFI) {
          send(cmd, Buffer.from(JSON.stringify({ ssid: 'simulador', ip_fija: '', ip: '127.0.0.1', conectado: 1, motivo: 0, ap: 'Red1', ap_ip: '192.168.4.1', puerto: 30000 })));
        } else if (cmd === CMD.GET_REDES) {
          send(cmd, Buffer.from('[{"ssid":"simulador","rssi":-40,"canal":1,"seg":3}]'));
        } else if (cmd === CMD.SET_WIFI) {
          send(cmd, [1]);
        } else {
          send(CMD.ERROR, [cmd, ERR.UNKNOWN_CMD]);
        }
      }
    });
    socket.on('error', () => {});
    socket.on('close', () => log('cliente desconectado'));
  });

  return { server };
}

if (require.main === module) {
  const port = Number(process.env.ESP_PORT || 30000);
  const sim = createSimulator({ log: (msg) => console.log(`[sim] ${msg}`) });
  sim.server.listen(port, () => console.log(`[sim] ESP32 simulado escuchando en el puerto ${port}`));
}

module.exports = { createSimulator };
