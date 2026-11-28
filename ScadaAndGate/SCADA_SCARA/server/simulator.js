'use strict';

// ESP32 simulado: servidor TCP que habla UNER con los comandos del gateway. Sirve para probar
// el SCADA sin hardware: el robot 1 mueve el brazo y el robot 2 no responde (offline).
//
//   npm run sim

const net = require('node:net');
const { encode, UnerParser, toHex } = require('./uner');
const { CMD, ERR, REGS } = require('./commands');

// Registros crudos del robot 1 (mismo mapa que Src/registros.h del STM32).
function robotSimulado(t, reg) {
  const q1 = 60 + 30 * Math.sin(t / 3);
  const q2 = 70 + 25 * Math.sin(t / 2);
  const r = (d) => (d * Math.PI) / 180;
  const u = (v) => Math.round(v * 10) & 0xffff;
  // 0..23 acuerdo, 24..39 nuestros (40025..40040). Posiciones en el sistema comun (origen en I).
  const e = reg[34], c = reg[33];             // emergencia y ciclo (los escribe la HMI)
  reg[0] = 1;                                 // rol maestro
  reg[1] = e ? 1 : 0;                         // error: emergencia
  reg[2] = Math.sin(t / 3) > 0 ? 1 : 0;       // pieza
  reg[5] = Math.floor(t / 20);                // piezas pasadas
  reg[6] = 0xec14;                            // A = (-20, 20) cm
  reg[7] = 0;                                 // B = zona I (0, 0)
  reg[8] = c && !e ? 1 : 0;                   // ciclo en marcha
  reg[10] = 20;
  reg[11] = 30;
  reg[16] = 200;                              // vuelta 20 s
  reg[19] = u(-300 + 200 * Math.cos(r(q1)) + 200 * Math.cos(r(q1 + q2)));
  reg[20] = u(-140 + 200 * Math.sin(r(q1)) + 200 * Math.sin(r(q1 + q2)));
  reg[21] = u(q1);
  reg[22] = u(q2);
  reg[23] = u(1.5);
  reg[24] = u(-300);                          // base x
  reg[25] = u(-140);                          // base y
  reg[35] = reg[35] || 50;                    // velocidad
  reg[36] = e ? 4 : c ? 2 : 1;                // estado
  reg[37] = c && !e ? 1 + (Math.floor(t) % 14) : 0;
  reg[38] = u(20 + 10 * Math.sin(t));
  reg[39] = u(45);
  reg[40] = 0x20 | (e ? 0x40 : 0);      // finales
  reg[41] = 150 + Math.round(30 * Math.sin(t));
  reg[42] = 0xffff;
  reg[43] = 1200;
  reg[44] = 3100;
  reg[45] = 0x0303;
  reg[58] = Math.round(t);                    // segundos
}

function createSimulator({ log = () => {} } = {}) {
  let logSim = 'STM32> ';
  const inicio = Date.now();
  const regs = [new Array(REGS).fill(0), new Array(REGS).fill(0)];

  const server = net.createServer((socket) => {
    const parser = new UnerParser();
    const send = (cmd, payload) => socket.write(encode(cmd, payload));
    log(`cliente conectado: ${socket.remoteAddress}:${socket.remotePort}`);

    socket.on('data', (chunk) => {
      for (const { cmd, payload } of parser.push(chunk)) {
        if (![CMD.GET_ROBOT, CMD.GET_LOG, CMD.GET_WIFI].includes(cmd)) log(`RX cmd=0x${cmd.toString(16)} [${toHex(payload)}]`);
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
        } else if (cmd === CMD.GET_LOG) {
          const t = Buffer.from(logSim, 'utf8');
          const desde = Math.min(payload.length === 4 ? payload.readUInt32LE(0) : 0, t.length);
          const parte = t.subarray(desde, desde + 200);
          const p = Buffer.alloc(4 + parte.length);
          p.writeUInt32LE(desde + parte.length, 0);
          parte.copy(p, 4);
          send(cmd, p);
        } else if (cmd === CMD.GET_WIFI) {
          send(cmd, Buffer.from(JSON.stringify({ ssid: 'simulador', ip_fija: '', ip: '127.0.0.1', conectado: 1, motivo: 0, ap: 'Red1', ap_ip: '192.168.4.1', puerto: 30000 })));
        } else if (cmd === CMD.GET_REDES) {
          send(cmd, Buffer.from('[{"ssid":"simulador","rssi":-40,"canal":1,"seg":3}]'));
        } else if (cmd === CMD.CONSOLA) {
          logSim += `\n[esp] ${payload.toString('latin1')}\n(simulador: no hay robot)\nSTM32> `;
          send(cmd, [1]);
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
