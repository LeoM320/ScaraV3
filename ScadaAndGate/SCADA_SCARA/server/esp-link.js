'use strict';

const net = require('node:net');
const { EventEmitter } = require('node:events');
const { encode, UnerParser, toHex } = require('./uner');
const { CMD } = require('./commands');

// Cliente TCP hacia el ESP32. Una sola petición en vuelo a la vez; la
// respuesta se empareja por CMD (el ESP32 responde con el mismo CMD, o con
// CMD.ERROR). Reconecta solo.
//
// Eventos: 'connected', 'disconnected', 'tx' / 'rx' ({ hex, cmd }).
class EspLink extends EventEmitter {
  constructor({ host, port, timeoutMs = 1000, retryMs = 2000 }) {
    super();
    this.host = host;
    this.port = port;
    this.timeoutMs = timeoutMs;
    this.retryMs = retryMs;
    this.socket = null;
    this.connected = false;
    this.stopped = false;
    this.queue = [];
    this.inflight = null;
    this.parser = new UnerParser();
  }

  start() {
    this.stopped = false;
    this._connect();
  }

  // Cambia la IP/puerto del ESP32 y reconecta.
  setTarget(host, port) {
    this.host = host;
    this.port = port;
    this.stop();
    const wasConnected = this.connected;
    this.connected = false;
    this._failAll(new Error('ESP32 desconectado'));
    if (wasConnected) this.emit('disconnected');
    this.start();
  }

  stop() {
    this.stopped = true;
    clearTimeout(this.retryTimer);
    if (this.socket) this.socket.destroy();
  }

  // Devuelve Promise<Buffer> con el payload de la respuesta.
  // `silent` evita emitir 'tx'/'rx' (para el sondeo periódico).
  // `timeoutMs` reemplaza al del enlace (los SET_* tardan hasta ~3 s en el gateway).
  request(cmd, payload = [], { silent = false, timeoutMs = this.timeoutMs } = {}) {
    return new Promise((resolve, reject) => {
      if (!this.connected) return reject(new Error('ESP32 desconectado'));
      this.queue.push({ cmd, frame: encode(cmd, payload), silent, timeoutMs, resolve, reject });
      this._pump();
    });
  }

  _connect() {
    if (this.socket) this.socket.destroy();
    const socket = net.connect({ host: this.host, port: this.port });
    this.socket = socket;
    this.parser = new UnerParser();
    socket.setNoDelay(true);
    socket.setKeepAlive(true, 3000); // si el ESP32 se reinicia, el socket viejo no queda colgado
    this.vencidos = 0;

    socket.on('connect', () => {
      this.connected = true;
      this.emit('connected');
    });
    socket.on('data', (chunk) => this._onData(chunk));
    socket.on('error', () => {}); // 'close' se encarga
    socket.on('close', () => {
      if (this.socket !== socket) return; // socket viejo (setTarget ya abrió otro)
      const wasConnected = this.connected;
      this.connected = false;
      this._failAll(new Error('ESP32 desconectado'));
      if (wasConnected) this.emit('disconnected');
      if (!this.stopped) this.retryTimer = setTimeout(() => this._connect(), this.retryMs);
    });
  }

  _pump() {
    if (this.inflight || !this.connected || this.queue.length === 0) return;
    const item = this.queue.shift();
    this.inflight = item;
    item.timer = setTimeout(() => {
      this._settle(item, new Error('timeout esperando al ESP32'));
      // Tres sin respuesta seguidas: la conexion esta muerta (ESP32 reiniciado); se reconecta.
      if (++this.vencidos >= 3 && this.socket) this.socket.destroy();
    }, item.timeoutMs);
    if (!item.silent) this.emit('tx', { cmd: item.cmd, hex: toHex(item.frame) });
    this.socket.write(item.frame);
  }

  _onData(chunk) {
    for (const frame of this.parser.push(chunk)) {
      const item = this.inflight;
      const matches = item && (frame.cmd === item.cmd || frame.cmd === CMD.ERROR);
      if (!item || !item.silent || !matches) {
        this.emit('rx', { cmd: frame.cmd, hex: toHex(frame.payload) });
      }
      if (!matches) continue;
      if (frame.cmd === CMD.ERROR) {
        const [origin, code] = frame.payload;
        this._settle(item, new Error(`ESP32 rechazó el comando 0x${origin?.toString(16)} (error ${code})`));
      } else {
        this._settle(item, null, frame.payload);
      }
    }
  }

  _settle(item, err, payload) {
    if (this.inflight !== item) return;
    clearTimeout(item.timer);
    if (!err) this.vencidos = 0;
    this.inflight = null;
    if (err) item.reject(err);
    else item.resolve(payload);
    this._pump();
  }

  _failAll(err) {
    if (this.inflight) {
      clearTimeout(this.inflight.timer);
      this.inflight.reject(err);
      this.inflight = null;
    }
    for (const item of this.queue.splice(0)) item.reject(err);
  }
}

module.exports = { EspLink };
