'use strict';

// Protocolo UNER (reference/Protocolo de Comunicación - UNER.pdf)
//
//   "UNER" | LENGTH | ':' | CMD | PAYLOAD (N bytes) | CHECKSUM
//    4 B      1 B     1 B   1 B     N B               1 B
//
// LENGTH   = 1 (CMD) + N (payload) + 1 (checksum)
// CHECKSUM = XOR de todos los bytes anteriores, header incluido.
// Multibyte en little endian.

const HEADER = Buffer.from('UNER', 'ascii');
const TOKEN = 0x3a; // ':'
const FIXED_BYTES = HEADER.length + 1 + 1; // header + length + token
const MAX_PAYLOAD = 0xff - 2;

function checksum(buf) {
  let x = 0;
  for (const b of buf) x ^= b;
  return x;
}

function encode(cmd, payload = []) {
  const data = Buffer.from(payload);
  if (data.length > MAX_PAYLOAD) {
    throw new RangeError(`payload de ${data.length} bytes; máximo ${MAX_PAYLOAD}`);
  }
  const length = 1 + data.length + 1;
  const frame = Buffer.alloc(FIXED_BYTES + length);
  HEADER.copy(frame, 0);
  frame[4] = length;
  frame[5] = TOKEN;
  frame[6] = cmd;
  data.copy(frame, 7);
  frame[frame.length - 1] = checksum(frame.subarray(0, frame.length - 1));
  return frame;
}

// Reensambla tramas desde un stream TCP. Resincroniza buscando "UNER" si
// llegan bytes basura o una trama con checksum inválido.
class UnerParser {
  constructor() {
    this.buf = Buffer.alloc(0);
  }

  push(chunk) {
    this.buf = Buffer.concat([this.buf, chunk]);
    const frames = [];
    for (;;) {
      const start = this.buf.indexOf(HEADER);
      if (start < 0) {
        // Puede haber un "UNE" a medias al final.
        this.buf = this.buf.subarray(Math.max(0, this.buf.length - (HEADER.length - 1)));
        break;
      }
      if (start > 0) this.buf = this.buf.subarray(start);
      if (this.buf.length < FIXED_BYTES) break;

      const length = this.buf[4];
      if (this.buf[5] !== TOKEN || length < 2) {
        this.buf = this.buf.subarray(1);
        continue;
      }
      const total = FIXED_BYTES + length;
      if (this.buf.length < total) break;

      const frame = this.buf.subarray(0, total);
      if (checksum(frame.subarray(0, total - 1)) !== frame[total - 1]) {
        this.buf = this.buf.subarray(1);
        continue;
      }
      frames.push({ cmd: frame[6], payload: Buffer.from(frame.subarray(7, total - 1)) });
      this.buf = this.buf.subarray(total);
    }
    return frames;
  }
}

function toHex(buf) {
  return [...buf].map((b) => b.toString(16).padStart(2, '0')).join(' ');
}

module.exports = { HEADER, TOKEN, encode, checksum, UnerParser, toHex };
