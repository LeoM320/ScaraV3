'use strict';

const test = require('node:test');
const assert = require('node:assert/strict');
const { encode, UnerParser, toHex } = require('../server/uner');
const { CMD, decodeRobot, escribirPayload } = require('../server/commands');
const { EspLink } = require('../server/esp-link');
const { createSimulator } = require('../server/simulator');

test('encode GET_ROBOT [1]', () => {
  assert.equal(toHex(encode(CMD.GET_ROBOT, [1])), '55 4e 45 52 03 3a 20 01 14');
});

test('escribirPayload: robot, registro y valor little endian', () => {
  assert.equal(toHex(escribirPayload(2, 40006, 1)), '02 46 9c 01 00');
  assert.equal(toHex(escribirPayload(1, 40007, -15)), '01 47 9c f1 ff');
});

test('parser reensambla tramas partidas y pegadas', () => {
  const stream = Buffer.concat([encode(CMD.GET_ROBOT, [1]), encode(CMD.GET_WIFI)]);
  const parser = new UnerParser();
  const frames = [];
  for (const byte of stream) frames.push(...parser.push(Buffer.from([byte])));
  assert.deepEqual(frames.map((f) => f.cmd), [CMD.GET_ROBOT, CMD.GET_WIFI]);
  assert.deepEqual([...frames[0].payload], [1]);
});

test('parser descarta basura y checksum inválido, y resincroniza', () => {
  const bad = encode(CMD.GET_WIFI);
  bad[bad.length - 1] ^= 0xff;
  const good = encode(CMD.GET_ROBOT, [2]);
  const frames = new UnerParser().push(Buffer.concat([Buffer.from([0x00, 0x55, 0x4e]), bad, good]));
  assert.equal(frames.length, 1);
  assert.equal(frames[0].cmd, CMD.GET_ROBOT);
});

test('decodeRobot: 64 registros crudos', () => {
  const p = Buffer.alloc(130);
  p[0] = 1; p[1] = 1;
  p.writeUInt16LE(3, 2 + 2 * 14);       // 40015 estado
  p.writeInt16LE(-802, 2 + 2 * 20);     // 40021 y
  const r = decodeRobot(p);
  assert.equal(r.online, true);
  assert.equal(r.reg.length, 64);
  assert.equal(r.reg[14], 3);
  assert.equal(r.reg[20], 0x10000 - 802);
  assert.throws(() => decodeRobot(Buffer.alloc(51)));
});

test('EspLink contra el simulador: GET_ROBOT, ESCRIBIR, CONSOLA y comando desconocido', async () => {
  const sim = createSimulator();
  await new Promise((resolve) => sim.server.listen(0, '127.0.0.1', resolve));
  const link = new EspLink({ host: '127.0.0.1', port: sim.server.address().port, timeoutMs: 500 });
  const connected = new Promise((resolve) => link.once('connected', resolve));
  link.start();
  try {
    await connected;
    assert.equal(decodeRobot(await link.request(CMD.GET_ROBOT, [1])).online, true);
    assert.equal(decodeRobot(await link.request(CMD.GET_ROBOT, [2])).online, false);
    assert.deepEqual([...(await link.request(CMD.ESCRIBIR, escribirPayload(1, 40014, 80)))], [1, 1]);
    assert.equal(decodeRobot(await link.request(CMD.GET_ROBOT, [1])).reg[13], 80);
    assert.deepEqual([...(await link.request(CMD.CONSOLA, Buffer.from('pos')))], [1]);
    await assert.rejects(link.request(0x7e), /rechaz/);
  } finally {
    link.stop();
    sim.server.close();
  }
});
