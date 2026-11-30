// Servidor de prueba (solo para la PC): sirve index.html y simula /api/*.
// Uso: node mock-server.js   →   http://localhost:8080
const http = require('http');
const fs = require('fs');
const path = require('path');

let ciclo = 1, vel = 50, piezas = 0, ultimoT = Date.now();

function robot(i, t) {
  const k = i ? -1 : 1;
  const q1 = 90 + 40 * Math.sin(t / 2 + i);
  const q2 = k * (50 + 30 * Math.sin(t / 3 + i));
  const r = (a) => (a * Math.PI) / 180;
  const bx = i ? 300 : -300, by = -140;
  const x = bx + 200 * Math.cos(r(q1)) + 200 * Math.cos(r(q1 + q2));
  const y = by + 200 * Math.sin(r(q1)) + 200 * Math.sin(r(q1 + q2));
  const pieza = Math.sin(t / 2 + i) > 0 ? 1 : 0;
  return { online: 1, error: 0, pieza, zona: Math.abs(x) < 40 && Math.abs(y) < 40 ? 1 : 0,
           largo: pieza ? 120 : 0, x, y, q1, q2 };
}

http.createServer((req, res) => {
  const url = req.url.split('?')[0];
  if (url === '/' || url === '/index.html') {
    res.writeHead(200, { 'Content-Type': 'text/html; charset=utf-8' });
    return res.end(fs.readFileSync(path.join(__dirname, 'index.html')));
  }
  if (url === '/api/estado') {
    const t = Date.now() / 1000;
    if (ciclo === 1 && Date.now() - ultimoT > 4000) { piezas++; ultimoT = Date.now(); }
    res.writeHead(200, { 'Content-Type': 'application/json' });
    return res.end(JSON.stringify({
      ciclo, zona_i: 0, piezas, cat: [piezas, 0, 0], ciclo_ms: 4000, vel,
      r: ciclo === 1 ? [robot(0, t), robot(1, t)] : [robot(0, 0), robot(1, 0)],
    }));
  }
  if (req.method === 'POST' && url === '/api/velocidad') {
    res.writeHead(501); return res.end(); // simula "no implementado"
  }
  if (req.method === 'POST' && (url === '/api/ciclo' || url === '/api/emergencia')) {
    const v = Number(new URL(req.url, 'http://x').searchParams.get('v'));
    ciclo = url === '/api/ciclo' ? v : v ? 2 : 0;
    res.writeHead(200); return res.end();
  }
  res.writeHead(404); res.end();
}).listen(8080, () => console.log('HMI de prueba en http://localhost:8080'));
