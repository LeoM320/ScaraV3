'use strict';

// Servidor del SCADA. Sirve al navegador la MISMA página que el ESP32
// (GATEWAY_ESP32/main/index.html) con la MISMA API REST. La diferencia es que acá cada ruta
// se resuelve hablando UNER por TCP con el gateway. La página queda en modo SCADA fijo (solo
// visualización): se le saca la clase m-hmi del <body> y /api/estado responde "fuente":"scada".
//
// Cada POLL_MS lee GET_ROBOT de los dos robots; /api/estado responde esa última lectura.

const http = require('node:http');
const fs = require('node:fs');
const path = require('node:path');
const { EspLink } = require('./esp-link');
const { CMD, decodeRobot } = require('./commands');

/* ============================================================== CONFIGURACIÓN */

// IP y puerto del ESP32: se cambian desde el botón "ESP32" de la página y quedan en
// esp.json. ESP_HOST / ESP_PORT tienen prioridad sobre el archivo.
const ESP_FILE = path.join(__dirname, '..', 'esp.json');
const VISTA_FILE = path.join(__dirname, '..', 'vista.json');	// copia de la vista del ESP32 (/api/vista)
let guardado = {};
try {
  guardado = JSON.parse(fs.readFileSync(ESP_FILE, 'utf8'));
} catch {
  // sin archivo: valores por defecto
}

const config = {
  httpPort: Number(process.env.HTTP_PORT || 3000),
  espHost: process.env.ESP_HOST || guardado.host || '192.168.123.43',
  espPort: Number(process.env.ESP_PORT || guardado.port || 30000),
  pollMs: Number(process.env.POLL_MS || 300),
};

// La página es la del ESP: se lee en cada pedido, así siempre es la misma que está grabada.
const PAGINA = path.join(__dirname, '..', '..', 'GATEWAY_ESP32', 'main', 'index.html');

// Lo único que se agrega: un botón para elegir la IP del ESP32.
const EXTRA = `
<script>
(function(){
  var b=document.createElement('button');b.textContent='ESP32: …';
  document.getElementById('con').insertAdjacentElement('afterend',b);
  function ver(){fetch('/api/esp').then(function(r){return r.json()}).then(function(e){
    b.textContent='ESP32: '+e.host+':'+e.port+(e.connected?'':' (sin conexión)');b.className=e.connected?'':'err'}).catch(function(){})}
  b.onclick=function(){
    var v=prompt('IP del ESP32 y puerto TCP:',b.textContent.replace(/^ESP32: /,'').replace(/ \\(.*\\)$/,''));
    if(!v)return;
    var p=v.trim().split(':');
    fetch('/api/esp',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({host:p[0],port:Number(p[1]||30000)})})
      .then(function(r){return r.json()}).then(function(r){if(r.error)alert(r.error);ver()});
  };
  ver();setInterval(ver,2000);
})();
</script>
`;

/* ==================================================================== LECTURA */

const link = new EspLink({ host: config.espHost, port: config.espPort });
const planta = { robots: [null, null], hora: 0 }; // última lectura

link.on('connected', () => console.log(`Conectado al ESP32 ${config.espHost}:${config.espPort}`));
link.on('disconnected', () => console.log('ESP32 desconectado, reintentando...'));

let leyendo = false;
setInterval(async () => {
  if (!link.connected || leyendo) return;
  leyendo = true;
  try {
    for (const n of [1, 2]) {
      planta.robots[n - 1] = decodeRobot(await link.request(CMD.GET_ROBOT, [n], { silent: true }));
    }
    planta.hora = Date.now();
  } catch {
    // timeout o desconexión: /api/estado lo informa al quedar vieja la lectura
  } finally {
    leyendo = false;
  }
}, config.pollMs);

/* ================================================================ AUXILIARES */

function leerCuerpo(req) {
  return new Promise((resolve, reject) => {
    let body = '';
    req.on('data', (c) => {
      body += c;
      if (body.length > 4096) {
        reject(new Error('cuerpo demasiado grande'));
        req.destroy();
      }
    });
    req.on('end', () => resolve(body));
  });
}

function enviar(res, status, cuerpo, tipo = 'application/json', extra = {}) {
  res.writeHead(status, { 'Content-Type': `${tipo}; charset=utf-8`, 'Cache-Control': 'no-store', ...extra });
  res.end(typeof cuerpo === 'string' ? cuerpo : JSON.stringify(cuerpo));
}

const texto = (res, status, t) => enviar(res, status, t, 'text/plain');

/* ======================================================================= API */

async function api(req, res, url) {
  const ruta = url.pathname;
  const metodo = req.method;

  // El SCADA es solo visualizacion: no escribe registros, ni la WiFi, ni la vista del ESP32.
  // Lo unico que se cambia desde aca es a que ESP32 conectarse (/api/esp).
  if (metodo !== 'GET' && ruta !== '/api/esp') {
    return texto(res, 403, 'el SCADA es solo visualizacion: los cambios se hacen desde la HMI (ESP32)');
  }

  if (ruta === '/api/estado' && metodo === 'GET') {
    if (!link.connected || Date.now() - planta.hora > 3000) return texto(res, 503, 'sin datos del ESP32');
    return enviar(res, 200, { fuente: 'scada', r: planta.robots.map((r) => ({ online: r.online ? 1 : 0, n: r.n || 24, reg: r.reg })) });
  }

  if (ruta === '/api/wifi' && metodo === 'GET') {
    return enviar(res, 200, (await link.request(CMD.GET_WIFI, [], { silent: true })).toString('utf8'));
  }

  if (ruta === '/api/wifi/redes' && metodo === 'GET') {
    return enviar(res, 200, (await link.request(CMD.GET_REDES, [], { timeoutMs: 10000 })).toString('utf8'));
  }

  // Vista de los gemelos digitales (bases, area y puntos A/B grabados): la unica es la del ESP32
  // (su NVS, por HTTP en el puerto 80), asi el SCADA dibuja lo mismo que la HMI. vista.json
  // queda como copia de la ultima leida, para cuando el ESP32 no responde. Solo se lee: se cambia en la HMI.
  if (ruta === '/api/vista' && metodo === 'GET') {
    try {
      const r = await fetch(`http://${config.espHost}/api/vista`, { signal: AbortSignal.timeout(2000) });
      if (!r.ok) throw new Error();
      const v = await r.text();
      JSON.parse(v);
      try {
        if (fs.readFileSync(VISTA_FILE, 'utf8') !== v) fs.writeFileSync(VISTA_FILE, v);
      } catch {
        fs.writeFileSync(VISTA_FILE, v);
      }
      return enviar(res, 200, v);
    } catch {
      try {
        return enviar(res, 200, fs.readFileSync(VISTA_FILE, 'utf8'));
      } catch {
        return enviar(res, 200, '{}');
      }
    }
  }
  // Propio del SCADA: a qué ESP32 conectarse.
  if (ruta === '/api/esp' && metodo === 'GET') {
    return enviar(res, 200, { host: config.espHost, port: config.espPort, connected: link.connected });
  }
  if (ruta === '/api/esp' && metodo === 'POST') {
    let body;
    try {
      body = JSON.parse(await leerCuerpo(req));
    } catch {
      return enviar(res, 400, { error: 'JSON inválido' });
    }
    const host = String(body.host || '').trim();
    const port = Number(body.port);
    if (!/^[A-Za-z0-9.-]{1,64}$/.test(host)) return enviar(res, 400, { error: 'IP o nombre inválido' });
    if (!Number.isInteger(port) || port < 1 || port > 65535) return enviar(res, 400, { error: 'el puerto va de 1 a 65535' });
    fs.writeFileSync(ESP_FILE, JSON.stringify({ host, port }, null, 2));
    config.espHost = host;
    config.espPort = port;
    planta.hora = 0;
    link.setTarget(host, port);
    console.log(`ESP32 ahora en ${host}:${port}`);
    return enviar(res, 200, { host, port });
  }

  return texto(res, 404, 'no encontrado');
}

/* ==================================================================== SERVIDOR */

function pagina(res) {
  fs.readFile(PAGINA, 'utf8', (err, html) => {
    if (err) return texto(res, 500, `No se encontró la página del ESP32 en ${PAGINA}`);
    // La misma pagina del ESP, pero en modo SCADA fijo: sin la clase m-hmi no hay controles.
    html = html.replace('<body class="m-hmi">', '<body>');
    return enviar(res, 200, html.replace('</body>', `${EXTRA}</body>`), 'text/html');
  });
}

const server = http.createServer((req, res) => {
  const url = new URL(req.url, 'http://localhost');
  if (url.pathname.startsWith('/api/')) {
    api(req, res, url).catch((err) => {
      if (!res.headersSent) texto(res, link.connected ? 502 : 503, err.message);
    });
  } else if (req.method === 'GET' && (url.pathname === '/' || url.pathname === '/index.html')) {
    pagina(res);
  } else {
    texto(res, 404, 'no encontrado');
  }
});

server.listen(config.httpPort, () => {
  console.log(`SCADA en http://localhost:${config.httpPort}`);
  console.log(`ESP32 en ${config.espHost}:${config.espPort} (se cambia desde la página)`);
  link.start();
});
