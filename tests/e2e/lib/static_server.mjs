import fs from 'node:fs';
import http from 'node:http';
import path from 'node:path';

const MIME_TYPES = {
  '.html': 'text/html; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.js': 'application/javascript; charset=utf-8',
  '.mjs': 'application/javascript; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.svg': 'image/svg+xml',
  '.png': 'image/png',
  '.ico': 'image/x-icon',
  '.txt': 'text/plain; charset=utf-8',
};

function sendJson(res, statusCode, payload) {
  const body = JSON.stringify(payload);
  res.writeHead(statusCode, {
    'Content-Type': 'application/json; charset=utf-8',
    'Cache-Control': 'no-store',
    Connection: 'close',
  });
  res.end(body);
}

export async function readJsonBody(req) {
  const chunks = [];
  for await (const chunk of req) {
    chunks.push(chunk);
  }
  const raw = Buffer.concat(chunks).toString('utf8');
  if (!raw.trim()) {
    return { ok: true, raw, value: {} };
  }
  try {
    return { ok: true, raw, value: JSON.parse(raw) };
  } catch (err) {
    return { ok: false, raw, error: err };
  }
}

export class ContractApiState {
  constructor() {
    this.requests = [];
    this.status = {
      state: 'idle',
      mode: 'none',
      targets: [],
      currentTargetIndex: 0,
      currentTarget: 0,
      markersCrossed: 0,
      returnMarkersRemaining: 0,
      tripTimeMs: 0,
      lastTripTimeMs: 0,
      sensors: {
        irLeftBlack: false,
        irRightBlack: false,
        distanceCm: 120.0,
        trayReleased: false,
      },
      timers: {
        blockedMs: 0,
        pickupRemainingMs: 0,
        lineLossMs: 0,
      },
      blockedBeepCount: 0,
      failsafeReason: '',
    };
  }

  getSnapshot() {
    return structuredClone(this.status);
  }

  setState(patch) {
    if (patch.sensors) {
      this.status.sensors = { ...this.status.sensors, ...patch.sensors };
    }
    if (patch.timers) {
      this.status.timers = { ...this.status.timers, ...patch.timers };
    }
    const rest = { ...patch };
    delete rest.sensors;
    delete rest.timers;
    Object.assign(this.status, rest);
  }

  reset() {
    this.status.state = 'idle';
    this.status.mode = 'none';
    this.status.targets = [];
    this.status.currentTargetIndex = 0;
    this.status.currentTarget = 0;
    this.status.markersCrossed = 0;
    this.status.returnMarkersRemaining = 0;
    this.status.tripTimeMs = 0;
    this.status.timers = {
      blockedMs: 0,
      pickupRemainingMs: 0,
      lineLossMs: 0,
    };
    this.status.blockedBeepCount = 0;
    this.status.failsafeReason = '';
    return this.getSnapshot();
  }
}

export function createContractApiHandler(state = new ContractApiState()) {
  const handler = async (req, res, parsedUrl) => {
    const pathname = parsedUrl.pathname;
    const method = req.method || 'GET';

    if (pathname === '/api/status' && method === 'GET') {
      const snap = state.getSnapshot();
      state.requests.push({ method, path: pathname, status: 200 });
      sendJson(res, 200, snap);
      return;
    }

    if (pathname === '/api/order' && method === 'POST') {
      const parsed = await readJsonBody(req);
      if (!parsed.ok || typeof parsed.value !== 'object' || parsed.value === null) {
        state.requests.push({ method, path: pathname, raw: parsed.raw, status: 400 });
        sendJson(res, 400, { error: 'Malformed JSON body' });
        return;
      }

      if (state.status.state !== 'idle') {
        state.requests.push({ method, path: pathname, body: parsed.value, status: 409 });
        sendJson(res, 409, { error: 'Robot is busy' });
        return;
      }

      const { mode, tables } = parsed.value;
      if (!Array.isArray(tables)) {
        state.requests.push({ method, path: pathname, body: parsed.value, status: 400 });
        sendJson(res, 400, { error: 'tables must be an array' });
        return;
      }

      const validTable = (t) => Number.isInteger(t) && t >= 1 && t <= 3;

      if (mode === 'single') {
        if (tables.length !== 1 || !validTable(tables[0])) {
          state.requests.push({ method, path: pathname, body: parsed.value, status: 400 });
          sendJson(res, 400, { error: 'single order requires 1 table in [1,2,3]' });
          return;
        }
        state.setState({
          state: 'delivering',
          mode: 'single',
          targets: [tables[0]],
          currentTargetIndex: 0,
          currentTarget: tables[0],
          markersCrossed: 0,
          returnMarkersRemaining: 0,
          tripTimeMs: 0,
          blockedBeepCount: 0,
          failsafeReason: '',
        });
        state.requests.push({ method, path: pathname, body: parsed.value, status: 200 });
        sendJson(res, 200, state.getSnapshot());
        return;
      }

      if (mode === 'two') {
        if (
          tables.length !== 2 ||
          !validTable(tables[0]) ||
          !validTable(tables[1]) ||
          tables[0] === tables[1]
        ) {
          state.requests.push({ method, path: pathname, body: parsed.value, status: 400 });
          sendJson(res, 400, { error: 'two order requires 2 distinct tables in [1,2,3]' });
          return;
        }
        const sorted = [...tables].sort((a, b) => a - b);
        state.setState({
          state: 'delivering',
          mode: 'two',
          targets: sorted,
          currentTargetIndex: 0,
          currentTarget: sorted[0],
          markersCrossed: 0,
          returnMarkersRemaining: 0,
          tripTimeMs: 0,
          blockedBeepCount: 0,
          failsafeReason: '',
        });
        state.requests.push({ method, path: pathname, body: parsed.value, status: 200 });
        sendJson(res, 200, state.getSnapshot());
        return;
      }

      state.requests.push({ method, path: pathname, body: parsed.value, status: 400 });
      sendJson(res, 400, { error: 'Invalid mode (expected single or two)' });
      return;
    }

    if (pathname === '/api/reset' && method === 'POST') {
      const parsed = await readJsonBody(req);
      const snap = state.reset();
      state.requests.push({ method, path: pathname, body: parsed.value, status: 200 });
      sendJson(res, 200, snap);
      return;
    }

    state.requests.push({ method, path: pathname, status: 404 });
    sendJson(res, 404, { error: 'Not Found', path: pathname });
  };

  handler.state = state;
  return handler;
}

export async function startStaticServer(options = {}) {
  const {
    repoRoot,
    routes = {
      '/phone': path.join(repoRoot, 'web', 'phone'),
      '/simulator': path.join(repoRoot, 'web', 'simulator'),
    },
    apiHandler = null,
  } = options;

  const sortedPrefixes = Object.keys(routes).sort((a, b) => b.length - a.length);
  const sockets = new Set();

  const server = http.createServer(async (req, res) => {
    try {
      const parsedUrl = new URL(req.url || '/', 'http://127.0.0.1');
      const pathname = decodeURIComponent(parsedUrl.pathname);

      if (pathname.startsWith('/api/')) {
        if (typeof apiHandler === 'function') {
          await apiHandler(req, res, parsedUrl);
        } else {
          sendJson(res, 404, { error: 'API handler not mounted', path: pathname });
        }
        return;
      }

      let matchedPrefix = null;
      for (const prefix of sortedPrefixes) {
        if (prefix === '/') {
          matchedPrefix = '/';
          break;
        }
        if (pathname === prefix || pathname.startsWith(`${prefix}/`)) {
          matchedPrefix = prefix;
          break;
        }
      }

      if (!matchedPrefix) {
        sendJson(res, 404, { error: 'Not Found', path: pathname });
        return;
      }

      const mountRoot = path.resolve(routes[matchedPrefix]);
      if (!fs.existsSync(mountRoot)) {
        sendJson(res, 404, {
          error: 'Mount directory does not exist',
          path: pathname,
          mountRoot,
        });
        return;
      }

      let relPath =
        matchedPrefix === '/'
          ? pathname.slice(1)
          : pathname.slice(matchedPrefix.length).replace(/^\/+/, '');
      if (!relPath) relPath = 'index.html';

      const candidate = path.resolve(mountRoot, relPath);
      if (candidate !== mountRoot && !candidate.startsWith(mountRoot + path.sep)) {
        sendJson(res, 403, { error: 'Forbidden', path: pathname });
        return;
      }

      let targetFile = candidate;
      if (fs.existsSync(targetFile) && fs.statSync(targetFile).isDirectory()) {
        targetFile = path.join(targetFile, 'index.html');
      }

      if (!fs.existsSync(targetFile) || !fs.statSync(targetFile).isFile()) {
        sendJson(res, 404, { error: 'Not Found', path: pathname });
        return;
      }

      const ext = path.extname(targetFile).toLowerCase();
      const mime = MIME_TYPES[ext] || 'application/octet-stream';
      const content = fs.readFileSync(targetFile);
      res.writeHead(200, {
        'Content-Type': mime,
        'Content-Length': content.length,
        'Cache-Control': 'no-store',
        Connection: 'close',
      });
      res.end(content);
    } catch (err) {
      if (!res.headersSent) {
        sendJson(res, 500, { error: err?.message || 'Internal Server Error' });
      } else {
        res.end();
      }
    }
  });

  server.on('connection', (socket) => {
    sockets.add(socket);
    socket.once('close', () => sockets.delete(socket));
  });

  await new Promise((resolve, reject) => {
    server.once('error', reject);
    server.listen(0, '127.0.0.1', resolve);
  });

  const addr = server.address();
  const port = typeof addr === 'object' && addr ? addr.port : 0;
  const baseUrl = `http://127.0.0.1:${port}`;

  return {
    server,
    port,
    baseUrl,
    phoneUrl: `${baseUrl}/phone/`,
    simulatorUrl: `${baseUrl}/simulator/`,
    async close() {
      for (const sock of sockets) {
        try {
          sock.destroy();
        } catch {
          // ignore
        }
      }
      sockets.clear();
      if (typeof server.closeAllConnections === 'function') {
        server.closeAllConnections();
      }
      await new Promise((resolve) => server.close(() => resolve()));
    },
  };
}
