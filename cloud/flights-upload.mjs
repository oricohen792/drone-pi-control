// drone-pi black-box upload: the drone's Raspberry Pi posts a finished flight here and it shows up
// in the flights player (robot.16-76-185-174.sslip.io/flights.html). Node 24, no dependencies.
// Listens on 127.0.0.1:3410 behind Caddy.
//
//   POST /api/flights/upload?id=gal-YYYYMMDD-HHMMSS   body: tar.gz of a folder named <id>/ holding raw.tlog
//        header X-Flight-Key: <key>                     (+ params.json, pi.log)  -> {ok, id, flights}
//
// The Pi sends only what it recorded. Everything else (charts, events, summary, route) is made HERE from
// raw.tlog by flightlog.py, so a better converter needs no update on the drone:
//   node flights-upload.mjs --reconvert      rebuilds every stored session from its raw.tlog
//   GET  /api/flights/health                           -> {ok}
//
// The folder lands in FLIGHTS_DIR/<id>/ and index.json is rebuilt (same rules as
// robot-car/tools/flightlog/common.py build_index, including views.json).
import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import os from 'node:os';
import zlib from 'node:zlib';
import { execFileSync } from 'node:child_process';

const PORT = +(process.env.PORT || 3410);
const DIR = process.env.FLIGHTS_DIR || '/var/lib/robot-flights';
const KEY = process.env.FLIGHT_KEY || 'drone-pi-upload';
const MAX = 300 * 1024 * 1024;
const REQ_DIR = process.env.REQ_DIR || '/var/lib/drone-pi-requests';
const ID_RE = /^gal-[0-9]{8}-[0-9]{6}(-ground)?$/;   // only drone-pi flights and ground checks; never overwrites the dataset flights

// the converter: the same flightlog.py as in the repo (dronepi/flightlog.py), run with a Python that has pymavlink
const PY = process.env.CONVERT_PY || '/opt/drone-pi-sim/venv/bin/python';
const SCRIPT = process.env.CONVERT_SCRIPT || path.join(path.dirname(new URL(import.meta.url).pathname), 'flightlog.py');
const KEEP = ['params.json', 'pi.log'];     // files the Pi sent that are kept as they are

// raw.tlog (+ the Pi's extra files in `from`) -> a finished flight folder; returns its path
function convertRaw(work, id, raw, from) {
  const tl = path.join(work, id.slice(4) + '.tlog');          // the converter names the flight after the file
  fs.copyFileSync(raw, tl);
  const out = path.join(work, 'out', id);
  fs.mkdirSync(path.dirname(out), { recursive: true });
  try { execFileSync(PY, [SCRIPT, tl, '--out', out], { timeout: 180000, stdio: ['ignore', 'pipe', 'pipe'] }); }
  catch (e) { const msg = String(e.stderr || e.message).trim().split('\n').pop(); const err = new Error(msg); err.skip = /empty log/.test(msg); throw err; }
  for (const k of KEEP) if (fs.existsSync(path.join(from, k))) fs.copyFileSync(path.join(from, k), path.join(out, k));
  return out;
}

function buildIndex(write = true) {
  const metas = [];
  for (const d of fs.readdirSync(DIR).sort()) {
    const f = path.join(DIR, d, 'meta.json');
    if (!fs.existsSync(f)) continue;
    try {
      const m = JSON.parse(fs.readFileSync(f, 'utf8'));
      const pick = {};
      for (const k of ['id', 'title', 'source', 'vehicle', 'date', 'duration_s', 'video', 'summary', 'sensors_short', 'control', 'kind', 'pi_cmds', 'max_alt', 'modes']) pick[k] = m[k] ?? null;
      metas.push(pick);
    } catch { /* skip a broken folder */ }
  }
  let out = metas;
  const vp = path.join(DIR, 'views.json');
  if (fs.existsSync(vp)) {
    const v = JSON.parse(fs.readFileSync(vp, 'utf8'));
    const base = Object.fromEntries(metas.map(m => [m.id, m]));
    out = metas.filter(m => !(v.hide || []).includes(m.id))
      .concat((v.views || []).filter(e => base[e.base]).map(e => ({ ...base[e.base], ...e })));
    if (v.order) out.sort((a, b) => (v.order.includes(a.id) ? v.order.indexOf(a.id) : 99) - (v.order.includes(b.id) ? v.order.indexOf(b.id) : 99));
  }
  if (!write) return out;
  const tmp = path.join(DIR, '.index.json.tmp');
  fs.writeFileSync(tmp, JSON.stringify({ flights: out }, null, 1));
  fs.renameSync(tmp, path.join(DIR, 'index.json'));
  return out.length;
}

// check mode: FLIGHTS_DIR=... node flights-upload.mjs --print-index  (prints what index.json would be, writes nothing)
if (process.argv.includes('--print-index')) {
  console.log(JSON.stringify({ flights: buildIndex(false) }, null, 1));
  process.exit(0);
}

// rebuild every stored session from its raw.tlog with the current converter
if (process.argv.includes('--reconvert')) {
  let ok = 0, bad = 0;
  for (const id of fs.readdirSync(DIR).sort()) {
    const dst = path.join(DIR, id), raw = path.join(dst, 'raw.tlog');
    if (!ID_RE.test(id) || !fs.existsSync(raw)) continue;
    const work = fs.mkdtempSync(path.join(os.tmpdir(), 'reconv-'));
    try {
      const out = convertRaw(work, id, raw, dst);
      for (const f of fs.readdirSync(out)) fs.copyFileSync(path.join(out, f), path.join(dst, f));
      ok++;
    } catch (e) { bad++; console.error('reconvert failed', id, e.message); }
    finally { fs.rmSync(work, { recursive: true, force: true }); }
  }
  execFileSync('chmod', ['-R', 'a+rX', DIR]);
  console.log('reconverted', ok, 'failed', bad, 'index', buildIndex());
  process.exit(0);
}

function json(res, code, obj) { res.writeHead(code, { 'Content-Type': 'application/json' }); res.end(JSON.stringify(obj)); }

// Latest commit of the phone-remote repo, read from git's own HTTP endpoint (the GitHub API allows only
// 60 calls an hour per address, and a page that polls every minute uses them up). Cached for a minute.
const REPO_REFS = 'https://github.com/oricohen792/drone-pi-control/info/refs?service=git-upload-pack';
let latestCache = { t: 0, sha: null };
async function latestNow() {
  if (Date.now() - latestCache.t < 60000) return latestCache.sha;
  latestCache.t = Date.now();
  try {
    const r = await fetch(REPO_REFS, { signal: AbortSignal.timeout(5000) });
    const m = /([0-9a-f]{40}) refs\/heads\/main/.exec(await r.text());
    if (m) latestCache.sha = m[1].slice(0, 7);
  } catch {}
  return latestCache.sha;
}

http.createServer((req, res) => {
  const u = new URL(req.url, 'http://x');
  if (u.pathname === '/api/flights/health') return json(res, 200, { ok: true });
  // phone requests log: the Pi posts new lines (NDJSON) whenever it has internet; GET shows the last ones
  if (u.pathname === '/api/flights/requests') {
    const pi = (u.searchParams.get('pi') || 'gal').replace(/[^a-z0-9-]/g, '').slice(0, 20) || 'gal';
    const f = path.join(REQ_DIR, pi + '.jsonl');
    if (req.method === 'GET') {
      const lines = fs.existsSync(f) ? fs.readFileSync(f, 'utf8').trim().split('\n').filter(Boolean) : [];
      const n = Math.min(+(u.searchParams.get('n') || 200), 2000);
      return json(res, 200, { pi, count: lines.length, requests: lines.slice(-n).map(l => { try { return JSON.parse(l); } catch { return null; } }).filter(Boolean) });
    }
    if (req.method !== 'POST') return json(res, 405, { ok: false });
    if (req.headers['x-flight-key'] !== KEY) return json(res, 403, { ok: false, error: 'key' });
    const parts = []; let n = 0;
    req.on('data', c => { n += c.length; if (n <= 2e6) parts.push(c); });
    req.on('end', () => {
      if (n > 2e6) return json(res, 413, { ok: false });
      const good = Buffer.concat(parts).toString('utf8').split('\n').filter(l => { try { JSON.parse(l); return true; } catch { return false; } });
      fs.mkdirSync(REQ_DIR, { recursive: true });
      if (good.length) fs.appendFileSync(f, good.join('\n') + '\n');
      json(res, 200, { ok: true, added: good.length });
    });
    return;
  }
  // Pi status: the Pi posts its software version (and a few live facts) every minute when it has internet;
  // GET is public (CORS) so the server pages can show which version is on Gal's drone
  if (u.pathname === '/api/flights/status') {
    const pi = (u.searchParams.get('pi') || 'gal').replace(/[^a-z0-9-]/g, '').slice(0, 20) || 'gal';
    const f = path.join(REQ_DIR, pi + '.status.json');
    if (req.method === 'GET') {
      res.setHeader('Access-Control-Allow-Origin', '*');
      if (!fs.existsSync(f)) return latestNow().then(l => json(res, 200, { pi, seen: null, latest_now: l }));
      let st; try { st = JSON.parse(fs.readFileSync(f, 'utf8')); } catch { return json(res, 200, { pi, seen: null }); }
      // "latest" in the file is what the Pi saw when it last reported; latest_now is GitHub right now
      return latestNow().then(l => json(res, 200, { ...st, latest_now: l }));
    }
    if (req.method !== 'POST') return json(res, 405, { ok: false });
    if (req.headers['x-flight-key'] !== KEY) return json(res, 403, { ok: false, error: 'key' });
    const parts = []; let n = 0;
    req.on('data', c => { n += c.length; if (n <= 2e4) parts.push(c); });
    req.on('end', () => {
      let body; try { body = JSON.parse(Buffer.concat(parts).toString('utf8')); } catch { return json(res, 400, { ok: false }); }
      fs.mkdirSync(REQ_DIR, { recursive: true });
      fs.writeFileSync(f, JSON.stringify({ ...body, pi, seen: Date.now() / 1000 }));
      json(res, 200, { ok: true });
    });
    return;
  }
  // the flight controller's own full log (dataflash .bin), downloaded by the Pi after a flight: stored as it is
  // next to the session it belongs to, as <session>/fc-log-<n>.bin
  if (u.pathname === '/api/flights/fclog' && req.method === 'POST') {
    if (req.headers['x-flight-key'] !== KEY) return json(res, 403, { ok: false, error: 'key' });
    const id = u.searchParams.get('id') || '', num = u.searchParams.get('log') || '';
    if (!ID_RE.test(id) || !/^[0-9]{1,5}$/.test(num)) return json(res, 400, { ok: false, error: 'bad id' });
    const parts = []; let n = 0, tooBig = false;
    req.on('data', c => { n += c.length; if (n > MAX) tooBig = true; else parts.push(c); });
    req.on('end', () => {
      if (tooBig) return json(res, 413, { ok: false, error: 'too big' });
      try {
        const bin = zlib.gunzipSync(Buffer.concat(parts));
        if (bin.length < 3 || bin[0] !== 0xA3 || bin[1] !== 0x95) throw new Error('not a dataflash log');
        const dst = path.join(DIR, id);
        fs.mkdirSync(dst, { recursive: true });
        fs.writeFileSync(path.join(dst, 'fc-log-' + num + '.bin'), bin);
        execFileSync('chmod', ['-R', 'a+rX', dst]);
        console.log(new Date().toISOString(), 'stored FC log', id, num, bin.length, 'bytes');
        json(res, 200, { ok: true, id, log: +num, bytes: bin.length });
      } catch (e) { console.error('fclog failed', id, e.message); json(res, 400, { ok: false, error: e.message }); }
    });
    return;
  }
  // which FC logs a session has (the folder listing is not public)
  if (u.pathname === '/api/flights/fclogs' && req.method === 'GET') {
    res.setHeader('Access-Control-Allow-Origin', '*');
    const id = u.searchParams.get('id') || '';
    if (!ID_RE.test(id)) return json(res, 400, { ok: false });
    const dst = path.join(DIR, id);
    const files = fs.existsSync(dst) ? fs.readdirSync(dst).filter(f => /^fc-log-\d+\.bin$/.test(f)).map(f => ({ file: f, bytes: fs.statSync(path.join(dst, f)).size })) : [];
    return json(res, 200, { id, files });
  }
  if (u.pathname !== '/api/flights/upload' || req.method !== 'POST') return json(res, 404, { ok: false });
  if (req.headers['x-flight-key'] !== KEY) return json(res, 403, { ok: false, error: 'key' });
  const id = u.searchParams.get('id') || '';
  if (!ID_RE.test(id)) return json(res, 400, { ok: false, error: 'bad id' });
  const parts = []; let n = 0, tooBig = false;
  req.on('data', c => { n += c.length; if (n > MAX) tooBig = true; else parts.push(c); });
  req.on('end', () => {
    if (tooBig) return json(res, 413, { ok: false, error: 'too big' });
    const work = fs.mkdtempSync(path.join(os.tmpdir(), 'flight-'));
    try {
      const tgz = path.join(work, 'f.tgz');
      fs.writeFileSync(tgz, Buffer.concat(parts));
      execFileSync('tar', ['-xzf', tgz, '-C', work, '--no-same-owner', '--no-same-permissions', id]);
      let src = path.join(work, id);
      // the recording itself is all we need: convert it here (also when an older Pi version sent its own conversion)
      if (fs.existsSync(path.join(src, 'raw.tlog'))) src = convertRaw(work, id, path.join(src, 'raw.tlog'), src);
      const meta = JSON.parse(fs.readFileSync(path.join(src, 'meta.json'), 'utf8'));
      if (meta.id !== id) throw new Error('meta id mismatch');
      const dst = path.join(DIR, id);
      // replace the session's files, but keep FC logs that arrived for it earlier
      if (fs.existsSync(dst)) for (const f of fs.readdirSync(dst)) if (!/^fc-log-\d+\.bin$/.test(f)) fs.rmSync(path.join(dst, f), { recursive: true, force: true });
      fs.cpSync(src, dst, { recursive: true });
      execFileSync('chmod', ['-R', 'a+rX', dst]);
      const count = buildIndex();
      console.log(new Date().toISOString(), 'stored', id, n, 'bytes;', count, 'flights');
      json(res, 200, { ok: true, id, flights: count });
    } catch (e) {
      console.error('upload failed', id, e.message);
      json(res, e.skip ? 200 : 400, { ok: false, skip: !!e.skip, error: e.message });   // skip: nothing in this recording, don't send it again
    } finally {
      fs.rmSync(work, { recursive: true, force: true });
    }
  });
}).listen(PORT, '127.0.0.1', () => console.log('flights-upload on', PORT, 'dir', DIR));
