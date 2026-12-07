// Mide la suavidad de lo que se dibuja con el cliente de telemetría (feature `telemetry`) en Chrome
// headless con WebGPU. Lee los resúmenes por segundo de `window.__telemetry` y escribe
// <SUAVIDAD_DIR>/<etiqueta>/{ventanas.json,resumen.json,final.png}. Ver tools/suavidad/README.md.
// Uso: node suavidad.mjs <etiqueta> <query> [segundos=30] [calentamiento=15] [cdpPort=9613]
//   p. ej.  node suavidad.mjs conduce "autopilot&cam=2"
//           node suavidad.mjs lag "autopilot&cam=2&ws=ws://127.0.0.1:8096/ws"
// Variables: SUAVIDAD_DIR (por defecto ./suavidad), CHROME (ruta de Chrome), PAGE_BASE
// (por defecto http://127.0.0.1:8081).
import fs from "node:fs";
import { spawn } from "node:child_process";

const [label = "prueba", query = "autopilot&cam=2", secsArg = "30", warmArg = "15", cdpArg = "9613"] = process.argv.slice(2);
const SECS = Number(secsArg);
const WARM = Number(warmArg);
const CDP = Number(cdpArg);
const ROOT = (process.env.SUAVIDAD_DIR || "suavidad").replaceAll("\\", "/");
const DIR = `${ROOT}/${label}`;
fs.mkdirSync(DIR, { recursive: true });
const PAGE = `${process.env.PAGE_BASE || "http://127.0.0.1:8081"}/?${query}`;
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

const chrome = spawn(
  process.env.CHROME || "C:/Program Files/Google/Chrome/Application/chrome.exe",
  ["--headless=new", `--remote-debugging-port=${CDP}`, `--user-data-dir=${ROOT}/perfil-${CDP}`, "--no-first-run",
   "--no-default-browser-check", "--disable-extensions", "--window-size=1280,800", "--enable-unsafe-webgpu",
   "--disable-background-timer-throttling", "--disable-renderer-backgrounding", "--disable-backgrounding-occluded-windows",
   "about:blank"],
  { stdio: "ignore" },
);

function agg(windows, key) {
  const ws = windows.map((w) => w[key]).filter((s) => s && s.n > 0);
  if (!ws.length) return null;
  const n = ws.reduce((a, s) => a + s.n, 0);
  const mean = (f) => ws.reduce((a, s) => a + s[f], 0) / ws.length;
  const wfrac = (f) => ws.reduce((a, s) => a + s[f] * s.n, 0) / n;
  return {
    n,
    p50: +mean("p50").toFixed(2),
    p95: +mean("p95").toFixed(2),
    p99: +mean("p99").toFixed(2),
    max: +Math.max(...ws.map((s) => s.max)).toFixed(2),
    f50: +wfrac("f50").toFixed(5),
    f150: +wfrac("f150").toFixed(5),
    f500: +wfrac("f500").toFixed(5),
  };
}

let ws;
try {
  let wsUrl = null;
  for (let i = 0; i < 100 && !wsUrl; i++) {
    try {
      const p = (await (await fetch(`http://127.0.0.1:${CDP}/json`)).json()).find((t) => t.type === "page");
      if (p) wsUrl = p.webSocketDebuggerUrl;
    } catch {}
    if (!wsUrl) await sleep(200);
  }
  ws = new WebSocket(wsUrl);
  await new Promise((r) => (ws.onopen = r));
  let id = 0;
  const pend = new Map();
  const consola = [];
  ws.onmessage = (m) => {
    const msg = JSON.parse(m.data);
    if (msg.id && pend.has(msg.id)) {
      pend.get(msg.id)(msg);
      pend.delete(msg.id);
    } else if (msg.method === "Runtime.consoleAPICalled" && msg.params.type === "error") {
      consola.push(msg.params.args.map((a) => a.value ?? a.description).join(" ").slice(0, 300));
    } else if (msg.method === "Runtime.exceptionThrown") {
      consola.push("EXC " + JSON.stringify(msg.params.exceptionDetails).slice(0, 300));
    }
  };
  const send = (method, params = {}) =>
    new Promise((res) => {
      const i = ++id;
      pend.set(i, res);
      ws.send(JSON.stringify({ id: i, method, params }));
    });
  const ev = async (e) => (await send("Runtime.evaluate", { expression: e, returnByValue: true, awaitPromise: true })).result?.result?.value;
  await send("Page.enable");
  await send("Runtime.enable");
  await send("Page.navigate", { url: PAGE });
  // Espera a la primera ventana de telemetría (cliente conectado y con predicción iniciada).
  const t0 = Date.now();
  while (!(await ev("(window.__telemetry||[]).length")) && Date.now() - t0 < 60000) await sleep(500);
  if (!(await ev("(window.__telemetry||[]).length"))) throw new Error("sin telemetría en 60 s; consola: " + consola.join(" | "));
  await sleep(WARM * 1000);
  await ev("window.__telemetry = []");
  await sleep(SECS * 1000);
  const windows = await ev("window.__telemetry");
  const shot = await send("Page.captureScreenshot", { format: "png" });
  if (shot.result) fs.writeFileSync(`${DIR}/final.png`, Buffer.from(shot.result.data, "base64"));
  fs.writeFileSync(`${DIR}/ventanas.json`, JSON.stringify(windows, null, 1));
  const sum = (k) => windows.reduce((a, w) => a + (w[k] || 0), 0);
  const frames = sum("frames");
  const span = sum("span");
  const res = {
    label,
    query,
    windows: windows.length,
    fps: +(frames / span).toFixed(1),
    speed_kmh: +(windows.reduce((a, w) => a + w.speed_kmh, 0) / windows.length).toFixed(1),
    rollbacks_per_s: +(sum("rb") / span).toFixed(2),
    rb_err_mean: +(windows.filter((w) => w.rb > 0).reduce((a, w) => a + w.rb_err_mean, 0) / Math.max(1, windows.filter((w) => w.rb > 0).length)).toFixed(3),
    rb_err_max: +Math.max(0, ...windows.map((w) => w.rb_err_max)).toFixed(3),
    off_road: +(windows.reduce((a, w) => a + w.off_road, 0) / windows.length).toFixed(5),
    dt: agg(windows, "dt"),
    own: agg(windows, "own"),
    cam: agg(windows, "cam"),
    cam_ang: agg(windows, "cam_ang"),
    near: agg(windows, "near"),
    mid: agg(windows, "mid"),
    far: agg(windows, "far"),
    jumps: windows.length ? (windows.at(-1).jumps ?? 0) - (windows[0].jumps ?? 0) : 0,
    stale: windows.length ? (windows.at(-1).stale ?? 0) - (windows[0].stale ?? 0) : 0,
    rtt_ticks: +(windows.reduce((a, w) => a + (w.rtt ?? 0), 0) / Math.max(1, windows.length)).toFixed(2),
    depth: +(windows.reduce((a, w) => a + (w.depth ?? 0), 0) / Math.max(1, windows.length)).toFixed(2),
    placed: windows.length ? (windows.at(-1).placed ?? 0) - (windows[0].placed ?? 0) : 0,
    snaps: windows.length ? (windows.at(-1).snaps ?? 0) - (windows[0].snaps ?? 0) : 0,
    consola_errores: consola.slice(0, 10),
  };
  fs.writeFileSync(`${DIR}/resumen.json`, JSON.stringify(res, null, 1));
  console.log(JSON.stringify(res, null, 1));
} catch (e) {
  console.log("ERROR", e.stack || e);
} finally {
  try { ws?.close(); } catch {}
  chrome.kill();
  process.exit(0);
}
