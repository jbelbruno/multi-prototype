// Vuelta de segundo plano: con el cliente de telemetría en Chrome headless, pausa el JavaScript de la
// página con el depurador `pausa` segundos (sin frames ni inputs, como una pestaña oculta; los
// snapshots se acumulan y llegan juntos al volver) y guarda las ventanas de 1 s de alrededor.
// Uso: node pestana.mjs <etiqueta> <query> [pausa=4] [antes=8] [despues=15] [calentamiento=15] [cdpPort=9614]
//   p. ej.  node pestana.mjs pestana4 "autopilot&cam=2" 4
// Escribe <SUAVIDAD_DIR>/<etiqueta>/{ventanas.json,resumen.json}. Mismas variables que suavidad.mjs:
// SUAVIDAD_DIR (por defecto ./suavidad), CHROME y PAGE_BASE (por defecto http://127.0.0.1:8081).
import fs from "node:fs";
import { spawn } from "node:child_process";

const [label = "pestana", query = "autopilot&cam=2", pausaArg = "4", antesArg = "8", despuesArg = "15", warmArg = "15", cdpArg = "9614"] = process.argv.slice(2);
const PAUSA = Number(pausaArg);
const ANTES = Number(antesArg);
const DESPUES = Number(despuesArg);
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
  await sleep(ANTES * 1000);
  const nAntes = await ev("window.__telemetry.length");
  await send("Debugger.enable");
  send("Debugger.pause");
  await sleep(PAUSA * 1000);
  await send("Debugger.resume");
  await send("Debugger.disable");
  await sleep(DESPUES * 1000);
  const windows = await ev("window.__telemetry");
  fs.writeFileSync(`${DIR}/ventanas.json`, JSON.stringify(windows, null, 1));
  const f = (x, d = 0) => (x === undefined || x === null ? "-" : (+x).toFixed(d));
  const filas = windows.map((w, k) =>
    [k - nAntes, w.frames, f(w.own?.p99), f(w.own?.max), f(w.cam?.max), f(w.near?.p99), f(w.far?.p99),
     w.rb, w.jumps, w.placed, w.snaps, f(w.rtt, 1), f(w.depth, 1), f(w.speed_kmh)].join(String.fromCharCode(9)));
  console.log(["t", "frames", "own_p99", "own_max", "cam_max", "near_p99", "far_p99", "rb", "jumps", "placed", "snaps", "rtt", "depth", "kmh"].join(String.fromCharCode(9)));
  console.log(filas.join(String.fromCharCode(10)));
  const a = windows[Math.max(0, nAntes - 1)] || {};
  const z = windows.at(-1) || {};
  const tras = windows.slice(nAntes);
  const res = {
    label, query, pausa_s: PAUSA,
    saltos_reloj: (z.jumps ?? 0) - (a.jumps ?? 0),
    recolocados: (z.placed ?? 0) - (a.placed ?? 0),
    resaltos: (z.snaps ?? 0) - (a.snaps ?? 0),
    rollbacks_tras: tras.reduce((s, w) => s + (w.rb || 0), 0),
    cola_final: z.depth, rtt_final: z.rtt,
    cola_2s: windows[nAntes + 2]?.depth, cola_5s: windows[nAntes + 5]?.depth,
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
