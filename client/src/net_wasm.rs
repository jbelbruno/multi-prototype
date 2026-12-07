#![cfg(target_arch = "wasm32")]

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use wasm_bindgen::prelude::*;

use crate::net::{NetSharedInner, OutboundPacket};

#[wasm_bindgen(inline_js = r#"
let sendDatagramFn = null;
let sendReliableFn = null;

function resolveEndpoints(wtPort, certPort, wsPort) {
  const params = new URLSearchParams(window.location.search);
  const loc = window.location;
  const isHttps = loc.protocol === "https:";
  const wsProto = isHttps ? "wss:" : "ws:";
  const host = loc.hostname || "127.0.0.1";

  // 1. Override explícito por query string: ?ws=wss://mi-servidor.up.railway.app/ws
  if (params.get("ws")) {
    return {
      tryWt: false,
      wtUrl: "",
      certUrl: "",
      wsUrl: params.get("ws"),
    };
  }

  // 2. GitHub Codespaces (`nombre-8080.app.github.dev` -> `nombre-8081.app.github.dev`)
  if (host.endsWith(".app.github.dev") && host.includes("-8080.")) {
    const wsHost = host.replace("-8080.", `-${wsPort}.`);
    return {
      tryWt: false,
      wtUrl: "",
      certUrl: "",
      wsUrl: `wss://${wsHost}/ws`,
    };
  }

  // 3. Gitpod / Cloud Workstations (`8080-nombre...` -> `8081-nombre...`)
  if (host.startsWith("8080-")) {
    const wsHost = host.replace(/^8080-/, `${wsPort}-`);
    return {
      tryWt: false,
      wtUrl: "",
      certUrl: "",
      wsUrl: `${wsProto}//${wsHost}/ws`,
    };
  }

  // 4. Desarrollo local (`localhost` o `127.0.0.1` o IP LAN con Trunk en :8080)
  const isLocal =
    host === "localhost" ||
    host === "127.0.0.1" ||
    host.startsWith("192.168.") ||
    host.startsWith("10.");

  if (isLocal && loc.port === "8080") {
    return {
      tryWt: host === "localhost" || host === "127.0.0.1",
      wtUrl: `https://${host}:${wtPort}`,
      certUrl: `http://${host}:${certPort}/cert-hash`,
      wsUrl: `ws://${host}:${wsPort}/ws`,
    };
  }

  // 5. Producción unificada (Railway / Render / Fly.io / Koyeb): mismo origen + `/ws`
  return {
    tryWt: false,
    wtUrl: "",
    certUrl: "",
    wsUrl: `${wsProto}//${loc.host}/ws`,
  };
}

export function js_connect_auto(wtPort, certPort, wsPort, onPacket, onStatus) {
  let connected = false;
  const ep = resolveEndpoints(wtPort, certPort, wsPort);

  async function tryWebTransport() {
    if (!ep.tryWt || typeof WebTransport === "undefined") {
      throw new Error("Usando ruta WebSocket directa");
    }
    const res = await fetch(ep.certUrl, { mode: "cors", cache: "no-store" });
    if (!res.ok) throw new Error("Sin cert-hash");
    const hashBuf = await res.arrayBuffer();

    const wt = new WebTransport(ep.wtUrl, {
      serverCertificateHashes: [{ algorithm: "sha-256", value: hashBuf }],
    });
    await wt.ready;
    connected = true;
    onStatus("WebTransport (QUIC/UDP)", true);

    const dgramWriter = wt.datagrams.writable.getWriter();
    sendDatagramFn = (u8) => {
      dgramWriter.write(u8).catch(() => {});
    };

    sendReliableFn = async (u8) => {
      try {
        const stream = await wt.createUnidirectionalStream();
        const w = stream.getWriter();
        await w.write(u8);
        await w.close();
      } catch (_) {}
    };

    (async () => {
      try {
        const uniReader = wt.incomingUnidirectionalStreams.getReader();
        while (true) {
          const { value: stream, done } = await uniReader.read();
          if (done) break;
          const sr = stream.getReader();
          const chunks = [];
          let total = 0;
          while (true) {
            const { value, done: sDone } = await sr.read();
            if (sDone) break;
            if (value) {
              chunks.push(value);
              total += value.byteLength;
            }
          }
          if (total > 0) {
            const merged = new Uint8Array(total);
            let off = 0;
            for (const c of chunks) {
              merged.set(c, off);
              off += c.byteLength;
            }
            onPacket(merged);
          }
        }
      } catch (_) {}
    })();

    (async () => {
      try {
        const dgramReader = wt.datagrams.readable.getReader();
        while (true) {
          const { value, done } = await dgramReader.read();
          if (done) break;
          if (value) onPacket(value);
        }
      } catch (_) {}
      sendDatagramFn = null;
      sendReliableFn = null;
      onStatus("Reconectando...", false);
      setTimeout(() => js_connect_auto(wtPort, certPort, wsPort, onPacket, onStatus), 1500);
    })();
  }

  function connectWebSocketFallback() {
    const ws = new WebSocket(ep.wsUrl);
    ws.binaryType = "arraybuffer";
    ws.onopen = () => {
      connected = true;
      const mode = ep.wsUrl.startsWith("wss:") ? "WSS Cloud Binario" : "WS Binario";
      onStatus(mode, true);
      const sendWs = (u8) => {
        if (ws.readyState === WebSocket.OPEN) ws.send(u8);
      };
      sendDatagramFn = sendWs;
      sendReliableFn = sendWs;
    };
    ws.onmessage = (ev) => {
      if (ev.data instanceof ArrayBuffer) {
        onPacket(new Uint8Array(ev.data));
      }
    };
    ws.onclose = () => {
      sendDatagramFn = null;
      sendReliableFn = null;
      onStatus("Reconectando...", false);
      setTimeout(() => js_connect_auto(wtPort, certPort, wsPort, onPacket, onStatus), 1500);
    };
    ws.onerror = () => ws.close();
  }

  tryWebTransport().catch((_err) => {
    if (!connected) connectWebSocketFallback();
  });
}

export function js_send_datagram(data) {
  if (sendDatagramFn) sendDatagramFn(new Uint8Array(data));
}

export function js_send_reliable(data) {
  if (sendReliableFn) sendReliableFn(new Uint8Array(data));
}

export function js_poll_touch_controls(outFloatBuf) {
  const s = window.__RACING_TOUCH;
  if (!s) return;
  outFloatBuf[0] = s.active ? 1.0 : 0.0;
  outFloatBuf[1] = s.steer || 0.0;
  outFloatBuf[2] = s.brake ? -1.0 : (s.boost ? 1.0 : (s.throttle || 0.0));
  outFloatBuf[3] = s.boost ? 1.0 : 0.0;
  outFloatBuf[4] = s.camClicks || 0.0;
  outFloatBuf[5] = s.resetClicks || 0.0;
  outFloatBuf[6] = s.fleetDelta || 0.0;
  s.camClicks = 0;
  s.resetClicks = 0;
  s.fleetDelta = 0;
}
"#)]
extern "C" {
    fn js_connect_auto(
        wt_port: u16,
        cert_port: u16,
        ws_port: u16,
        on_packet: &Closure<dyn FnMut(js_sys::Uint8Array)>,
        on_status: &Closure<dyn FnMut(String, bool)>,
    );
    fn js_send_datagram(data: &[u8]);
    fn js_send_reliable(data: &[u8]);
    fn js_poll_touch_controls(out_buf: &mut [f32]);
}

#[derive(Clone, Copy, Default)]
pub struct TouchPollState {
    pub active: bool,
    pub steer: f32,
    pub throttle: f32,
    pub boost: bool,
    pub cam_clicks: u32,
    pub reset_clicks: u32,
    pub fleet_delta: i32,
}

pub fn poll_touch_state() -> TouchPollState {
    let mut raw = [0.0_f32; 7];
    js_poll_touch_controls(&mut raw);
    TouchPollState {
        active: raw[0] > 0.5 || raw[3] > 0.5 || raw[2].abs() > 0.05,
        steer: raw[1],
        throttle: raw[2],
        boost: raw[3] > 0.5,
        cam_clicks: raw[4] as u32,
        reset_clicks: raw[5] as u32,
        fleet_delta: raw[6] as i32,
    }
}

pub fn start_wasm_transport(
    wt_port: u16,
    cert_port: u16,
    ws_port: u16,
    shared: Arc<Mutex<NetSharedInner>>,
) {
    let shared_pkt = shared.clone();
    let on_packet = Closure::wrap(Box::new(move |arr: js_sys::Uint8Array| {
        shared_pkt.lock().unwrap().push_received(arr.to_vec());
    }) as Box<dyn FnMut(js_sys::Uint8Array)>);

    let shared_status = shared;
    // `connected`: true al abrirse el transporte (WebTransport listo o ws.onopen) y false al
    // cerrarse; sin conexión `js_send_reliable` descarta los envíos sin aviso.
    let on_status = Closure::wrap(Box::new(move |status: String, connected: bool| {
        let mut guard = shared_status.lock().unwrap();
        guard.transport_label = status;
        guard.connected = connected;
    }) as Box<dyn FnMut(String, bool)>);

    js_connect_auto(wt_port, cert_port, ws_port, &on_packet, &on_status);
    on_packet.forget();
    on_status.forget();
}

pub fn flush_wasm_outbox(outbox: &mut VecDeque<OutboundPacket>) {
    while let Some(pkt) = outbox.pop_front() {
        if pkt.reliable {
            js_send_reliable(&pkt.bytes);
        } else {
            js_send_datagram(&pkt.bytes);
        }
    }
}
