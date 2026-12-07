use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

use bevy::prelude::*;
use bevy::utils::Instant;
use shared::constants::{CERT_PORT, MSG_SNAPSHOT, MSG_WELCOME, WS_PORT, WT_PORT};

/// Paquetes recibidos que se guardan entre dos frames; con más, se descartan los más antiguos.
const INBOX_CAPACITY: usize = 32;

pub struct OutboundPacket {
    pub reliable: bool,
    pub bytes: Vec<u8>,
}

pub struct NetSharedInner {
    pub inbox: VecDeque<Vec<u8>>,
    pub transport_label: String,
    pub bytes_received_window: usize,
    /// El transporte está abierto. Lo fijan los transportes al abrir y al cerrar la conexión.
    pub connected: bool,
    /// Llegada del último snapshot de la sesión actual (None hasta el primero tras cada MSG_WELCOME).
    /// Se fecha al recibirlo y no al procesarlo: con la pestaña oculta no corren frames, y al volver
    /// los snapshots viejos de la bandeja no deben contar como recientes.
    pub last_snapshot_rx: Option<Instant>,
}

impl NetSharedInner {
    /// Encola un paquete recibido.
    ///
    /// Un MSG_WELCOME abre una sesión nueva: lo que quede en la bandeja es de la anterior y se
    /// descarta, así el bienvenido se procesa antes que los snapshots de su sesión. Con la bandeja
    /// llena se descarta el paquete más antiguo (nunca el bienvenido), para quedarse con los más
    /// recientes.
    pub fn push_received(&mut self, bytes: Vec<u8>) {
        self.bytes_received_window += bytes.len();
        match bytes.first().copied() {
            Some(MSG_WELCOME) => {
                self.inbox.clear();
                self.last_snapshot_rx = None;
                self.inbox.push_back(bytes);
                return;
            }
            Some(MSG_SNAPSHOT) => self.last_snapshot_rx = Some(Instant::now()),
            _ => {}
        }
        if self.inbox.len() >= INBOX_CAPACITY {
            if let Some(i) = self
                .inbox
                .iter()
                .position(|p| p.first().copied() != Some(MSG_WELCOME))
            {
                self.inbox.remove(i);
            }
        }
        self.inbox.push_back(bytes);
    }
}

#[derive(Resource)]
pub struct NetClient {
    pub shared: Arc<Mutex<NetSharedInner>>,
    pub outbox: VecDeque<OutboundPacket>,
    pub kbps: f32,
    pub last_bw_time: f64,
    #[cfg(not(target_arch = "wasm32"))]
    native_tx: Mutex<std::sync::mpsc::Sender<Vec<u8>>>,
}

impl NetClient {
    pub fn connect_auto() -> Self {
        let shared = Arc::new(Mutex::new(NetSharedInner {
            inbox: VecDeque::with_capacity(INBOX_CAPACITY),
            transport_label: "Conectando...".to_string(),
            bytes_received_window: 0,
            connected: false,
            last_snapshot_rx: None,
        }));

        #[cfg(target_arch = "wasm32")]
        {
            crate::net_wasm::start_wasm_transport(WT_PORT, CERT_PORT, WS_PORT, shared.clone());
            Self {
                shared,
                outbox: VecDeque::with_capacity(16),
                kbps: 0.0,
                last_bw_time: 0.0,
            }
        }

        #[cfg(not(target_arch = "wasm32"))]
        {
            let ws_url = std::env::var("SERVER_WS_URL")
                .unwrap_or_else(|_| format!("ws://127.0.0.1:{}/ws", WS_PORT));
            let native_tx = crate::net_native::start_native_transport(ws_url, shared.clone());
            Self {
                shared,
                outbox: VecDeque::with_capacity(16),
                kbps: 0.0,
                last_bw_time: 0.0,
                native_tx,
            }
        }
    }

    pub fn send_datagram(&mut self, bytes: Vec<u8>) {
        self.outbox.push_back(OutboundPacket {
            reliable: false,
            bytes,
        });
    }

    pub fn send_reliable(&mut self, bytes: Vec<u8>) {
        self.outbox.push_back(OutboundPacket {
            reliable: true,
            bytes,
        });
    }

    pub fn flush(&mut self) {
        #[cfg(target_arch = "wasm32")]
        crate::net_wasm::flush_wasm_outbox(&mut self.outbox);

        #[cfg(not(target_arch = "wasm32"))]
        crate::net_native::flush_native_outbox(&mut self.outbox, &self.native_tx);
    }
}
