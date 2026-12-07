#![cfg(not(target_arch = "wasm32"))]

use std::collections::VecDeque;
use std::net::TcpStream;
use std::sync::{mpsc, Arc, Mutex};
use std::time::Duration;
use tungstenite::{connect, stream::MaybeTlsStream, Message};

use crate::net::{NetSharedInner, OutboundPacket};

pub fn start_native_transport(
    ws_url: String,
    shared: Arc<Mutex<NetSharedInner>>,
) -> Mutex<mpsc::Sender<Vec<u8>>> {
    let (tx_out, rx_out) = mpsc::channel::<Vec<u8>>();

    std::thread::spawn(move || loop {
        {
            let mut g = shared.lock().unwrap();
            g.transport_label = "Conectando WS Nativo...".to_string();
            g.connected = false;
        }

        if let Ok((mut socket, _)) = connect(&ws_url) {
            if let MaybeTlsStream::Plain(ref s) = *socket.get_ref() {
                let _ = TcpStream::set_nonblocking(s, true);
                let _ = TcpStream::set_nodelay(s, true);
            }
            {
                let mut g = shared.lock().unwrap();
                g.transport_label = "WebSocket Nativo (Desktop)".to_string();
                g.connected = true;
            }

            loop {
                while let Ok(pkt) = rx_out.try_recv() {
                    let _ = socket.send(Message::Binary(pkt.into()));
                }

                match socket.read() {
                    Ok(Message::Binary(bin)) => {
                        shared.lock().unwrap().push_received(bin.to_vec());
                    }
                    Ok(_) => {}
                    Err(tungstenite::Error::Io(ref e))
                        if e.kind() == std::io::ErrorKind::WouldBlock =>
                    {
                        std::thread::sleep(Duration::from_millis(2));
                    }
                    Err(_) => break,
                }
            }
            // Sin conexión hasta el próximo intento: los ±100 esperan (ver `hotkeys_system`).
            shared.lock().unwrap().connected = false;
        }

        std::thread::sleep(Duration::from_millis(1200));
    });

    Mutex::new(tx_out)
}

pub fn flush_native_outbox(
    outbox: &mut VecDeque<OutboundPacket>,
    sender: &Mutex<mpsc::Sender<Vec<u8>>>,
) {
    if let Ok(tx) = sender.lock() {
        while let Some(pkt) = outbox.pop_front() {
            let _ = tx.send(pkt.bytes);
        }
    }
}
