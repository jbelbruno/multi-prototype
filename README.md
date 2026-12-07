# Bevy 0.20 + Avian 0.8 Racing — 1.500 Camiones (Cloud + Mobile Ready `v6`)

Esta versión **`v6`** trae todo lo necesario para subir, compilar y jugar directamente desde **tu celular** o desplegarlo en 1 clic en la nube. El servidor usa Bevy 0.20 y Avian 0.8; el cliente, Bevy 0.15 compilado a WASM con WebGPU.

## Qué incluye

1. **Servidor Unificado en 1 Solo Puerto (`server/src/main.rs`)**:
   - Escucha en `$PORT` (por defecto `8081`) sirviendo **tanto los archivos estáticos compilados (`client/dist`: HTML, WASM, JS y shaders) como el upgrade binario WebSocket (`/ws`)** en el mismo puerto TCP.
   - Permite desplegar el proyecto entero como **un único servicio Docker** en Railway, Render, Fly.io o GitHub Codespaces sin problemas de CORS ni certificados mixtos (`https://` + `wss://` automáticos).
2. **Autodetección Inteligente de Red (`client/src/net_wasm.rs`)**:
   - En `localhost` / `127.0.0.1` usa WebSocket (`ws://…:8081/ws`, o `/ws` si la página la sirve el propio servidor). Solo si el servidor se compila con `--features webtransport` (apagada por defecto, ver Estado) y la página se abre con `trunk serve` en el puerto `8080`, prueba antes **WebTransport (QUIC/UDP)** y, si falla, vuelve a WebSocket.
   - En **GitHub Codespaces** (`*.app.github.dev`), **Gitpod** o **producción unificada** (`Railway` / `Render`), detecta el dominio actual y conecta por **`wss://.../ws`** sin tocar una línea de código (también acepta `?ws=wss://otro-host/ws` en la URL).
3. **Controles Táctiles para Celular (`client/index.html` + `client/src/main.rs`)**:
   - Detecta pantallas táctiles automáticamente y muestra un **joystick virtual proporcional** a la izquierda, pedales de **TURBO** y **FRENO** a la derecha, y botones superiores rápidos (`Cámara`, `Reset`, `-100`, `+100`, `Touch UI`).
4. **Infraestructura Cloud Lista para Subir**:
   - `.devcontainer/devcontainer.json` + `start-codespace.sh` para **GitHub Codespaces**.
   - `Dockerfile` multi-etapa + `railway.json` + `render.yaml` para **Railway** o **Render**.

---

## Cómo levantarlo desde tu celular (Opción 1: GitHub Codespaces)

1. Haz un fork de este repositorio (o usa el tuyo).
2. Ábrelo en **GitHub Codespaces** (instalará automáticamente las librerías de sistema, el target `wasm32-unknown-unknown` y el binario de `trunk`).
3. En la terminal del Codespace ejecuta un único comando:
   ```bash
   ./start-codespace.sh
   ```
4. En la pestaña **Ports**, verifica que el puerto **`8081`** esté en visibilidad **Public** y abre la URL `https://...-8081.app.github.dev` desde el navegador de tu celular.

---

## Cómo desplegarlo 24/7 en 1 clic (Opción 2: Railway o Render)

1. Haz un fork de este repositorio (o usa el tuyo).
2. Entra en **Railway.app** (*New Project -> Deploy from GitHub repo*) o **Render.com** (*New -> Blueprint / Web Service*).
3. La plataforma detectará el `Dockerfile` automáticamente, compilará el cliente WASM y el servidor Rust, y te dará una URL pública `https://tu-app.up.railway.app` lista para abrir en varios celulares y PCs al mismo tiempo.

---

## Ejecución tradicional en Windows (PowerShell)

- **Terminal 1 (Servidor):** `cargo run --release -p server`
- **Terminal 2 (Cliente Web Trunk):** `cd client; trunk serve --release` (abre `http://127.0.0.1:8080`)

O en un solo puerto, como en Railway: `cd client; trunk build --release; cd ..` y después `$env:STATIC_DIR="client/dist"; cargo run --release -p server`, y abre `http://127.0.0.1:8081`.

---

## Estado (diciembre de 2026)

Esta versión compila y corre en Railway con el `Dockerfile` de la raíz. Cambios principales sobre el zip original (`bevy-racing-1500-v6.zip`):

- **El servidor compila:** `wtransport 0.5` no compila con `quinn-proto` ≥ 0.11.10, así que WebTransport pasa a ser una feature opcional y apagada. Para activarla en local: `cargo update -p quinn --precise 0.11.6`, luego `cargo update -p quinn-proto --precise 0.11.9` (esa versión tiene avisos de seguridad) y `cargo run --release -p server --features webtransport`. Railway no admite UDP entrante: allí el cliente usa `wss://<dominio>/ws`.
- **La flota se dibuja y se mueve:** `meta` es palabra reservada en WGSL, Bevy pedía `truck_fleet.wgsl.meta` y recibía `index.html` en vez de un 404, y el bind group seguía con el buffer viejo tras cada `set_data`.
- **AoI:** con 800 camiones, ninguno pasa más de 3 s sin enviarse (antes, unos 6 de cada 10).
- **Flota `±100`:** el servidor aplica como mucho un cambio por segundo; los `±100` se aplican sobre el total real del servidor y no se pierden al cargar la página, al reconectar ni al volver de una pestaña en segundo plano; con dos jugadores, cada uno parte del total que ya aplicó el otro; el HUD muestra lo pendiente.
- **Render de la flota:** al volver de segundo plano tras más de 2,5 s o tras un redespliegue, los camiones aparecen en su sitio (sin poses viejas ni camiones cruzando la pista); tras un parón más corto, o al reconectar enseguida al mismo servidor, se siguen deslizando hasta su sitio, como antes. La página funciona en cualquier ruta sin extensión (`/jugar/`).
- **Movimiento suave:** el camión propio se predice con el mismo paso de física que usa el servidor (los humanos son cuerpos cinemáticos), así que casi nunca hay que corregirlo; el servidor consume cada input en su tick y el cliente ajusta su reloj de ticks para que lleguen a tiempo, también al volver de segundo plano o tras un corte de la red. Los camiones ajenos se extrapolan siguiendo la pista (los bots, con la regla de su IA: velocidad de crucero, frenan antes de las curvas y siguen su carril) y cada corrección se funde sin cambios bruscos de velocidad. El buffer de la flota se escribe una vez por frame sin retraso; la carrocería se inclina en curvas y frenadas, las ruedas delanteras giran, hay luces de freno y sombras.
- **Choques:** el contacto entre jugadores se busca a lo largo de todo el tick y no solo al final, así que dos camiones de frente ya no se atraviesan; un camión que llega de frente al muro sale girando.
- **Bots:** no se atascan (a esta densidad, seguir al de delante paraba la pista): cambian a carriles cercanos, se apartan de los de al lado, frenan solo por las curvas y rodean a los jugadores; un jugador parado o recién colocado es transparente para ellos.
- **Medir la suavidad:** `tools/suavidad/` mide en Chrome headless los tirones de lo que se dibuja, con un cliente compilado con `--features telemetry` (ver su README).
- **Servidor HTTP:** límites de conexiones, tiempos y tamaño de mensajes; caché en memoria de los archivos con hash (`immutable`); rutas estáticas exactas (sin variantes de mayúsculas, nombres 8.3 ni archivos ocultos de trunk).
- **Build:** cliente y servidor en etapas paralelas, `Cargo.lock` con `--locked` y trunk fijado, para caber en el límite de build de Railway.
