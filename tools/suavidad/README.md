# Medir la suavidad

Herramientas con las que se midieron los cambios de suavidad y física. Miden la aceleración (m/s²) de lo
que se dibuja en cada frame: el camión propio, la cámara y los camiones ajenos por distancia (cerca < 45 m,
medio < 130 m, lejos). Un tirón es un pico de aceleración: un movimiento suave da cifras bajas y estables.
También cuentan rollbacks, adelantos del reloj de ticks, snapshots desordenados y camiones recolocados.

Requisitos: Node 22 o más nuevo y Chrome con WebGPU.

1. Compila el cliente con la telemetría (solo existe en wasm y no entra en el build normal):
   `cd client; trunk build --release --features telemetry -d dist-telemetria; cd ..`
2. Arranca el servidor sirviendo ese cliente:
   `$env:STATIC_DIR="client/dist-telemetria"; cargo run --release -p server`
3. Mide (30 s tras 15 s de calentamiento; resultados en `./suavidad/<etiqueta>/`):
   - Conduciendo solo por el centro de la pista: `node tools/suavidad/suavidad.mjs conduce "autopilot&cam=2"`
   - Parado (solo se mueven los demás): `node tools/suavidad/suavidad.mjs quieto "cam=2"`
   - Con latencia y jitter (60 + U(0, 30) ms por sentido y un 1 % de picos de 150 ms): en otra consola
     `node tools/suavidad/jitproxy.mjs 8096 8081 60 30 0.01 150`, y después
     `node tools/suavidad/suavidad.mjs lag "autopilot&cam=2&ws=ws://127.0.0.1:8096/ws"`
4. Compara: `node tools/suavidad/resumen.mjs conduce quieto lag`
5. Vuelta de segundo plano: `node tools/suavidad/pestana.mjs pestana4 "autopilot&cam=2" 4` pausa el
   JavaScript de la página 4 s con el depurador (como una pestaña oculta: sin frames ni inputs, y los
   snapshots llegan juntos al volver) y escribe una fila por segundo alrededor de la pausa: tirones,
   rollbacks, adelantos del reloj, camiones recolocados, ida y vuelta y cola de inputs en el servidor.

`jitproxy.mjs` entrega en orden, como TCP. `jitproxy-desordena.mjs` (mismos argumentos) puede entregar
mensajes enteros desordenados tras un pico, como los datagramas de WebTransport: sirve para comprobar que el
cliente descarta los snapshots viejos.

Parámetros de la página con la telemetría: `?autopilot` (el camión propio conduce solo) y `?cam=N` (cámara
inicial: 0 isométrica, 1 panorámica, 2 persecución). Variables de `suavidad.mjs`: `SUAVIDAD_DIR`, `CHROME` y
`PAGE_BASE`.
