// Como el jitproxy viejo: un setTimeout por trozo. Tras un pico, los trozos que se encolan detrás
// comparten hora de salida y Node puede soltarlos en otro orden: mensajes WebSocket enteros que
// llegan desordenados, como datagramas de WebTransport. Sirve para probar que el cliente lo aguanta.
// Uso: node jitproxy-desordena.mjs <listenPort> <targetPort> <baseMs> <jitterMs> [spikeProb] [spikeMs]
import net from "node:net";

const [listenPort = "8097", targetPort = "8081", baseStr = "60", jitStr = "30", spikeStr = "0", spikeMsStr = "150"] =
  process.argv.slice(2);
const base = Number(baseStr);
const jitter = Number(jitStr);
const spikeProb = Number(spikeStr);
const spikeMs = Number(spikeMsStr);

function delayedPipe(from, to) {
  let last = 0;
  from.on("data", (d) => {
    const now = Date.now();
    let at = now + base + Math.random() * jitter + (Math.random() < spikeProb ? spikeMs : 0);
    if (at < last) at = last;
    last = at;
    setTimeout(() => to.writable && to.write(d), at - now);
  });
}

net
  .createServer((client) => {
    const upstream = net.connect({ host: "127.0.0.1", port: Number(targetPort) });
    const close = () => {
      client.destroy();
      upstream.destroy();
    };
    delayedPipe(client, upstream);
    delayedPipe(upstream, client);
    client.on("close", () => setTimeout(close, base + jitter));
    upstream.on("close", () => setTimeout(close, base + jitter));
    client.on("error", close);
    upstream.on("error", close);
  })
  .listen(Number(listenPort), "127.0.0.1", () =>
    console.log(`(desordena) latencia ${base}+U(0,${jitter}) ms, picos ${spikeProb}x${spikeMs} ms: :${listenPort} -> :${targetPort}`),
  );
