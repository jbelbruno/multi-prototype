// Proxy TCP con latencia y jitter, sin cambiar el orden (como TCP): cada trozo sale a
// max(anterior, ahora + base + U(0, jitter)), y con probabilidad `spikeProb` se le suman `spikeMs`.
// Uso: node jitproxy.mjs <listenPort> <targetPort> <baseMs> <jitterMs> [spikeProb] [spikeMs]
import net from "node:net";

const [listenPort = "8096", targetPort = "8081", baseStr = "60", jitStr = "30", spikeStr = "0", spikeMsStr = "150"] =
  process.argv.slice(2);
const base = Number(baseStr);
const jitter = Number(jitStr);
const spikeProb = Number(spikeStr);
const spikeMs = Number(spikeMsStr);

function delayedPipe(from, to) {
  // Una cola por sentido y un solo temporizador: con un setTimeout por trozo, dos trozos con la
  // misma hora de salida (lo normal tras un pico) podían salir al revés.
  const queue = [];
  let last = 0;
  let timer = null;
  const pump = () => {
    timer = null;
    const now = Date.now();
    while (queue.length && queue[0].at <= now) {
      const { d } = queue.shift();
      if (to.writable) to.write(d);
    }
    if (queue.length) timer = setTimeout(pump, Math.max(0, queue[0].at - now));
  };
  from.on("data", (d) => {
    const now = Date.now();
    let at = now + base + Math.random() * jitter + (Math.random() < spikeProb ? spikeMs : 0);
    if (at < last) at = last;
    last = at;
    queue.push({ at, d });
    if (!timer) timer = setTimeout(pump, Math.max(0, at - now));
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
    console.log(`latencia ${base}+U(0,${jitter}) ms por sentido, picos ${spikeProb}x${spikeMs} ms: :${listenPort} -> :${targetPort}`),
  );
