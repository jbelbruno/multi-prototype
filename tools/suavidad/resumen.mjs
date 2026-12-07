// node resumen.mjs etiqueta1 [etiqueta2 ...]: tabla compacta de <SUAVIDAD_DIR>/<etiqueta>/resumen.json
import fs from "node:fs";
const f = (o) => (o ? `p50 ${String(o.p50).padStart(7)} p95 ${String(o.p95).padStart(7)} p99 ${String(o.p99).padStart(7)} max ${String(o.max).padStart(8)} f150 ${o.f150.toFixed(3)} f500 ${o.f500.toFixed(3)}` : "-");
for (const l of process.argv.slice(2)) {
  const r = JSON.parse(fs.readFileSync(`${process.env.SUAVIDAD_DIR || "suavidad"}/${l}/resumen.json`, "utf8"));
  console.log(`${r.label}: fps ${r.fps} km/h ${r.speed_kmh} rollbacks/s ${r.rollbacks_per_s} err ${r.rb_err_mean}/${r.rb_err_max} fuera ${r.off_road} saltos-reloj ${r.jumps ?? "-"} desordenados ${r.stale ?? "-"} rtt ${r.rtt_ticks ?? "-"} cola ${r.depth ?? "-"}`);
  if (r.snaps !== undefined) console.log(`  ajenos: colocados ${r.placed} recolocados(>6m) ${r.snaps}`);
  for (const k of ["dt", "own", "cam", "cam_ang", "near", "mid", "far"]) console.log("  " + k.padEnd(8) + f(r[k]));
}
