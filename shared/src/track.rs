use std::f32::consts::{FRAC_PI_2, PI, TAU};

use crate::constants::{
    BOT_BRAKE_PLAN, BOT_CORNER_ACCEL, BOT_MAX_ACCEL, BOT_MAX_BRAKE, CAR_RADIUS, MAX_SPEED, TICK_DT,
    TRACK_CELL_SIZE, TRACK_HALF_CELL, WALL_HALF_WIDTH,
};
use crate::physics::normalize_angle;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum PieceKind {
    Finish,
    Straight,
    Corner,
}

#[derive(Clone, Copy, Debug)]
pub struct TrackCell {
    pub gx: i32,
    pub gz: i32,
    pub kind: PieceKind,
}

pub const ORDERED_CELLS: [TrackCell; 30] = [
    TrackCell { gx: 0, gz: 0, kind: PieceKind::Finish },
    TrackCell { gx: 0, gz: 1, kind: PieceKind::Straight },
    TrackCell { gx: 0, gz: 2, kind: PieceKind::Straight },
    TrackCell { gx: 0, gz: 3, kind: PieceKind::Straight },
    TrackCell { gx: 0, gz: 4, kind: PieceKind::Corner },
    TrackCell { gx: -1, gz: 4, kind: PieceKind::Straight },
    TrackCell { gx: -2, gz: 4, kind: PieceKind::Straight },
    TrackCell { gx: -3, gz: 4, kind: PieceKind::Straight },
    TrackCell { gx: -4, gz: 4, kind: PieceKind::Corner },
    TrackCell { gx: -4, gz: 3, kind: PieceKind::Straight },
    TrackCell { gx: -4, gz: 2, kind: PieceKind::Straight },
    TrackCell { gx: -4, gz: 1, kind: PieceKind::Straight },
    TrackCell { gx: -4, gz: 0, kind: PieceKind::Straight },
    TrackCell { gx: -4, gz: -1, kind: PieceKind::Corner },
    TrackCell { gx: -5, gz: -1, kind: PieceKind::Straight },
    TrackCell { gx: -6, gz: -1, kind: PieceKind::Corner },
    TrackCell { gx: -6, gz: -2, kind: PieceKind::Straight },
    TrackCell { gx: -6, gz: -3, kind: PieceKind::Straight },
    TrackCell { gx: -6, gz: -4, kind: PieceKind::Straight },
    TrackCell { gx: -6, gz: -5, kind: PieceKind::Corner },
    TrackCell { gx: -5, gz: -5, kind: PieceKind::Straight },
    TrackCell { gx: -4, gz: -5, kind: PieceKind::Straight },
    TrackCell { gx: -3, gz: -5, kind: PieceKind::Straight },
    TrackCell { gx: -2, gz: -5, kind: PieceKind::Straight },
    TrackCell { gx: -1, gz: -5, kind: PieceKind::Straight },
    TrackCell { gx: 0, gz: -5, kind: PieceKind::Corner },
    TrackCell { gx: 0, gz: -4, kind: PieceKind::Straight },
    TrackCell { gx: 0, gz: -3, kind: PieceKind::Straight },
    TrackCell { gx: 0, gz: -2, kind: PieceKind::Straight },
    TrackCell { gx: 0, gz: -1, kind: PieceKind::Straight },
];

#[derive(Clone, Copy, Debug)]
pub struct TrackSegment {
    pub index: usize,
    pub gx: i32,
    pub gz: i32,
    pub kind: PieceKind,
    pub s0: f32,
    pub length: f32,
    pub ax: f32,
    pub az: f32,
    pub bx: f32,
    pub bz: f32,
    pub tx: f32,
    pub tz: f32,
    pub px: f32,
    pub pz: f32,
    pub ang0: f32,
    pub dangle: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct TrackSample {
    pub x: f32,
    pub z: f32,
    pub tx: f32,
    pub tz: f32,
    pub rx: f32,
    pub rz: f32,
    pub yaw: f32,
    pub seg_idx: usize,
}

#[derive(Clone, Copy, Debug)]
pub struct TrackProjection {
    pub seg_idx: usize,
    pub s: f32,
    pub lateral: f32,
    pub tx: f32,
    pub tz: f32,
    pub rx: f32,
    pub rz: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct WallBoxSpec {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub hx: f32,
    pub hy: f32,
    pub hz: f32,
    pub yaw: f32,
}

pub struct TrackData {
    pub segments: Vec<TrackSegment>,
    pub total_length: f32,
    /// Velocidad máxima de un bot por puntos de la pista (`vlim_ns` a lo largo, cada `vlim_ds` m, por
    /// `VLIM_NLAT` laterales cada `VLIM_DLAT` m): ver `bot_speed_limit`.
    bot_vlimit: Vec<f32>,
    vlim_ns: usize,
    vlim_ds: f32,
}

/// Laterales de la tabla de velocidades de los bots: de -VLIM_LAT_MAX a +VLIM_LAT_MAX cada VLIM_DLAT m.
const VLIM_LAT_MAX: f32 = 9.0;
const VLIM_DLAT: f32 = 0.5;
const VLIM_NLAT: usize = 37;
/// Sin curva a la vista: un valor finito (la tabla se interpola) por encima de cualquier velocidad.
const VLIM_NONE: f32 = 100.0;
/// Ritmo (por metro recorrido a lo largo de la pista) al que el rumbo relativo de un humano
/// extrapolado se alinea con ella: 1/s a 81 km/h. Por metro y no por segundo porque un camión parado no
/// gira; y a lo largo porque uno atravesado (cerca de ±90°) no sabe aún hacia qué sentido acabará.
const HUMAN_YAW_RELAX_PER_M: f32 = 1.0 / 22.5;

/// Velocidad de crucero (m/s) del bot de id `id`, la que lleva en recta: entre el 80 y el 100 % de
/// `MAX_SPEED` (ritmos parecidos: con mucha diferencia, los rápidos van siempre pegados a los
/// lentos). Sale del id, mezclado, para que el cliente la conozca sin que viaje por la red. Antes era
/// aleatoria y el cliente la estimaba como la mayor velocidad que le había visto: un empujón la subía
/// para el resto de la sesión y el bot se dibujaba acelerando hacia ella y corrigiéndose cada segundo.
pub fn bot_cruise_speed(id: u16) -> f32 {
    let mut h = u32::from(id) ^ 0x9E37_79B9;
    h ^= h >> 16;
    h = h.wrapping_mul(0x85EB_CA6B);
    h ^= h >> 13;
    h = h.wrapping_mul(0xC2B2_AE35);
    h ^= h >> 16;
    MAX_SPEED * (0.80 + 0.20 * ((h & 0x00ff_ffff) as f32 / 16_777_215.0))
}

/// Pose de un camión relativa a la pista: distancia a lo largo del eje, desplazamiento lateral
/// (positivo hacia `r`), rumbo relativo a la tangente y velocidad. Sirve para extrapolar camiones
/// ajenos siguiendo las curvas: en línea recta, en una curva de 11 m de radio se salían de la pista
/// entre dos snapshots y la corrección se veía como un tirón.
#[derive(Clone, Copy, Debug, Default)]
pub struct TrackPose {
    pub s: f32,
    pub lat: f32,
    pub rel_yaw: f32,
    pub speed: f32,
    pub seg: usize,
    /// Carril que sigue un bot: el lateral de su registro. Al extrapolarlo apunta hacia él.
    pub lane: f32,
}

impl TrackData {
    pub fn build() -> Self {
        let n = ORDERED_CELLS.len();
        let mut segments = Vec::with_capacity(n);
        let mut acc = 0.0_f32;

        for i in 0..n {
            let prev = ORDERED_CELLS[(i + n - 1) % n];
            let curr = ORDERED_CELLS[i];
            let next = ORDERED_CELLS[(i + 1) % n];

            let in_dx = (curr.gx - prev.gx) as f32;
            let in_dz = (curr.gz - prev.gz) as f32;
            let out_dx = (next.gx - curr.gx) as f32;
            let out_dz = (next.gz - curr.gz) as f32;

            let cx = (curr.gx as f32 + 0.5) * TRACK_CELL_SIZE;
            let cz = (curr.gz as f32 + 0.5) * TRACK_CELL_SIZE;

            let ax = cx - in_dx * TRACK_HALF_CELL;
            let az = cz - in_dz * TRACK_HALF_CELL;
            let bx = cx + out_dx * TRACK_HALF_CELL;
            let bz = cz + out_dz * TRACK_HALF_CELL;

            if curr.kind != PieceKind::Corner {
                segments.push(TrackSegment {
                    index: i,
                    gx: curr.gx,
                    gz: curr.gz,
                    kind: curr.kind,
                    s0: acc,
                    length: TRACK_CELL_SIZE,
                    ax,
                    az,
                    bx,
                    bz,
                    tx: in_dx,
                    tz: in_dz,
                    px: 0.0,
                    pz: 0.0,
                    ang0: 0.0,
                    dangle: 0.0,
                });
                acc += TRACK_CELL_SIZE;
            } else {
                let px = ax + out_dx * TRACK_HALF_CELL;
                let pz = az + out_dz * TRACK_HALF_CELL;
                let ang0 = (az - pz).atan2(ax - px);
                let ang1 = (bz - pz).atan2(bx - px);
                let mut dangle = ang1 - ang0;
                while dangle > PI {
                    dangle -= TAU;
                }
                while dangle < -PI {
                    dangle += TAU;
                }
                let arc_len = FRAC_PI_2 * TRACK_HALF_CELL;
                segments.push(TrackSegment {
                    index: i,
                    gx: curr.gx,
                    gz: curr.gz,
                    kind: curr.kind,
                    s0: acc,
                    length: arc_len,
                    ax,
                    az,
                    bx,
                    bz,
                    tx: in_dx,
                    tz: in_dz,
                    px,
                    pz,
                    ang0,
                    dangle,
                });
                acc += arc_len;
            }
        }

        let mut track = Self {
            segments,
            total_length: acc,
            bot_vlimit: Vec::new(),
            vlim_ns: 0,
            vlim_ds: 1.0,
        };
        // Tabla de velocidades máximas de los bots, cada ~1 m (un número entero de puntos por vuelta).
        let ns = (acc.round() as usize).max(1);
        let ds = acc / ns as f32;
        let mut table = Vec::with_capacity(ns * VLIM_NLAT);
        for i in 0..ns {
            for j in 0..VLIM_NLAT {
                let lat = -VLIM_LAT_MAX + j as f32 * VLIM_DLAT;
                table.push(track.bot_speed_limit_exact(i as f32 * ds, lat).min(VLIM_NONE));
            }
        }
        track.bot_vlimit = table;
        track.vlim_ns = ns;
        track.vlim_ds = ds;
        track
    }

    /// Velocidad máxima de un bot en `s` por el lateral `lat`: la que le dejan las curvas de los
    /// próximos 28 m (en cada una, la de su aceleración lateral máxima, más lo que le da tiempo a
    /// frenar hasta ella con la deceleración planificada).
    fn bot_speed_limit_exact(&self, s: f32, lat: f32) -> f32 {
        let mut v_limit = f32::INFINITY;
        for ahead in [0.0_f32, 8.0, 16.0, 24.0] {
            let p0 = self.sample_at_distance(s + ahead, lat);
            let p1 = self.sample_at_distance(s + ahead + 4.0, lat);
            let turn_angle = normalize_angle(p1.yaw - p0.yaw).abs();
            let arc = (p1.x - p0.x).hypot(p1.z - p0.z).max(0.5);
            let k = turn_angle / arc;
            if k > 1e-3 {
                v_limit = v_limit.min((BOT_CORNER_ACCEL / k + 2.0 * BOT_BRAKE_PLAN * ahead).sqrt());
            }
        }
        v_limit
    }

    /// `bot_speed_limit_exact` interpolada en la tabla precalculada: la usan la IA de los bots en el
    /// servidor y el cliente para extrapolarlos, así que los dos frenan igual.
    pub fn bot_speed_limit(&self, s: f32, lat: f32) -> f32 {
        let fs = s.rem_euclid(self.total_length) / self.vlim_ds;
        let i0 = (fs.floor() as usize).min(self.vlim_ns - 1);
        let i1 = (i0 + 1) % self.vlim_ns;
        let ts = (fs - i0 as f32).clamp(0.0, 1.0);
        let fl = (lat.clamp(-VLIM_LAT_MAX, VLIM_LAT_MAX) + VLIM_LAT_MAX) / VLIM_DLAT;
        let j0 = (fl.floor() as usize).min(VLIM_NLAT - 2);
        let tl = (fl - j0 as f32).clamp(0.0, 1.0);
        let v = |i: usize, j: usize| self.bot_vlimit[i * VLIM_NLAT + j];
        let a = v(i0, j0) + (v(i0, j0 + 1) - v(i0, j0)) * tl;
        let b = v(i1, j0) + (v(i1, j0 + 1) - v(i1, j0)) * tl;
        a + (b - a) * ts
    }

    pub fn sample_segment(&self, seg: &TrackSegment, u: f32, lateral: f32) -> TrackSample {
        let (x, z, tx, tz) = if seg.kind != PieceKind::Corner {
            (
                seg.ax + (seg.bx - seg.ax) * u,
                seg.az + (seg.bz - seg.az) * u,
                seg.tx,
                seg.tz,
            )
        } else {
            let ang = seg.ang0 + seg.dangle * u;
            let sgn = if seg.dangle > 0.0 { 1.0 } else { -1.0 };
            (
                seg.px + ang.cos() * TRACK_HALF_CELL,
                seg.pz + ang.sin() * TRACK_HALF_CELL,
                -ang.sin() * sgn,
                ang.cos() * sgn,
            )
        };

        let rx = -tz;
        let rz = tx;
        TrackSample {
            x: x + rx * lateral,
            z: z + rz * lateral,
            tx,
            tz,
            rx,
            rz,
            yaw: tx.atan2(tz),
            seg_idx: seg.index,
        }
    }

    pub fn sample_at_distance(&self, distance: f32, lateral: f32) -> TrackSample {
        let s = distance.rem_euclid(self.total_length);
        let mut lo = 0_usize;
        let mut hi = self.segments.len() - 1;
        while lo < hi {
            let mid = (lo + hi + 1) >> 1;
            if self.segments[mid].s0 <= s {
                lo = mid;
            } else {
                hi = mid - 1;
            }
        }
        let seg = &self.segments[lo];
        let u = ((s - seg.s0) / seg.length).clamp(0.0, 1.0);
        self.sample_segment(seg, u, lateral)
    }

    fn project_onto_seg(&self, seg: &TrackSegment, x: f32, z: f32) -> (f32, f32, f32, f32, f32, f32, f32) {
        if seg.kind != PieceKind::Corner {
            let dx = x - seg.ax;
            let dz = z - seg.az;
            let along = dx * seg.tx + dz * seg.tz;
            let u = (along / seg.length).clamp(0.0, 1.0);
            let cx = seg.ax + seg.tx * (u * seg.length);
            let cz = seg.az + seg.tz * (u * seg.length);
            let ex = x - cx;
            let ez = z - cz;
            let rx = -seg.tz;
            let rz = seg.tx;
            (ex * ex + ez * ez, u, ex * rx + ez * rz, seg.tx, seg.tz, rx, rz)
        } else {
            let dx = x - seg.px;
            let dz = z - seg.pz;
            let ang = dz.atan2(dx);
            let mut rel = ang - seg.ang0;
            while rel > PI {
                rel -= TAU;
            }
            while rel < -PI {
                rel += TAU;
            }
            let u = (rel / seg.dangle).clamp(0.0, 1.0);
            let c_ang = seg.ang0 + seg.dangle * u;
            let cx = seg.px + c_ang.cos() * TRACK_HALF_CELL;
            let cz = seg.pz + c_ang.sin() * TRACK_HALF_CELL;
            let sgn = if seg.dangle > 0.0 { 1.0 } else { -1.0 };
            let tx = -c_ang.sin() * sgn;
            let tz = c_ang.cos() * sgn;
            let rx = -tz;
            let rz = tx;
            let ex = x - cx;
            let ez = z - cz;
            (ex * ex + ez * ez, u, ex * rx + ez * rz, tx, tz, rx, rz)
        }
    }

    pub fn project(&self, x: f32, z: f32, hint_seg: Option<usize>) -> TrackProjection {
        let n = self.segments.len();
        let mut best_idx = 0;
        let mut best = self.project_onto_seg(&self.segments[0], x, z);

        if let Some(h) = hint_seg {
            if h < n {
                best_idx = h;
                best = self.project_onto_seg(&self.segments[h], x, z);
                for off in [n - 2, n - 1, 1, 2] {
                    let idx = (h + off) % n;
                    let cand = self.project_onto_seg(&self.segments[idx], x, z);
                    if cand.0 < best.0 {
                        best = cand;
                        best_idx = idx;
                    }
                }
            }
        }

        if hint_seg.is_none() || best.0 > TRACK_CELL_SIZE * TRACK_CELL_SIZE {
            best_idx = 0;
            best = self.project_onto_seg(&self.segments[0], x, z);
            for i in 1..n {
                let cand = self.project_onto_seg(&self.segments[i], x, z);
                if cand.0 < best.0 {
                    best = cand;
                    best_idx = i;
                }
            }
        }

        let seg = &self.segments[best_idx];
        TrackProjection {
            seg_idx: best_idx,
            s: seg.s0 + best.1 * seg.length,
            lateral: best.2,
            tx: best.3,
            tz: best.4,
            rx: best.5,
            rz: best.6,
        }
    }

    /// Segmento que contiene la distancia `s` (en [0, total_length)), mirando primero el indicado.
    fn segment_at(&self, s: f32, hint: usize) -> usize {
        let n = self.segments.len();
        let h = hint.min(n - 1);
        for idx in [h, (h + 1) % n, (h + n - 1) % n] {
            let seg = &self.segments[idx];
            if s >= seg.s0 && s < seg.s0 + seg.length {
                return idx;
            }
        }
        let mut lo = 0_usize;
        let mut hi = n - 1;
        while lo < hi {
            let mid = (lo + hi + 1) >> 1;
            if self.segments[mid].s0 <= s {
                lo = mid;
            } else {
                hi = mid - 1;
            }
        }
        lo
    }

    /// Pose relativa a la pista de un camión en (x, z) con ese rumbo y esa velocidad.
    pub fn pose_of(&self, x: f32, z: f32, yaw: f32, speed: f32, hint: Option<usize>) -> TrackPose {
        let p = self.project(x, z, hint);
        TrackPose {
            s: p.s,
            lat: p.lateral,
            rel_yaw: normalize_angle(yaw - p.tx.atan2(p.tz)),
            speed,
            seg: p.seg_idx,
            lane: p.lateral,
        }
    }

    /// Avanza una pose `dt` segundos siguiendo la pista: la velocidad se mantiene, el desplazamiento
    /// lateral sigue el rumbo relativo y este se va alineando con la pista según avanza (los camiones
    /// tienden a seguirla), en su sentido: uno en contramano sigue en contramano. En las curvas, el eje
    /// avanza más deprisa por el lado de dentro que por el de fuera.
    pub fn advance_pose(&self, pose: &mut TrackPose, dt: f32) {
        let max_lat = WALL_HALF_WIDTH - CAR_RADIUS;
        let idx = self.segment_at(pose.s, pose.seg);
        let seg = &self.segments[idx];
        let factor = if seg.kind == PieceKind::Corner {
            let sgn = if seg.dangle > 0.0 { 1.0 } else { -1.0 };
            TRACK_HALF_CELL / (TRACK_HALF_CELL - sgn * pose.lat).max(1.0)
        } else {
            1.0
        };
        pose.s = (pose.s + pose.speed * pose.rel_yaw.cos() * factor * dt).rem_euclid(self.total_length);
        pose.lat = (pose.lat - pose.speed * pose.rel_yaw.sin() * dt).clamp(-max_lat, max_lat);
        // Antes se alineaba a ritmo fijo por segundo y siempre hacia delante: un camión parado de lado
        // (contra un muro) se dibujaba girando solo, y uno en contramano, dando la vuelta y saliéndose
        // de lado varios metros. Cerca de ±90° casi no se alinea: si no, dos registros a uno y otro
        // lado de 90° se extrapolaban hacia sentidos opuestos (a 0,5 s, 6,8 m y 71° de diferencia).
        let target = if pose.rel_yaw.abs() > FRAC_PI_2 {
            PI.copysign(pose.rel_yaw)
        } else {
            0.0
        };
        let along = (pose.speed * pose.rel_yaw.cos()).abs();
        let keep = (-HUMAN_YAW_RELAX_PER_M * along * dt).exp();
        pose.rel_yaw = normalize_angle(target + normalize_angle(pose.rel_yaw - target) * keep);
        pose.seg = self.segment_at(pose.s, idx);
    }

    /// La pose dentro de `h` segundos (en pasos de 50 ms como mucho).
    pub fn extrapolate_pose(&self, pose: &TrackPose, h: f32) -> TrackPose {
        let mut p = *pose;
        let mut left = h.max(0.0);
        while left > 1e-4 {
            let step = left.min(0.05);
            self.advance_pose(&mut p, step);
            left -= step;
        }
        p
    }

    /// Ritmo de giro (rad/s) que busca la IA de un bot en (x, z) con rumbo `yaw`, a `s` m de la
    /// salida, siguiendo su carril `lane` a `speed` m/s: persecución pura de un punto de su carril que
    /// está más lejos cuanto más rápido va, con la aceleración lateral acotada. La usan el servidor
    /// (que además limita cuánto cambia de un tick a otro) y el cliente para extrapolar los bots.
    pub fn bot_turn_target(&self, x: f32, z: f32, yaw: f32, s: f32, lane: f32, speed: f32) -> f32 {
        let look = 9.0 + speed.max(0.0) * 0.55;
        let aim = self.sample_at_distance(s + look, lane);
        let yaw_err = normalize_angle((aim.x - x).atan2(aim.z - z) - yaw);
        let curvature = 2.0 * yaw_err.sin() / look.max(1.0);
        let vv = speed.max(0.5);
        (curvature * vv).clamp(-32.0 / vv, 32.0 / vv).clamp(-3.2, 3.2)
    }

    /// Como `advance_pose`, para un bot de velocidad de crucero `cruise`, con la regla de su IA: la
    /// velocidad va hacia la de crucero o la que le dejen las curvas (con la aceleración y la frenada
    /// del servidor) y el rumbo gira hacia el punto de mira de su carril (`bot_turn_target`). A
    /// velocidad constante, un bot lejano (un registro por segundo) se dibujaba varios metros por
    /// delante al frenar antes de cada curva. Y antes su rumbo relativo se alineaba con la pista a un
    /// ritmo fijo, que en las curvas de 11 m de radio se queda muy corto: con un registro cada 0,9 s,
    /// el 2 % de los lejanos llegaba a más de 6 m de donde se dibujaba y se recolocaba de golpe (ahora,
    /// casi ninguno: medido sobre snapshots grabados del servidor).
    pub fn advance_bot_pose(&self, pose: &mut TrackPose, dt: f32, cruise: f32) {
        let max_lat = WALL_HALF_WIDTH - CAR_RADIUS;
        let mut left = dt.max(0.0);
        while left > 1e-4 {
            let step = left.min(TICK_DT);
            // Como el servidor: gira, ajusta la velocidad y avanza en línea recta con el rumbo nuevo.
            // Integrado en coordenadas de pista se separaba hasta 1,3 m en 2 s por el interior de las
            // curvas cerradas.
            let idx = self.segment_at(pose.s, pose.seg);
            let seg = &self.segments[idx];
            let u = ((pose.s - seg.s0) / seg.length).clamp(0.0, 1.0);
            let smp = self.sample_segment(seg, u, pose.lat);
            let yaw = normalize_angle(smp.yaw + pose.rel_yaw);
            let w = self.bot_turn_target(smp.x, smp.z, yaw, pose.s, pose.lane, pose.speed);
            let yaw = normalize_angle(yaw + w * step);
            let target = cruise.min(self.bot_speed_limit(pose.s, pose.lane));
            pose.speed = (pose.speed
                + (target - pose.speed).clamp(-BOT_MAX_BRAKE * step, BOT_MAX_ACCEL * step))
            .max(0.0);
            let x = smp.x + yaw.sin() * pose.speed * step;
            let z = smp.z + yaw.cos() * pose.speed * step;
            // Casi siempre sigue en el mismo tramo: una proyección en vez de las cinco de `project`.
            let c = self.project_onto_seg(seg, x, z);
            let p = if c.1 > 0.0 && c.1 < 1.0 {
                TrackProjection {
                    seg_idx: idx,
                    s: seg.s0 + c.1 * seg.length,
                    lateral: c.2,
                    tx: c.3,
                    tz: c.4,
                    rx: c.5,
                    rz: c.6,
                }
            } else {
                self.project(x, z, Some(idx))
            };
            pose.s = p.s;
            pose.lat = p.lateral.clamp(-max_lat, max_lat);
            pose.seg = p.seg_idx;
            pose.rel_yaw = normalize_angle(yaw - p.tx.atan2(p.tz));
            left -= step;
        }
    }

    pub fn extrapolate_bot_pose(&self, pose: &TrackPose, h: f32, cruise: f32) -> TrackPose {
        let mut p = *pose;
        self.advance_bot_pose(&mut p, h, cruise);
        p
    }

    /// (x, z, yaw) de una pose.
    pub fn pose_to_world(&self, pose: &TrackPose) -> (f32, f32, f32) {
        let seg = &self.segments[self.segment_at(pose.s, pose.seg)];
        let u = ((pose.s - seg.s0) / seg.length).clamp(0.0, 1.0);
        let smp = self.sample_segment(seg, u, pose.lat);
        (smp.x, smp.z, normalize_angle(smp.yaw + pose.rel_yaw))
    }

    /// Genera los colisionadores estáticos de muro para Avian 3D.
    pub fn generate_wall_boxes(&self) -> Vec<WallBoxSpec> {
        let mut walls = Vec::with_capacity(320);
        let wall_thick = 0.55_f32;
        let wall_half_h = 0.65_f32;

        for seg in &self.segments {
            let steps = if seg.kind == PieceKind::Corner { 6 } else { 2 };
            for s in 0..steps {
                let u0 = s as f32 / steps as f32;
                let u1 = (s + 1) as f32 / steps as f32;
                let umid = (u0 + u1) * 0.5;

                for side in [-1.0_f32, 1.0_f32] {
                    let lat = side * (WALL_HALF_WIDTH + wall_thick * 0.5);
                    let p0 = self.sample_segment(seg, u0, lat);
                    let p1 = self.sample_segment(seg, u1, lat);
                    let pm = self.sample_segment(seg, umid, lat);
                    let chord = ((p1.x - p0.x).hypot(p1.z - p0.z)) * 0.5 + 0.12;

                    walls.push(WallBoxSpec {
                        x: pm.x,
                        y: wall_half_h,
                        z: pm.z,
                        hx: wall_thick * 0.5,
                        hy: wall_half_h,
                        hz: chord,
                        yaw: pm.yaw,
                    });
                }
            }
        }
        walls
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constants::MAX_SPEED;

    /// La tabla interpolada da casi lo mismo que el cálculo exacto donde la curva limita al bot.
    #[test]
    fn tabla_de_velocidades_de_bots_cerca_de_la_exacta() {
        let t = TrackData::build();
        let mut diffs = Vec::new();
        let mut s = 0.0;
        while s < t.total_length {
            for lat in [-8.6_f32, -6.0, -2.3, 0.0, 1.7, 5.0, 8.6] {
                let a = t.bot_speed_limit(s, lat);
                let b = t.bot_speed_limit_exact(s, lat).min(VLIM_NONE);
                if a.min(b) < MAX_SPEED {
                    diffs.push((a - b).abs());
                }
            }
            s += 0.37;
        }
        diffs.sort_by(|a, b| a.total_cmp(b));
        let p99 = diffs[(diffs.len() as f32 * 0.99) as usize];
        let mean = diffs.iter().sum::<f32>() / diffs.len() as f32;
        println!("puntos {} media {mean:.3} p99 {p99:.3} m/s", diffs.len());
        assert!(mean < 0.2 && p99 < 1.5, "media {mean} p99 {p99}");
    }

    /// Un bot extrapolado frena antes de una curva cerrada y no se sale de los límites de velocidad.
    #[test]
    fn bot_extrapolado_frena_en_las_curvas() {
        let t = TrackData::build();
        let mut min_v = f32::INFINITY;
        let mut p = TrackPose { s: 0.0, lat: 7.5, rel_yaw: 0.0, speed: 22.0, seg: 0, lane: 7.5 };
        for _ in 0..400 {
            t.advance_bot_pose(&mut p, 0.05, 22.0);
            min_v = min_v.min(p.speed);
            assert!(p.speed >= 0.0 && p.speed <= 22.0 + 1e-3);
        }
        // Por el exterior o el interior de alguna curva tiene que haber frenado.
        assert!(min_v < 20.0, "nunca frenó: {min_v}");
    }

    /// Un bot extrapolado sigue la regla de la IA del servidor: dibujado frame a frame (60 Hz) va casi
    /// por donde el servidor lo mueve tick a tick (20 Hz), y da la vuelta entera sin salirse de la
    /// calzada ni pararse.
    #[test]
    fn bot_extrapolado_sigue_su_carril() {
        let t = TrackData::build();
        let cruise = 21.0;
        let max_lat = WALL_HALF_WIDTH - CAR_RADIUS;
        let mut worst = 0.0_f32;
        for lane in [-6.5_f32, -3.0, 0.0, 2.5, 6.5] {
            let a = t.sample_at_distance(3.0, lane);
            let mut tick = t.pose_of(a.x, a.z, a.yaw, 18.0, None);
            let mut frame = tick;
            let mut dist = 0.0;
            for k in 1..=2000 {
                let s0 = tick.s;
                t.advance_bot_pose(&mut tick, TICK_DT, cruise);
                for _ in 0..3 {
                    t.advance_bot_pose(&mut frame, TICK_DT / 3.0, cruise);
                }
                dist += (tick.s - s0).rem_euclid(t.total_length);
                let (x0, z0, _) = t.pose_to_world(&tick);
                let (x1, z1, _) = t.pose_to_world(&frame);
                worst = worst.max((x0 - x1).hypot(z0 - z1));
                assert!(tick.lat.abs() <= max_lat && tick.speed > 5.0, "carril {lane} tick {k}: {tick:?}");
                // Cada 2 s (más de lo que se extrapola al dibujar), los dos parten otra vez del mismo sitio.
                if k % 40 == 0 {
                    frame = tick;
                }
            }
            // 100 s a más de 5 m/s: varias vueltas.
            assert!(dist > 2.0 * t.total_length, "carril {lane}: {dist} m");
        }
        println!("60 Hz frente a 20 Hz: {worst:.2} m en 2 s");
        assert!(worst < 0.6, "{worst}");
    }

    /// Un camión parado de lado no gira al extrapolarlo, y uno en contramano sigue en contramano y
    /// por su carril.
    #[test]
    fn extrapolar_parado_o_en_contramano() {
        let t = TrackData::build();
        let s = t.segments[2].s0 + 5.0;
        let parado = TrackPose { s, lat: 8.0, rel_yaw: FRAC_PI_2, speed: 0.0, seg: 2, lane: 8.0 };
        let p = t.extrapolate_pose(&parado, 0.25);
        assert!((p.rel_yaw - FRAC_PI_2).abs() < 1e-4 && (p.lat - 8.0).abs() < 1e-4, "{p:?}");

        let contra = TrackPose { s, lat: 2.0, rel_yaw: 170_f32.to_radians(), speed: 22.5, seg: 2, lane: 2.0 };
        let p = t.extrapolate_pose(&contra, 0.25);
        let off = normalize_angle(p.rel_yaw - contra.rel_yaw).to_degrees();
        // Sin ningún giro, en 0,25 s se desplazaría 0,98 m de lado (v·sen 10°·t).
        println!("contramano: rumbo {:.1}° ({off:+.1}°), lateral {:.2} m", p.rel_yaw.to_degrees(), p.lat);
        assert!(p.rel_yaw.abs() > 170_f32.to_radians() && off.abs() < 5.0, "{p:?}");
        assert!(p.lat < 2.0 && p.lat > 0.9, "{p:?}");
    }

    /// Dos registros de un humano que da la vuelta, a 89,5° y 90,5° de la pista, se extrapolan casi al
    /// mismo sitio: no hay un salto al cruzar los 90°.
    #[test]
    fn extrapolar_cruzando_90_grados() {
        let t = TrackData::build();
        let s = t.segments[2].s0 + 5.0;
        let at = |deg: f32| {
            let p = TrackPose { s, lat: 0.0, rel_yaw: deg.to_radians(), speed: 22.5, seg: 2, lane: 0.0 };
            let e = t.extrapolate_pose(&p, 0.5);
            let (x, z, yaw) = t.pose_to_world(&e);
            (x, z, yaw)
        };
        let (a, b) = (at(89.5), at(90.5));
        let (d, dyaw) = ((a.0 - b.0).hypot(a.1 - b.1), normalize_angle(a.2 - b.2).abs().to_degrees());
        println!("89,5° frente a 90,5° a 0,5 s: {d:.2} m, {dyaw:.1}°");
        assert!(d < 0.5 && dyaw < 5.0, "{d} m {dyaw}°");
    }

    /// La velocidad de crucero de los bots es fija por id y queda entre el 80 y el 100 % de la máxima,
    /// repartida (no por tramos de ids).
    #[test]
    fn crucero_de_los_bots() {
        let v: Vec<f32> = (1..1536).map(|id| bot_cruise_speed(id as u16)).collect();
        assert!(v.iter().all(|&c| (MAX_SPEED * 0.8 - 1e-3..=MAX_SPEED + 1e-3).contains(&c)));
        assert_eq!(bot_cruise_speed(77), bot_cruise_speed(77));
        let mean = v.iter().sum::<f32>() / v.len() as f32 / MAX_SPEED;
        let low = v.iter().filter(|&&c| c < MAX_SPEED * 0.85).count() as f32 / v.len() as f32;
        println!("media {mean:.3}, por debajo del 85 %: {low:.3}");
        assert!((mean - 0.9).abs() < 0.01 && (low - 0.25).abs() < 0.04);
    }
}
