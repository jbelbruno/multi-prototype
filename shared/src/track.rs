use std::f32::consts::{FRAC_PI_2, PI, TAU};

use crate::constants::{TRACK_CELL_SIZE, TRACK_HALF_CELL, WALL_HALF_WIDTH};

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

        Self {
            segments,
            total_length: acc,
        }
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
