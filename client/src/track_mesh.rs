use bevy::asset::RenderAssetUsages;
use bevy::prelude::*;
use bevy::render::mesh::{Indices, PrimitiveTopology};

use shared::constants::{ROAD_HALF_WIDTH, TRACK_CELL_SIZE, WALL_HALF_WIDTH};
use shared::track::{PieceKind, TrackData, ORDERED_CELLS};

struct RibbonBuilder {
    pos: Vec<[f32; 3]>,
    norm: Vec<[f32; 3]>,
    uv: Vec<[f32; 2]>,
    idx: Vec<u32>,
}

impl RibbonBuilder {
    fn new() -> Self {
        Self {
            pos: Vec::new(),
            norm: Vec::new(),
            uv: Vec::new(),
            idx: Vec::new(),
        }
    }

    fn add_quad(&mut self, a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3], n: [f32; 3]) {
        let base = self.pos.len() as u32;
        self.pos.extend_from_slice(&[a, b, c, d]);
        self.norm.extend_from_slice(&[n, n, n, n]);
        self.uv
            .extend_from_slice(&[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]);
        self.idx
            .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }

    fn add_box(&mut self, cx: f32, cy: f32, cz: f32, w: f32, h: f32, d: f32, yaw: f32) {
        let hw = w * 0.5;
        let hh = h * 0.5;
        let hd = d * 0.5;
        let cos = yaw.cos();
        let sin = yaw.sin();

        let xf = |lx: f32, ly: f32, lz: f32| -> [f32; 3] {
            [cx + lx * cos + lz * sin, cy + ly, cz - lx * sin + lz * cos]
        };
        let nf = |nx: f32, ny: f32, nz: f32| -> [f32; 3] {
            [nx * cos + nz * sin, ny, -nx * sin + nz * cos]
        };

        let p000 = xf(-hw, -hh, -hd);
        let p100 = xf(hw, -hh, -hd);
        let p101 = xf(hw, -hh, hd);
        let p001 = xf(-hw, -hh, hd);
        let p010 = xf(-hw, hh, -hd);
        let p110 = xf(hw, hh, -hd);
        let p111 = xf(hw, hh, hd);
        let p011 = xf(-hw, hh, hd);

        self.add_quad(p011, p111, p110, p010, [0.0, 1.0, 0.0]);
        self.add_quad(p001, p101, p111, p011, nf(0.0, 0.0, 1.0));
        self.add_quad(p100, p000, p010, p110, nf(0.0, 0.0, -1.0));
        self.add_quad(p101, p100, p110, p111, nf(1.0, 0.0, 0.0));
        self.add_quad(p000, p001, p011, p010, nf(-1.0, 0.0, 0.0));
    }

    fn into_mesh(self) -> Mesh {
        Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
            .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, self.pos)
            .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, self.norm)
            .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, self.uv)
            .with_inserted_indices(Indices::U32(self.idx))
    }
}

/// Construye todo el circuito y el bosque perimetral en solo 4 mallas continuas estáticas
/// (evita solapamientos/Z-fighting en las curvas de 90°).
pub fn spawn_continuous_track(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    track: &TrackData,
) {
    let mut asphalt = RibbonBuilder::new();
    let mut curb_red = RibbonBuilder::new();
    let mut curb_white = RibbonBuilder::new();
    let mut forest_green = RibbonBuilder::new();
    let mut forest_trunk = RibbonBuilder::new();

    let road_y = 0.02_f32;
    let curb_w = 0.88_f32;
    let curb_h = 0.28_f32;
    let wall_h = 0.92_f32;
    let wall_w = 0.48_f32;

    for seg in &track.segments {
        let steps = if seg.kind == PieceKind::Corner { 10 } else { 4 };
        for s in 0..steps {
            let u0 = s as f32 / steps as f32;
            let u1 = (s + 1) as f32 / steps as f32;

            let a_l = track.sample_segment(seg, u0, -ROAD_HALF_WIDTH);
            let a_r = track.sample_segment(seg, u0, ROAD_HALF_WIDTH);
            let b_r = track.sample_segment(seg, u1, ROAD_HALF_WIDTH);
            let b_l = track.sample_segment(seg, u1, -ROAD_HALF_WIDTH);

            asphalt.add_quad(
                [a_l.x, road_y, a_l.z],
                [a_r.x, road_y, a_r.z],
                [b_r.x, road_y, b_r.z],
                [b_l.x, road_y, b_l.z],
                [0.0, 1.0, 0.0],
            );

            // Líneas discontinuas de carril
            if s % 2 == 0 && seg.kind != PieceKind::Finish {
                for lane in [-3.1_f32, 3.1_f32] {
                    let m0l = track.sample_segment(seg, u0 + 0.05, lane - 0.14);
                    let m0r = track.sample_segment(seg, u0 + 0.05, lane + 0.14);
                    let m1r = track.sample_segment(seg, u1 - 0.05, lane + 0.14);
                    let m1l = track.sample_segment(seg, u1 - 0.05, lane - 0.14);
                    curb_white.add_quad(
                        [m0l.x, road_y + 0.015, m0l.z],
                        [m0r.x, road_y + 0.015, m0r.z],
                        [m1r.x, road_y + 0.015, m1r.z],
                        [m1l.x, road_y + 0.015, m1l.z],
                        [0.0, 1.0, 0.0],
                    );
                }
            }

            let target = if (seg.index * 4 + s) % 2 == 0 {
                &mut curb_red
            } else {
                &mut curb_white
            };

            for side in [-1.0_f32, 1.0_f32] {
                let c0i = track.sample_segment(seg, u0, side * ROAD_HALF_WIDTH);
                let c0o = track.sample_segment(seg, u0, side * (ROAD_HALF_WIDTH + curb_w));
                let c1i = track.sample_segment(seg, u1, side * ROAD_HALF_WIDTH);
                let c1o = track.sample_segment(seg, u1, side * (ROAD_HALF_WIDTH + curb_w));

                let w0i = track.sample_segment(seg, u0, side * WALL_HALF_WIDTH);
                let w0o = track.sample_segment(seg, u0, side * (WALL_HALF_WIDTH + wall_w));
                let w1i = track.sample_segment(seg, u1, side * WALL_HALF_WIDTH);
                let w1o = track.sample_segment(seg, u1, side * (WALL_HALF_WIDTH + wall_w));

                if side > 0.0 {
                    target.add_quad(
                        [c0i.x, curb_h, c0i.z],
                        [c0o.x, curb_h, c0o.z],
                        [c1o.x, curb_h, c1o.z],
                        [c1i.x, curb_h, c1i.z],
                        [0.0, 1.0, 0.0],
                    );
                    target.add_quad(
                        [w0i.x, wall_h, w0i.z],
                        [w0o.x, wall_h, w0o.z],
                        [w1o.x, wall_h, w1o.z],
                        [w1i.x, wall_h, w1i.z],
                        [0.0, 1.0, 0.0],
                    );
                    target.add_quad(
                        [w0i.x, 0.0, w0i.z],
                        [w0i.x, wall_h, w0i.z],
                        [w1i.x, wall_h, w1i.z],
                        [w1i.x, 0.0, w1i.z],
                        [-c0i.rx, 0.0, -c0i.rz],
                    );
                } else {
                    target.add_quad(
                        [c0o.x, curb_h, c0o.z],
                        [c0i.x, curb_h, c0i.z],
                        [c1i.x, curb_h, c1i.z],
                        [c1o.x, curb_h, c1o.z],
                        [0.0, 1.0, 0.0],
                    );
                    target.add_quad(
                        [w0o.x, wall_h, w0o.z],
                        [w0i.x, wall_h, w0i.z],
                        [w1i.x, wall_h, w1i.z],
                        [w1o.x, wall_h, w1o.z],
                        [0.0, 1.0, 0.0],
                    );
                    target.add_quad(
                        [w1i.x, 0.0, w1i.z],
                        [w1i.x, wall_h, w1i.z],
                        [w0i.x, wall_h, w0i.z],
                        [w0i.x, 0.0, w0i.z],
                        [c0i.rx, 0.0, c0i.rz],
                    );
                }
            }
        }
    }

    // Pórtico de salida / meta en la celda (0, 0)
    let start = track.sample_at_distance(0.0, 0.0);
    curb_white.add_box(start.x, 0.04, start.z, ROAD_HALF_WIDTH * 2.0, 0.05, 2.2, 0.0);
    curb_white.add_box(start.x - WALL_HALF_WIDTH - 0.7, 3.8, start.z, 1.1, 7.6, 1.1, 0.0);
    curb_white.add_box(start.x + WALL_HALF_WIDTH + 0.7, 3.8, start.z, 1.1, 7.6, 1.1, 0.0);
    curb_red.add_box(start.x, 7.3, start.z, (WALL_HALF_WIDTH + 1.3) * 2.0, 1.6, 1.3, 0.0);

    // Bosque fusionado en una única malla estática
    for gz in -7..=6 {
        for gx in -8..=2 {
            let occupied = ORDERED_CELLS.iter().any(|c| c.gx == gx && c.gz == gz);
            if occupied || ((gx + gz) & 1) != 0 {
                continue;
            }
            let tx = (gx as f32 + 0.5) * TRACK_CELL_SIZE;
            let tz = (gz as f32 + 0.5) * TRACK_CELL_SIZE;
            forest_trunk.add_box(tx, 1.1, tz, 0.72, 2.2, 0.72, 0.0);
            forest_green.add_box(tx, 3.6, tz, 3.1, 3.4, 3.1, 0.4);
            forest_green.add_box(tx, 5.8, tz, 2.1, 2.6, 2.1, 0.9);
        }
    }

    let spawn_static = |commands: &mut Commands,
                        meshes: &mut Assets<Mesh>,
                        materials: &mut Assets<StandardMaterial>,
                        builder: RibbonBuilder,
                        color: Color,
                        roughness: f32| {
        commands.spawn((
            Mesh3d(meshes.add(builder.into_mesh())),
            MeshMaterial3d(materials.add(StandardMaterial {
                base_color: color,
                perceptual_roughness: roughness,
                metallic: 0.04,
                ..default()
            })),
        ));
    };

    spawn_static(commands, meshes, materials, asphalt, Color::srgb(0.20, 0.23, 0.27), 0.88);
    spawn_static(commands, meshes, materials, curb_red, Color::srgb(0.90, 0.22, 0.21), 0.52);
    spawn_static(commands, meshes, materials, curb_white, Color::srgb(0.96, 0.97, 0.98), 0.48);
    spawn_static(commands, meshes, materials, forest_green, Color::srgb(0.17, 0.44, 0.22), 0.85);
    spawn_static(commands, meshes, materials, forest_trunk, Color::srgb(0.42, 0.26, 0.14), 0.90);
}
