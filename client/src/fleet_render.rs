use bevy::asset::RenderAssetUsages;
use bevy::pbr::NotShadowCaster;
use bevy::prelude::*;
use bevy::reflect::TypePath;
use bevy::render::mesh::{Indices, PrimitiveTopology};
use bevy::render::render_resource::{AsBindGroup, ShaderRef};
use bevy::render::storage::ShaderStorageBuffer;
use bevy::render::view::NoFrustumCulling;

use shared::constants::MAX_RENDER_TRUCKS;

#[derive(Asset, TypePath, AsBindGroup, Debug, Clone)]
pub struct TruckFleetMaterial {
    #[storage(0, read_only)]
    pub trucks: Handle<ShaderStorageBuffer>,
}

impl Material for TruckFleetMaterial {
    fn vertex_shader() -> ShaderRef {
        // También se incluye `shaders/truck_fleet.wesl` en `assets/shaders/` por si activas
        // el cargador modular WESL nativo en Bevy 0.20 (`shader_format_wesl`).
        "shaders/truck_fleet.wgsl".into()
    }

    fn fragment_shader() -> ShaderRef {
        "shaders/truck_fleet.wgsl".into()
    }
}

#[derive(Resource)]
pub struct FleetGpuHandle {
    pub storage_buffer: Handle<ShaderStorageBuffer>,
    /// Material que enlaza el buffer: hay que marcarlo como modificado tras cada `set_data`
    /// (ver `update_gpu_fleet_buffer_system` en main.rs).
    pub material: Handle<TruckFleetMaterial>,
    pub cpu_mirror: Vec<Vec4>,
}

struct TemplatePart {
    cx: f32,
    cy: f32,
    cz: f32,
    w: f32,
    h: f32,
    d: f32,
    part_id: f32,
}

const UNIFIED_TRUCK_PARTS: &[TemplatePart] = &[
    // 0: Carrocería pintada (chasis + cabina unificados, 0 entidades hijas)
    TemplatePart { cx: 0.0, cy: 0.45, cz: 0.0, w: 1.14, h: 0.38, d: 2.24, part_id: 0.0 },
    TemplatePart { cx: 0.0, cy: 0.82, cz: 0.14, w: 0.95, h: 0.36, d: 0.94, part_id: 0.0 },
    // 1: Franja deportiva sobre capó y techo
    TemplatePart { cx: 0.0, cy: 0.645, cz: 0.82, w: 0.34, h: 0.02, d: 0.72, part_id: 1.0 },
    TemplatePart { cx: 0.0, cy: 1.005, cz: 0.14, w: 0.34, h: 0.02, d: 0.90, part_id: 1.0 },
    // 2: Parabrisas y luneta oscuros
    TemplatePart { cx: 0.0, cy: 0.83, cz: 0.62, w: 0.84, h: 0.24, d: 0.05, part_id: 2.0 },
    TemplatePart { cx: 0.0, cy: 0.83, cz: -0.34, w: 0.84, h: 0.22, d: 0.05, part_id: 2.0 },
    // 3: 4 Ruedas integradas en la misma malla
    TemplatePart { cx: 0.61, cy: 0.22, cz: 0.68, w: 0.24, h: 0.44, d: 0.44, part_id: 3.0 },
    TemplatePart { cx: -0.61, cy: 0.22, cz: 0.68, w: 0.24, h: 0.44, d: 0.44, part_id: 3.0 },
    TemplatePart { cx: 0.61, cy: 0.22, cz: -0.68, w: 0.24, h: 0.44, d: 0.44, part_id: 3.0 },
    TemplatePart { cx: -0.61, cy: 0.22, cz: -0.68, w: 0.24, h: 0.44, d: 0.44, part_id: 3.0 },
    // 4 & 5: Faros delanteros y luces de freno
    TemplatePart { cx: -0.36, cy: 0.50, cz: 1.13, w: 0.22, h: 0.11, d: 0.04, part_id: 4.0 },
    TemplatePart { cx: 0.36, cy: 0.50, cz: 1.13, w: 0.22, h: 0.11, d: 0.04, part_id: 4.0 },
    TemplatePart { cx: -0.36, cy: 0.50, cz: -1.13, w: 0.22, h: 0.11, d: 0.04, part_id: 5.0 },
    TemplatePart { cx: 0.36, cy: 0.50, cz: -1.13, w: 0.22, h: 0.11, d: 0.04, part_id: 5.0 },
];

fn build_fleet_megamesh() -> Mesh {
    let quads_per_truck = UNIFIED_TRUCK_PARTS.len() * 5; // 5 caras visibles por caja
    let total_verts = MAX_RENDER_TRUCKS * quads_per_truck * 4;
    let total_indices = MAX_RENDER_TRUCKS * quads_per_truck * 6;

    let mut pos = Vec::with_capacity(total_verts);
    let mut norm = Vec::with_capacity(total_verts);
    let mut slot_part = Vec::with_capacity(total_verts);
    let mut indices = Vec::with_capacity(total_indices);

    let mut push_quad = |a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3], n: [f32; 3], sp: [f32; 2]| {
        let base = pos.len() as u32;
        pos.extend_from_slice(&[a, b, c, d]);
        norm.extend_from_slice(&[n, n, n, n]);
        slot_part.extend_from_slice(&[sp, sp, sp, sp]);
        indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    };

    for slot in 0..MAX_RENDER_TRUCKS {
        let s_f = slot as f32;
        for p in UNIFIED_TRUCK_PARTS {
            let x0 = p.cx - p.w * 0.5;
            let x1 = p.cx + p.w * 0.5;
            let y0 = p.cy - p.h * 0.5;
            let y1 = p.cy + p.h * 0.5;
            let z0 = p.cz - p.d * 0.5;
            let z1 = p.cz + p.d * 0.5;
            let sp = [s_f, p.part_id];

            push_quad([x0, y1, z1], [x1, y1, z1], [x1, y1, z0], [x0, y1, z0], [0.0, 1.0, 0.0], sp);
            push_quad([x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1], [0.0, 0.0, 1.0], sp);
            push_quad([x1, y0, z0], [x0, y0, z0], [x0, y1, z0], [x1, y1, z0], [0.0, 0.0, -1.0], sp);
            push_quad([x1, y0, z1], [x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [1.0, 0.0, 0.0], sp);
            push_quad([x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [x0, y1, z0], [-1.0, 0.0, 0.0], sp);
        }
    }

    Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, pos)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, norm)
        .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, slot_part)
        .with_inserted_indices(Indices::U32(indices))
}

pub fn spawn_gpu_fleet_entity(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    fleet_materials: &mut Assets<TruckFleetMaterial>,
    storage_buffers: &mut Assets<ShaderStorageBuffer>,
) {
    let cpu_mirror = vec![Vec4::ZERO; MAX_RENDER_TRUCKS];
    let storage_handle = storage_buffers.add(ShaderStorageBuffer::from(cpu_mirror.clone()));

    let mat_handle = fleet_materials.add(TruckFleetMaterial {
        trucks: storage_handle.clone(),
    });
    let mesh_handle = meshes.add(build_fleet_megamesh());

    // Una única entidad en Bevy para los 1.536 camiones; el Frustum Culling individual ocurre en el shader
    commands.spawn((
        Mesh3d(mesh_handle),
        MeshMaterial3d(mat_handle.clone()),
        Transform::IDENTITY,
        NoFrustumCulling,
        // La pasada de sombras usa el vertex shader por defecto, que no lee el storage buffer:
        // dibujaría los 1.536 camiones apilados en el origen en cada cascada.
        NotShadowCaster,
    ));

    commands.insert_resource(FleetGpuHandle {
        storage_buffer: storage_handle,
        material: mat_handle,
        cpu_mirror,
    });
}
