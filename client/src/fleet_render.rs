use bevy::asset::RenderAssetUsages;
use bevy::pbr::{NotShadowCaster, NotShadowReceiver};
use bevy::prelude::*;
use bevy::reflect::TypePath;
use bevy::render::extract_resource::{ExtractResource, ExtractResourcePlugin};
use bevy::render::mesh::{Indices, PrimitiveTopology};
use bevy::render::render_asset::RenderAssets;
use bevy::render::render_resource::{AsBindGroup, BufferUsages, ShaderRef};
use bevy::render::renderer::RenderQueue;
use bevy::render::storage::{GpuShaderStorageBuffer, ShaderStorageBuffer};
use bevy::render::view::NoFrustumCulling;
use bevy::render::{Render, RenderApp, RenderSet};

use shared::constants::MAX_RENDER_TRUCKS;

/// Materiales de la flota, la subida del buffer al render world y la sombra de cada camión.
pub struct FleetRenderPlugin;

impl Plugin for FleetRenderPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins((
            MaterialPlugin::<TruckFleetMaterial>::default(),
            MaterialPlugin::<FleetShadowMaterial>::default(),
            ExtractResourcePlugin::<FleetGpuHandle>::default(),
        ));
        if let Some(render_app) = app.get_sub_app_mut(RenderApp) {
            render_app.add_systems(Render, upload_fleet_buffer.in_set(RenderSet::PrepareResources));
        }
    }
}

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

/// Sombra difusa bajo cada camión: un quad por camión que lee el mismo buffer que la flota. La
/// pasada de sombras de Bevy no sirve aquí (su vertex shader no lee el buffer) y sin nada debajo los
/// camiones parecían flotar sobre el asfalto.
#[derive(Asset, TypePath, AsBindGroup, Debug, Clone)]
pub struct FleetShadowMaterial {
    #[storage(0, read_only)]
    pub trucks: Handle<ShaderStorageBuffer>,
}

impl Material for FleetShadowMaterial {
    fn vertex_shader() -> ShaderRef {
        "shaders/truck_shadow.wgsl".into()
    }

    fn fragment_shader() -> ShaderRef {
        "shaders/truck_shadow.wgsl".into()
    }

    fn alpha_mode(&self) -> AlphaMode {
        AlphaMode::Blend
    }
}

/// Datos de la flota para la GPU. Se copia al render world en cada frame y `upload_fleet_buffer` los
/// escribe en el mismo buffer de GPU, que se crea una sola vez.
///
/// Antes se llamaba a `set_data` en cada frame: Bevy creaba un buffer nuevo y volvía a preparar el
/// material, sin orden entre ambas cosas, así que según la build la flota se dibujaba con los datos
/// del frame anterior mientras la cámara ya iba por el actual (temblor de unos píxeles en cada frame
/// irregular), además de dejar decenas de buffers huérfanos por segundo.
#[derive(Resource, Clone, ExtractResource)]
pub struct FleetGpuHandle {
    pub storage_buffer: Handle<ShaderStorageBuffer>,
    /// `(x, z, yaw, paleta)` de cada camión; paleta 0 = inactivo.
    pub cpu_mirror: Vec<Vec4>,
    /// `(alabeo, cabeceo, giro de las ruedas delanteras, luz de freno)` de cada camión.
    pub cpu_extra: Vec<Vec4>,
}

fn upload_fleet_buffer(
    fleet: Option<Res<FleetGpuHandle>>,
    buffers: Res<RenderAssets<GpuShaderStorageBuffer>>,
    queue: Res<RenderQueue>,
) {
    let Some(fleet) = fleet else {
        return;
    };
    let Some(gpu) = buffers.get(&fleet.storage_buffer) else {
        return;
    };
    // `write_buffer` queda ordenado antes del submit de este frame: la flota siempre se dibuja con
    // los datos del mismo frame que la cámara.
    queue.write_buffer(&gpu.buffer, 0, bytemuck::cast_slice(&fleet.cpu_mirror));
    queue.write_buffer(
        &gpu.buffer,
        (MAX_RENDER_TRUCKS * std::mem::size_of::<Vec4>()) as u64,
        bytemuck::cast_slice(&fleet.cpu_extra),
    );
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
    // 6: Ruedas delanteras (giran con la dirección); 3: traseras
    TemplatePart { cx: 0.61, cy: 0.22, cz: 0.68, w: 0.24, h: 0.44, d: 0.44, part_id: 6.0 },
    TemplatePart { cx: -0.61, cy: 0.22, cz: 0.68, w: 0.24, h: 0.44, d: 0.44, part_id: 6.0 },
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

/// Un quad por camión, con las esquinas en ±1 (el shader lo orienta y lo escala) y el slot en UV0.
fn build_shadow_mesh() -> Mesh {
    let mut pos = Vec::with_capacity(MAX_RENDER_TRUCKS * 4);
    let mut norm = Vec::with_capacity(MAX_RENDER_TRUCKS * 4);
    let mut slot = Vec::with_capacity(MAX_RENDER_TRUCKS * 4);
    let mut indices = Vec::with_capacity(MAX_RENDER_TRUCKS * 6);
    for s in 0..MAX_RENDER_TRUCKS {
        let base = pos.len() as u32;
        // Orden antihorario visto desde arriba (+Y), como las caras superiores de la flota.
        pos.extend_from_slice(&[[-1.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 0.0, -1.0], [-1.0, 0.0, -1.0]]);
        norm.extend_from_slice(&[[0.0, 1.0, 0.0]; 4]);
        slot.extend_from_slice(&[[s as f32, 0.0]; 4]);
        indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }
    Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, pos)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, norm)
        .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, slot)
        .with_inserted_indices(Indices::U32(indices))
}

pub fn spawn_gpu_fleet_entity(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    fleet_materials: &mut Assets<TruckFleetMaterial>,
    shadow_materials: &mut Assets<FleetShadowMaterial>,
    storage_buffers: &mut Assets<ShaderStorageBuffer>,
) {
    let cpu_mirror = vec![Vec4::ZERO; MAX_RENDER_TRUCKS];
    let cpu_extra = vec![Vec4::ZERO; MAX_RENDER_TRUCKS];
    let mut initial = cpu_mirror.clone();
    initial.extend_from_slice(&cpu_extra);
    let mut storage = ShaderStorageBuffer::from(initial);
    // Por defecto solo es STORAGE: sin COPY_DST no se puede escribir con `write_buffer`.
    storage.buffer_description.usage |= BufferUsages::COPY_DST;
    let storage_handle = storage_buffers.add(storage);

    let mat_handle = fleet_materials.add(TruckFleetMaterial {
        trucks: storage_handle.clone(),
    });
    let mesh_handle = meshes.add(build_fleet_megamesh());

    // Una única entidad en Bevy para los 1.536 camiones; el Frustum Culling individual ocurre en el shader
    commands.spawn((
        Mesh3d(mesh_handle),
        MeshMaterial3d(mat_handle),
        Transform::IDENTITY,
        NoFrustumCulling,
        // La pasada de sombras usa el vertex shader por defecto, que no lee el storage buffer:
        // dibujaría los 1.536 camiones apilados en el origen en cada cascada.
        NotShadowCaster,
    ));

    commands.spawn((
        Mesh3d(meshes.add(build_shadow_mesh())),
        MeshMaterial3d(shadow_materials.add(FleetShadowMaterial {
            trucks: storage_handle.clone(),
        })),
        Transform::IDENTITY,
        NoFrustumCulling,
        NotShadowCaster,
        NotShadowReceiver,
    ));

    commands.insert_resource(FleetGpuHandle {
        storage_buffer: storage_handle,
        cpu_mirror,
        cpu_extra,
    });
}
