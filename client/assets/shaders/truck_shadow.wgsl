// Sombra difusa bajo cada camión de la flota: un quad por camión, orientado con su rumbo y desplazado
// según el sol del shader de la flota, que se oscurece hacia el centro. Lee el mismo buffer que
// `truck_fleet.wgsl`.

#import bevy_pbr::view_transformations::position_world_to_clip

@group(2) @binding(0)
var<storage, read> trucks: array<vec4<f32>, 3072>;

struct Vertex {
    @location(0) corner: vec3<f32>,
    @location(2) slot: vec2<f32>,
};

struct VertexOutput {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vertex(v: Vertex) -> VertexOutput {
    var out: VertexOutput;
    let inst = trucks[u32(v.slot.x + 0.5)];
    out.uv = v.corner.xz;

    // Inactivo o fuera de cámara: triángulo degenerado.
    if (i32(inst.w + 0.5) <= 0) {
        out.clip_position = vec4<f32>(2.0, 2.0, 2.0, 0.0);
        return out;
    }
    let center_clip = position_world_to_clip(vec3<f32>(inst.x, 0.0, inst.y));
    let margin = 4.5;
    if (center_clip.w <= -margin
        || abs(center_clip.x) > center_clip.w + margin
        || abs(center_clip.y) > center_clip.w + margin)
    {
        out.clip_position = vec4<f32>(2.0, 2.0, 2.0, 0.0);
        return out;
    }

    // Medio ancho y medio largo algo mayores que la carrocería (1,14 x 2,24 m).
    let lx = v.corner.x * 0.82;
    let lz = v.corner.z * 1.42;
    let c = cos(inst.z);
    let s = sin(inst.z);
    // El sol (0.48, 0.78, -0.40) proyecta la sombra hacia -x y +z.
    let wx = inst.x + lx * c + lz * s - 0.22;
    let wz = inst.y - lx * s + lz * c + 0.18;
    // Por encima del asfalto (0,02) y de las líneas pintadas (0,035).
    out.clip_position = position_world_to_clip(vec3<f32>(wx, 0.045, wz));
    return out;
}

@fragment
fn fragment(in: VertexOutput) -> @location(0) vec4<f32> {
    let d = length(in.uv);
    let a = 0.42 * (1.0 - smoothstep(0.45, 1.0, d));
    return vec4<f32>(0.02, 0.03, 0.05, a);
}
