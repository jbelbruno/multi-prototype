// Renderizador GPU-Driven de flota completa (hasta 1.536 camiones en 1 ÚNICO DRAW CALL).
// Lee de un `ShaderStorageBuffer` de 48 KB, por camión, `(x, z, yaw, palette_meta)` en `trucks[slot]` y
// `(alabeo, cabeceo, giro de las ruedas delanteras, luz de freno)` en `trucks[1536 + slot]`.
// Descarta en vértices los camiones inactivos o fuera de cámara (Frustum Culling en GPU)
// e ilumina carrocería, franja deportiva, cristales, neumáticos y faros sin tocar `Transform` en CPU.

import bevy_pbr::view_transformations::position_world_to_clip;

const MAX_TRUCKS: u32 = 1536u;

@group(#{MATERIAL_BIND_GROUP}) @binding(0)
var<storage, read> trucks: array<vec4<f32>, 3072>;

struct Vertex {
    @location(0) local_pos: vec3<f32>,
    @location(1) local_normal: vec3<f32>,
    @location(2) slot_and_part: vec2<f32>,
};

struct VertexOutput {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) world_normal: vec3<f32>,
    @location(1) color: vec3<f32>,
    @location(2) emissive: f32,
};

fn palette_color(code: i32) -> vec3<f32> {
    switch code {
        case 1:  { return vec3<f32>(1.00, 0.76, 0.03); } // Jugador local: Amarillo Kenney
        case 2:  { return vec3<f32>(0.00, 0.92, 1.00); } // Humanos remotos: Cian neón
        case 3:  { return vec3<f32>(1.00, 0.36, 0.05); } // Turbo Boost activo: Naranja vivo
        case 4:  { return vec3<f32>(0.92, 0.22, 0.22); } // Escudería IA 0: Rojo
        case 5:  { return vec3<f32>(0.16, 0.75, 0.35); } // Escudería IA 1: Verde
        case 6:  { return vec3<f32>(0.22, 0.50, 0.96); } // Escudería IA 2: Azul
        case 7:  { return vec3<f32>(0.65, 0.32, 0.96); } // Escudería IA 3: Púrpura
        case 8:  { return vec3<f32>(0.97, 0.46, 0.09); } // Escudería IA 4: Ámbar
        case 9:  { return vec3<f32>(0.92, 0.27, 0.60); } // Escudería IA 5: Magenta
        default: { return vec3<f32>(0.52, 0.80, 0.10); } // Escudería IA 6: Lima
    }
}

// Alabeo (sobre el eje longitudinal z, positivo = el techo se va hacia -x, la derecha del camión) y
// cabeceo (sobre el eje lateral x, positivo = morro abajo), en coordenadas locales.
fn roll_pitch(p: vec3<f32>, roll: f32, pitch: f32) -> vec3<f32> {
    let cr = cos(roll);
    let sr = sin(roll);
    let r = vec3<f32>(p.x * cr - p.y * sr, p.x * sr + p.y * cr, p.z);
    let cp = cos(pitch);
    let sp = sin(pitch);
    return vec3<f32>(r.x, r.y * cp - r.z * sp, r.y * sp + r.z * cp);
}

@vertex
fn vertex(v: Vertex) -> VertexOutput {
    var out: VertexOutput;
    let slot = u32(v.slot_and_part.x + 0.5);
    let part = i32(v.slot_and_part.y + 0.5);
    let inst = trucks[slot];
    let extra = trucks[MAX_TRUCKS + slot];
    let palette_meta = i32(inst.w + 0.5);

    // Camión inactivo -> triángulo degenerado descartado por el clipper de hardware
    if (palette_meta <= 0) {
        out.clip_position = vec4<f32>(2.0, 2.0, 2.0, 0.0);
        out.world_normal = vec3<f32>(0.0, 1.0, 0.0);
        out.color = vec3<f32>(0.0);
        out.emissive = 0.0;
        return out;
    }

    // Frustum culling rápido por centro del camión en clip space
    let center_clip = position_world_to_clip(vec3<f32>(inst.x, 0.5, inst.y));
    let margin = 4.5;
    if (center_clip.w <= -margin
        || abs(center_clip.x) > center_clip.w + margin
        || abs(center_clip.y) > center_clip.w + margin)
    {
        out.clip_position = vec4<f32>(2.0, 2.0, 2.0, 0.0);
        out.world_normal = vec3<f32>(0.0, 1.0, 0.0);
        out.color = vec3<f32>(0.0);
        out.emissive = 0.0;
        return out;
    }

    var lp = v.local_pos;
    var ln = v.local_normal;
    if (part == 6) {
        // Rueda delantera: gira sobre su propio centro con la dirección.
        let wheel_center = vec3<f32>(select(-0.61, 0.61, lp.x > 0.0), 0.22, 0.68);
        let a = extra.z;
        let ca = cos(a);
        let sa = sin(a);
        let d = lp - wheel_center;
        lp = wheel_center + vec3<f32>(d.x * ca + d.z * sa, d.y, -d.x * sa + d.z * ca);
        ln = vec3<f32>(ln.x * ca + ln.z * sa, ln.y, -ln.x * sa + ln.z * ca);
    } else if (part != 3) {
        // Carrocería: se inclina en curvas, frenadas y acelerones alrededor de un punto bajo del chasis.
        let pivot = vec3<f32>(0.0, 0.3, 0.0);
        lp = pivot + roll_pitch(lp - pivot, extra.x, extra.y);
        ln = roll_pitch(ln, extra.x, extra.y);
    }

    let c = cos(inst.z);
    let s = sin(inst.z);

    let wx = inst.x + lp.x * c + lp.z * s;
    let wy = lp.y;
    let wz = inst.y - lp.x * s + lp.z * c;

    let nx = ln.x * c + ln.z * s;
    let ny = ln.y;
    let nz = -ln.x * s + ln.z * c;

    out.clip_position = position_world_to_clip(vec3<f32>(wx, wy, wz));
    out.world_normal = normalize(vec3<f32>(nx, ny, nz));
    out.emissive = 0.0;

    switch part {
        case 0: { out.color = palette_color(palette_meta); }
        case 1: {
            // Franja deportiva blanca sólo en el camión del jugador local; carrocería en el resto
            if (palette_meta == 1) {
                out.color = vec3<f32>(0.96, 0.97, 0.99);
            } else {
                out.color = palette_color(palette_meta);
            }
        }
        case 2: { out.color = vec3<f32>(0.11, 0.15, 0.22); } // Cristales oscuros
        case 3, 6: { out.color = vec3<f32>(0.09, 0.10, 0.12); } // Neumáticos
        case 4: {
            out.color = vec3<f32>(1.00, 0.96, 0.68);         // Faros delanteros
            out.emissive = 1.0;
        }
        default: {
            // Luces traseras: rojo apagado, y encendidas al frenar.
            let brake = clamp(extra.w, 0.0, 1.0);
            out.color = mix(vec3<f32>(0.55, 0.08, 0.08), vec3<f32>(1.00, 0.16, 0.12), brake);
            out.emissive = brake;
        }
    }

    return out;
}

@fragment
fn fragment(in: VertexOutput) -> @location(0) vec4<f32> {
    let sun_dir = normalize(vec3<f32>(0.48, 0.78, -0.40));
    let n = normalize(in.world_normal);
    let ndotl = max(dot(n, sun_dir), 0.0);

    // Luz hemisférica cielo/pradera + sol direccional cálido
    let sky = vec3<f32>(0.84, 0.91, 1.00);
    let ground = vec3<f32>(0.36, 0.46, 0.28);
    let hemi = mix(ground, sky, n.y * 0.5 + 0.5) * 0.46;
    let sun = vec3<f32>(1.00, 0.96, 0.88) * (ndotl * 0.72);

    let lit = in.color * (hemi + sun);
    // Las piezas que brillan (faros, 1; luces de freno, de 0 a 1 al frenar) pasan de iluminadas a su
    // color sin luz poco a poco. Antes se cambiaba de golpe al pasar de 0,5: el freno saltaba de brillo.
    let e = clamp(in.emissive, 0.0, 1.0);
    return vec4<f32>(mix(lit, in.color, e), 1.0);
}
