//! Medición de la suavidad de lo que se dibuja. Solo existe con la feature `telemetry` (los builds
//! normales no la llevan): `trunk build --release --features telemetry`.
//!
//! - `?autopilot` en la URL: el camión propio conduce solo por el centro de la pista.
//! - `?cam=N`: modo de cámara inicial (0 isométrica, 1 panorámica, 2 persecución).
//!
//! Cada segundo se resume la aceleración de lo dibujado (camión propio, cámara y camiones remotos
//! por distancia al propio), los rollbacks y el tiempo de frame, y se deja en `window.__telemetry`
//! para leerlo desde fuera (Chrome por CDP). Un movimiento suave tiene aceleraciones del orden de
//! v²/r en las curvas (< 50 m/s²); los saltos de una corrección dan cientos o miles de m/s².

use std::sync::OnceLock;

use bevy::prelude::*;
use shared::constants::{MAX_RENDER_TRUCKS, WALL_HALF_WIDTH};
use shared::physics::{normalize_angle, CarState};
use shared::track::TrackData;
use wasm_bindgen::prelude::*;

use crate::fleet_render::FleetGpuHandle;
use crate::{ClientTrack, MainCamera, NetGameState};

#[wasm_bindgen(inline_js = r#"
export function telemetry_flags() {
  const p = new URLSearchParams(window.location.search);
  let flags = p.has("autopilot") ? 1 : 0;
  const cam = parseInt(p.get("cam") ?? "", 10);
  if (cam >= 0 && cam <= 2) flags |= (cam + 1) << 1;
  return flags;
}
export function telemetry_push(json) {
  const arr = window.__telemetry || (window.__telemetry = []);
  arr.push(JSON.parse(json));
  if (arr.length > 900) arr.shift();
}
"#)]
extern "C" {
    fn telemetry_flags() -> u32;
    fn telemetry_push(json: &str);
}

fn flags() -> u32 {
    static FLAGS: OnceLock<u32> = OnceLock::new();
    *FLAGS.get_or_init(telemetry_flags)
}

/// (acelerador, dirección) para seguir el centro de la pista, o `None` sin `?autopilot`.
pub fn autopilot_input(st: &CarState, track: &TrackData) -> Option<(f32, f32)> {
    if flags() & 1 == 0 {
        return None;
    }
    let proj = track.project(st.x, st.z, st.seg_hint);
    let look = 9.0 + st.speed.abs() * 0.45;
    let aim = track.sample_at_distance(proj.s + look, 0.0);
    let desired = (aim.x - st.x).atan2(aim.z - st.z);
    let err = normalize_angle(desired - st.yaw);
    // Dirección positiva = giro a la derecha (yaw decrece): control proporcional sobre el error de rumbo.
    let steer = (-err * 2.5).clamp(-1.0, 1.0);
    let throttle = if err.abs() > 0.6 { 0.6 } else { 1.0 };
    Some((throttle, steer))
}

#[derive(Resource)]
pub struct Telemetry {
    prev_x: Vec<f32>,
    prev_z: Vec<f32>,
    prev_vx: Vec<f32>,
    prev_vz: Vec<f32>,
    /// 0 = sin dato, 1 = hay posición previa, 2 = hay posición y velocidad previas.
    have: Vec<u8>,
    seg_hint: Vec<Option<usize>>,
    cam_have: u8,
    cam_prev: Vec3,
    cam_prev_v: Vec3,
    cam_prev_fwd: Vec3,
    cam_prev_w: Vec3,
    cam_set: bool,
    window_start: f64,
    last_rollbacks: u32,
    rollbacks_at_start: u32,
    dts: Vec<f32>,
    own: Vec<f32>,
    cam: Vec<f32>,
    cam_ang: Vec<f32>,
    near: Vec<f32>,
    mid: Vec<f32>,
    far: Vec<f32>,
    rb_errs: Vec<f32>,
    off_road: u32,
    samples: u32,
    speed_sum: f32,
}

impl Telemetry {
    pub fn new() -> Self {
        Self {
            prev_x: vec![0.0; MAX_RENDER_TRUCKS],
            prev_z: vec![0.0; MAX_RENDER_TRUCKS],
            prev_vx: vec![0.0; MAX_RENDER_TRUCKS],
            prev_vz: vec![0.0; MAX_RENDER_TRUCKS],
            have: vec![0; MAX_RENDER_TRUCKS],
            seg_hint: vec![None; MAX_RENDER_TRUCKS],
            cam_have: 0,
            cam_prev: Vec3::ZERO,
            cam_prev_v: Vec3::ZERO,
            cam_prev_fwd: Vec3::Z,
            cam_prev_w: Vec3::ZERO,
            cam_set: false,
            window_start: -1.0,
            last_rollbacks: 0,
            rollbacks_at_start: 0,
            dts: Vec::new(),
            own: Vec::new(),
            cam: Vec::new(),
            cam_ang: Vec::new(),
            near: Vec::new(),
            mid: Vec::new(),
            far: Vec::new(),
            rb_errs: Vec::new(),
            off_road: 0,
            samples: 0,
            speed_sum: 0.0,
        }
    }
}

fn stats(v: &mut [f32]) -> String {
    if v.is_empty() {
        return "{\"n\":0}".into();
    }
    v.sort_unstable_by(|a, b| a.total_cmp(b));
    let n = v.len();
    let pct = |p: f32| v[((n as f32 - 1.0) * p).round() as usize];
    let over = |t: f32| v.iter().filter(|&&x| x > t).count() as f32 / n as f32;
    format!(
        "{{\"n\":{},\"p50\":{:.2},\"p95\":{:.2},\"p99\":{:.2},\"max\":{:.2},\"f50\":{:.5},\"f150\":{:.5},\"f500\":{:.5}}}",
        n,
        pct(0.5),
        pct(0.95),
        pct(0.99),
        v[n - 1],
        over(50.0),
        over(150.0),
        over(500.0)
    )
}

pub fn telemetry_system(
    real_time: Res<Time<Real>>,
    mut state: ResMut<NetGameState>,
    track: Res<ClientTrack>,
    fleet: Res<FleetGpuHandle>,
    q_cam: Query<&Transform, With<MainCamera>>,
    mut tel: ResMut<Telemetry>,
) {
    if !tel.cam_set {
        let cam = flags() >> 1;
        if cam > 0 {
            state.camera_mode = (cam - 1) as u8;
        }
        tel.cam_set = true;
    }
    let dt = real_time.delta_secs();
    if dt <= 0.0 || state.my_id == 0 || !state.initialized_pred {
        return;
    }
    let now = real_time.elapsed_secs_f64();
    if tel.window_start < 0.0 {
        tel.window_start = now;
        tel.rollbacks_at_start = state.rollback_count;
        tel.last_rollbacks = state.rollback_count;
    }
    // En ms, para que f50/f150/f500 cuenten frames de más de 50/150/500 ms.
    tel.dts.push(dt * 1000.0);
    if state.rollback_count != tel.last_rollbacks {
        tel.last_rollbacks = state.rollback_count;
        let err = state.last_rollback_err;
        tel.rb_errs.push(err);
    }
    tel.speed_sum += state.curr_pred_state.speed.abs();

    let my = state.my_id as usize;
    let mirror = &fleet.cpu_mirror;
    let (ox, oz) = (mirror[my].x, mirror[my].y);
    for idx in 1..MAX_RENDER_TRUCKS {
        let m = mirror[idx];
        if m.w <= 0.0 {
            tel.have[idx] = 0;
            continue;
        }
        let (x, z) = (m.x, m.y);
        match tel.have[idx] {
            0 => tel.have[idx] = 1,
            1 => {
                tel.prev_vx[idx] = (x - tel.prev_x[idx]) / dt;
                tel.prev_vz[idx] = (z - tel.prev_z[idx]) / dt;
                tel.have[idx] = 2;
            }
            _ => {
                let vx = (x - tel.prev_x[idx]) / dt;
                let vz = (z - tel.prev_z[idx]) / dt;
                let a = (vx - tel.prev_vx[idx]).hypot(vz - tel.prev_vz[idx]) / dt;
                tel.prev_vx[idx] = vx;
                tel.prev_vz[idx] = vz;
                if idx == my {
                    tel.own.push(a);
                } else {
                    let d = (x - ox).hypot(z - oz);
                    if d < 45.0 {
                        tel.near.push(a);
                    } else if d < 130.0 {
                        tel.mid.push(a);
                    } else {
                        tel.far.push(a);
                    }
                }
            }
        }
        tel.prev_x[idx] = x;
        tel.prev_z[idx] = z;
        if idx != my {
            let p = track.0.project(x, z, tel.seg_hint[idx]);
            tel.seg_hint[idx] = Some(p.seg_idx);
            tel.samples += 1;
            if p.lateral.abs() > WALL_HALF_WIDTH {
                tel.off_road += 1;
            }
        }
    }

    if let Some(tf) = q_cam.iter().next() {
        let pos = tf.translation;
        let fwd = tf.forward().as_vec3();
        match tel.cam_have {
            0 => tel.cam_have = 1,
            1 => {
                tel.cam_prev_v = (pos - tel.cam_prev) / dt;
                tel.cam_prev_w = tel.cam_prev_fwd.cross(fwd) / dt;
                tel.cam_have = 2;
            }
            _ => {
                let v = (pos - tel.cam_prev) / dt;
                let w = tel.cam_prev_fwd.cross(fwd) / dt;
                let a = (v - tel.cam_prev_v).length() / dt;
                let alpha = (w - tel.cam_prev_w).length() / dt;
                tel.cam_prev_v = v;
                tel.cam_prev_w = w;
                tel.cam.push(a);
                tel.cam_ang.push(alpha);
            }
        }
        tel.cam_prev = pos;
        tel.cam_prev_fwd = fwd;
    }

    if now - tel.window_start >= 1.0 {
        let frames = tel.dts.len();
        let speed_kmh = tel.speed_sum / frames.max(1) as f32 * 3.6;
        let rb = state.rollback_count.wrapping_sub(tel.rollbacks_at_start);
        let rb_mean = if tel.rb_errs.is_empty() {
            0.0
        } else {
            tel.rb_errs.iter().sum::<f32>() / tel.rb_errs.len() as f32
        };
        let rb_max = tel.rb_errs.iter().copied().fold(0.0_f32, f32::max);
        let off_road = tel.off_road as f32 / tel.samples.max(1) as f32;
        let t = tel.window_start;
        let span = now - tel.window_start;
        let Telemetry {
            ref mut dts,
            ref mut own,
            ref mut cam,
            ref mut cam_ang,
            ref mut near,
            ref mut mid,
            ref mut far,
            ..
        } = *tel;
        let json = format!(
            "{{\"t\":{:.2},\"span\":{:.3},\"frames\":{},\"speed_kmh\":{:.1},\"rb\":{},\"rb_err_mean\":{:.3},\"rb_err_max\":{:.3},\"off_road\":{:.5},\"dt\":{},\"own\":{},\"cam\":{},\"cam_ang\":{},\"near\":{},\"mid\":{},\"far\":{},\"jumps\":{},\"stale\":{},\"rtt\":{:.2},\"depth\":{:.2},\"placed\":{},\"snaps\":{}}}",
            t,
            span,
            frames,
            speed_kmh,
            rb,
            rb_mean,
            rb_max,
            off_road,
            stats(dts),
            stats(own),
            stats(cam),
            stats(cam_ang),
            stats(near),
            stats(mid),
            stats(far),
            state.clock_jumps,
            state.stale_snapshots,
            state.rtt_ticks_ema,
            state.input_depth_ema,
            state.remote_placed,
            state.remote_snaps
        );
        telemetry_push(&json);
        tel.dts.clear();
        tel.own.clear();
        tel.cam.clear();
        tel.cam_ang.clear();
        tel.near.clear();
        tel.mid.clear();
        tel.far.clear();
        tel.rb_errs.clear();
        tel.off_road = 0;
        tel.samples = 0;
        tel.speed_sum = 0.0;
        tel.window_start = now;
        tel.rollbacks_at_start = state.rollback_count;
    }
}
