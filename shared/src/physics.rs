use std::f32::consts::{PI, TAU};

use crate::constants::{
    CAR_RADIUS, MAX_BOOST_SPEED, MAX_REVERSE_SPEED, MAX_SPEED, WALL_HALF_WIDTH,
};
use crate::track::TrackData;

#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct CarInput {
    pub throttle: f32, // -1.0..=1.0
    pub steer: f32,    // -1.0..=1.0
    pub boost: bool,
    pub reset: bool,
}

#[derive(Clone, Copy, Default, Debug)]
pub struct CarState {
    pub x: f32,
    pub z: f32,
    pub yaw: f32,
    pub speed: f32,
    pub seg_hint: Option<usize>,
}

/// Esfera vecina del Anillo 1 usada por el cliente para predecir contactos locales
/// en pelotones densos y reducir drásticamente los rollbacks bruscos.
#[derive(Clone, Copy, Debug)]
pub struct NeighborSphere {
    pub x: f32,
    pub z: f32,
    pub vx: f32,
    pub vz: f32,
}

#[inline]
pub fn normalize_angle(mut rad: f32) -> f32 {
    while rad > PI {
        rad -= TAU;
    }
    while rad < -PI {
        rad += TAU;
    }
    rad
}

#[inline]
pub fn lerp(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

/// Cinemática compartida entre el servidor (Avian 3D) y el cliente WASM (Predicción/Rollback).
pub fn step_car_kinematics(state: &mut CarState, input: CarInput, dt: f32) -> (f32, f32) {
    let top_spd = if input.boost && input.throttle >= 0.0 {
        MAX_BOOST_SPEED
    } else {
        MAX_SPEED
    };

    let mut dir = state.speed.signum();
    if state.speed.abs() < 0.05 {
        dir = if input.throttle.abs() > 0.1 {
            input.throttle.signum()
        } else {
            1.0
        };
    }

    let speed_norm = (state.speed.abs() / MAX_SPEED).clamp(0.22, 1.0);
    let angular_vel = -input.steer * speed_norm * 3.2 * dir;
    state.yaw = normalize_angle(state.yaw + angular_vel * dt);

    if input.throttle < -0.05 && state.speed > 0.4 {
        state.speed = lerp(state.speed, 0.0, (dt * 7.5).min(1.0));
    } else if input.throttle < -0.05 {
        state.speed = lerp(
            state.speed,
            input.throttle * MAX_REVERSE_SPEED.abs(),
            (dt * 2.5).min(1.0),
        );
    } else {
        let accel_rate = if input.boost { 3.2 } else { 1.8 };
        state.speed = lerp(state.speed, input.throttle * top_spd, (dt * accel_rate).min(1.0));
    }

    state.speed *= (1.0 - 0.12 * dt).max(0.0);

    let fx = state.yaw.sin();
    let fz = state.yaw.cos();
    (fx * state.speed, fz * state.speed)
}

/// Predicción local con respuesta de muros y separación elástica contra camiones vecinos (Anillo 1).
pub fn step_car_predicted_with_neighbors(
    state: &mut CarState,
    input: CarInput,
    track: &TrackData,
    neighbors: &[NeighborSphere],
    dt: f32,
) {
    if input.reset {
        let proj = track.project(state.x, state.z, state.seg_hint);
        let sample = track.sample_at_distance(proj.s, 0.0);
        state.x = sample.x;
        state.z = sample.z;
        state.yaw = sample.yaw;
        state.speed = 0.0;
        state.seg_hint = Some(sample.seg_idx);
        return;
    }

    let (mut vx, mut vz) = step_car_kinematics(state, input, dt);
    state.x += vx * dt;
    state.z += vz * dt;

    // Separación elástica frente a camiones inmediatos del Anillo 1 (aproxima Avian3D local)
    let min_dist = CAR_RADIUS * 2.0;
    let min_dist_sq = min_dist * min_dist;
    for nb in neighbors {
        let dx = state.x - nb.x;
        let dz = state.z - nb.z;
        let d_sq = dx * dx + dz * dz;
        if d_sq > 1e-5 && d_sq < min_dist_sq {
            let d = d_sq.sqrt();
            let nx = dx / d;
            let nz = dz / d;
            let overlap = min_dist - d;
            // Reparto 50% de penetración (masas iguales en Avian)
            state.x += nx * (overlap * 0.55);
            state.z += nz * (overlap * 0.55);

            let rel_vn = (vx - nb.vx) * nx + (vz - nb.vz) * nz;
            if rel_vn < 0.0 {
                vx -= nx * rel_vn * 0.62;
                vz -= nz * rel_vn * 0.62;
                state.speed = vx * state.yaw.sin() + vz * state.yaw.cos();
            }
        }
    }

    let max_lat = WALL_HALF_WIDTH - CAR_RADIUS;
    let proj = track.project(state.x, state.z, state.seg_hint);
    state.seg_hint = Some(proj.seg_idx);

    if proj.lateral.abs() > max_lat {
        let sign = proj.lateral.signum();
        let excess = proj.lateral.abs() - max_lat;
        state.x -= proj.rx * sign * excess;
        state.z -= proj.rz * sign * excess;
        state.speed *= 0.84;
    }
}
