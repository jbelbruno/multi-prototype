//! Física compartida. Los camiones humanos se simulan con `step_car_predicted_with_neighbors` en el
//! servidor y en la predicción del cliente, con el mismo input (cuantizado igual que viaja por la red)
//! y los mismos vecinos, para que la predicción coincida con el servidor y no haya correcciones
//! mientras se conduce. Los bots los mueve Avian en el servidor, con `resolve_wall` para los muros.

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

impl CarInput {
    /// El input tal como lo recibe el servidor: acelerador y dirección viajan en centésimas (ver
    /// `encode_redundant_inputs`), y la predicción tiene que usar exactamente ese valor.
    pub fn quantized(self) -> Self {
        Self {
            throttle: (self.throttle.clamp(-1.0, 1.0) * 100.0).round() / 100.0,
            steer: (self.steer.clamp(-1.0, 1.0) * 100.0).round() / 100.0,
            ..self
        }
    }
}

#[derive(Clone, Copy, Default, Debug)]
pub struct CarState {
    pub x: f32,
    pub z: f32,
    pub yaw: f32,
    pub speed: f32,
    pub seg_hint: Option<usize>,
}

/// Esfera vecina usada para predecir contactos locales: posición y velocidad al principio del tick
/// que se simula. En el servidor son los camiones cercanos tal como quedaron al final del tick
/// anterior; en el cliente, los del Anillo 1 extrapolados a ese momento. El paso los avanza un tick
/// con su velocidad (ver `step_car_predicted_with_neighbors`).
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

/// Giro (rad/s) con la dirección a tope.
const STEER_RATE: f32 = 3.2;
/// Velocidad (m/s) desde la que el giro es pleno; por debajo crece con la velocidad.
const FULL_GRIP_SPEED: f32 = 8.0;
/// Giro que se pierde a la velocidad máxima con turbo (subviraje suave).
const UNDERSTEER_AT_TOP: f32 = 0.25;
/// Aceleración máxima (m/s²) al arrancar, con y sin turbo.
const MAX_ACCEL: f32 = 16.0;
const MAX_BOOST_ACCEL: f32 = 22.0;
/// Frenada máxima (m/s²) con el freno y al soltar el acelerador.
const MAX_BRAKE_DECEL: f32 = 30.0;
const MAX_COAST_DECEL: f32 = 12.0;
/// Por debajo de esta velocidad (m/s) un choque de frente contra el muro para el camión en vez de
/// hacerlo rebotar hacia atrás.
const WALL_BOUNCE_MIN_SPEED: f32 = 3.0;
/// Giro mínimo (rad/s) con el acelerador pisado, aunque el camión apenas se mueva.
const MIN_TURN_WITH_THROTTLE: f32 = 0.6;

/// Giro máximo (rad/s, positivo) a una velocidad: nulo parado (un camión no gira sobre sí mismo),
/// pleno desde `FULL_GRIP_SPEED` y algo menor a alta velocidad, para que la dirección no sea igual
/// de brusca a 120 km/h que a 30.
#[inline]
pub fn turn_capacity(speed: f32) -> f32 {
    let v = speed.abs();
    let grip = (v / FULL_GRIP_SPEED).min(1.0);
    let understeer = 1.0
        - UNDERSTEER_AT_TOP
            * ((v - FULL_GRIP_SPEED) / (MAX_BOOST_SPEED - FULL_GRIP_SPEED)).clamp(0.0, 1.0);
    STEER_RATE * grip * understeer
}

/// Cinemática compartida: rumbo y velocidad tras `dt` con un input. Devuelve la velocidad (vx, vz).
pub fn step_car_kinematics(state: &mut CarState, input: CarInput, dt: f32) -> (f32, f32) {
    let top_spd = if input.boost && input.throttle >= 0.0 {
        MAX_BOOST_SPEED
    } else {
        MAX_SPEED
    };

    // La velocidad tiende a su objetivo como antes, pero sin cambios de más de unos m/s² por tick:
    // arrancar ya no es un salto de 0 a 8 km/h en un tick ni frenar uno de 30 km/h.
    let prev = state.speed;
    let (next, max_up, max_down) = if input.throttle < -0.05 && prev > 0.4 {
        (lerp(prev, 0.0, (dt * 7.5).min(1.0)), MAX_ACCEL, MAX_BRAKE_DECEL)
    } else if input.throttle < -0.05 {
        let target = input.throttle * MAX_REVERSE_SPEED.abs();
        (lerp(prev, target, (dt * 2.5).min(1.0)), MAX_BRAKE_DECEL, MAX_ACCEL)
    } else if input.throttle > 0.05 {
        let (rate, accel) = if input.boost {
            (3.2, MAX_BOOST_ACCEL)
        } else {
            (1.8, MAX_ACCEL)
        };
        (
            lerp(prev, input.throttle * top_spd, (dt * rate).min(1.0)),
            accel,
            MAX_BRAKE_DECEL,
        )
    } else {
        // Sin acelerador: retención suave hacia 0.
        (lerp(prev, 0.0, (dt * 0.9).min(1.0)), MAX_COAST_DECEL, MAX_COAST_DECEL)
    };
    state.speed = prev + (next - prev).clamp(-max_down * dt, max_up * dt);

    state.speed *= (1.0 - 0.12 * dt).max(0.0);

    // Dirección positiva = giro a la derecha (el yaw baja). En marcha atrás el morro gira al revés.
    // El giro va con la velocidad con la que el camión se mueve en este tick. Con la de antes de
    // acelerar, uno que había rebotado contra un muro empezaba cada tick yendo hacia atrás y casi
    // parado: giraba al revés de lo pedido, a unos 3°/s, y se quedaba 10-20 s pegado al muro.
    // Con el acelerador pisado gira al menos un poco: pegado a un muro, que lo para en cada tick, si
    // no tardaba segundos en despegarse. Parado y sin acelerar sigue sin girar sobre sí mismo.
    let dir = if state.speed < 0.0 { -1.0 } else { 1.0 };
    let mut cap = turn_capacity(state.speed);
    if input.throttle.abs() > 0.05 {
        cap = cap.max(MIN_TURN_WITH_THROTTLE);
    }
    state.yaw = normalize_angle(state.yaw - input.steer * cap * dir * dt);

    let fx = state.yaw.sin();
    let fz = state.yaw.cos();
    (fx * state.speed, fz * state.speed)
}

/// Choque con los muros. Devuelve el camión a la pista; si iba hacia el muro pierde la parte de la
/// velocidad que llevaba contra él y el morro se alinea con el muro (un roce apenas frena), o rebota
/// un poco hacia atrás si entró casi de frente (y se para si iba despacio). Antes cada tick de
/// contacto quitaba un 16 % de la velocidad fuera cual fuera el ángulo y el camión seguía apuntando
/// al muro. Devuelve si hubo contacto.
pub fn resolve_wall(track: &TrackData, state: &mut CarState) -> bool {
    let max_lat = WALL_HALF_WIDTH - CAR_RADIUS;
    let proj = track.project(state.x, state.z, state.seg_hint);
    state.seg_hint = Some(proj.seg_idx);
    if proj.lateral.abs() <= max_lat {
        return false;
    }
    let side = proj.lateral.signum();
    let excess = proj.lateral.abs() - max_lat;
    state.x -= proj.rx * side * excess;
    state.z -= proj.rz * side * excess;

    let (fx, fz) = (state.yaw.sin(), state.yaw.cos());
    // Componente del morro hacia el muro (normal saliente = side·r) y a lo largo de la pista.
    let f_n = (fx * proj.rx + fz * proj.rz) * side;
    let f_t = fx * proj.tx + fz * proj.tz;
    if state.speed * f_n > 0.0 {
        let impact = f_n.abs(); // seno del ángulo de entrada
        if impact > 0.85 {
            // Empujando el muro casi parado, rebotar a -0,1 m/s en cada tick lo dejaba yendo hacia
            // atrás y con la dirección invertida.
            state.speed = if state.speed.abs() > WALL_BOUNCE_MIN_SPEED {
                state.speed * -0.2
            } else {
                0.0
            };
        } else {
            state.speed *= 1.0 - 0.35 * impact;
            let ts = if f_t >= 0.0 { 1.0 } else { -1.0 };
            let along = (proj.tx * ts).atan2(proj.tz * ts);
            let align = 0.5 * (state.speed.abs() / FULL_GRIP_SPEED).min(1.0);
            state.yaw = normalize_angle(state.yaw + normalize_angle(along - state.yaw) * align);
        }
    }
    true
}

/// Un tick de un camión humano: cinemática, separación de los vecinos y muros. Es el mismo cálculo
/// en el servidor y en la predicción del cliente.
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

    let (x0, z0) = (state.x, state.z);
    let (mut vx, mut vz) = step_car_kinematics(state, input, dt);
    state.x += vx * dt;
    state.z += vz * dt;

    // Separación elástica frente a los camiones cercanos (aproxima el contacto de Avian). Cada vecino
    // se mueve con su velocidad durante el tick: comparado con su posición del principio, el de detrás
    // chocaba con v·dt de aire por medio (1 m a 72 km/h) y el de delante no recibía nunca el golpe, y
    // dos que iban en paralelo deprisa se atravesaban. El contacto se busca en todo el tick, no solo
    // al final: de frente se acercan hasta 3,3 m por tick y, mirando solo el final, uno de cada dos
    // cruces se atravesaba. La normal es la del primer momento de contacto.
    let min_dist = CAR_RADIUS * 2.0;
    let min_dist_sq = min_dist * min_dist;
    for nb in neighbors {
        // Posición relativa al principio del tick y velocidad relativa durante él.
        let (rx, rz) = (x0 - nb.x, z0 - nb.z);
        let (wx, wz) = ((state.x - x0) / dt - nb.vx, (state.z - z0) / dt - nb.vz);
        let (ex, ez) = (rx + wx * dt, rz + wz * dt);
        let r_sq = rx * rx + rz * rz;
        let w_sq = wx * wx + wz * wz;
        let t_hit = if r_sq < min_dist_sq {
            0.0
        } else {
            // Primer t en [0, dt] con |r + w·t| = min_dist.
            let b = rx * wx + rz * wz;
            let disc = b * b - w_sq * (r_sq - min_dist_sq);
            if b >= 0.0 || w_sq < 1e-9 || disc < 0.0 {
                continue;
            }
            let t = (-b - disc.sqrt()) / w_sq;
            if t > dt {
                continue;
            }
            t
        };
        let (cx, cz) = if t_hit > 0.0 { (rx + wx * t_hit, rz + wz * t_hit) } else { (ex, ez) };
        let c = (cx * cx + cz * cz).sqrt();
        if c < 1e-3 {
            continue;
        }
        let (nx, nz) = (cx / c, cz / c);
        // Lo que falta al final del tick para estar a `min_dist` en esa dirección (más que la
        // penetración si se han cruzado).
        let overlap = min_dist - (ex * nx + ez * nz);
        if overlap <= 0.0 {
            continue;
        }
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

    resolve_wall(track, state);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constants::TICK_DT;

    fn sphere(c: &CarState) -> NeighborSphere {
        NeighborSphere {
            x: c.x,
            z: c.z,
            vx: c.yaw.sin() * c.speed,
            vz: c.yaw.cos() * c.speed,
        }
    }

    /// Un camión que choca de frente contra el muro a 81 km/h y sigue acelerando mientras endereza hacia
    /// la pista queda suelto (más de 18 km/h, rumbo a menos de 60° de la pista y a más de 1 m del muro)
    /// en menos de 2,5 s. Antes se quedaba 10-20 s pegado, girando al revés de lo pedido, y salía en
    /// contramano. Desde 68°: con menos, el primer tick ya gira el camión por debajo del choque de frente
    /// (58°) y la prueba no lo ejercitaba.
    #[test]
    fn camion_contra_el_muro_sale_girando() {
        let t = TrackData::build();
        let max_lat = WALL_HALF_WIDTH - CAR_RADIUS;
        let s = t.segments[2].s0 + t.segments[2].length * 0.5;
        for entry_deg in [68.0_f32, 75.0, 90.0] {
            // Lateral positivo hacia `r`; con rumbo relativo negativo el camión va hacia ese muro, y
            // dirección negativa (izquierda) sube el rumbo relativo hacia la tangente.
            let smp = t.sample_at_distance(s, max_lat - 0.3);
            let mut c = CarState {
                x: smp.x,
                z: smp.z,
                yaw: normalize_angle(smp.yaw - entry_deg.to_radians()),
                speed: 22.5,
                seg_hint: Some(smp.seg_idx),
            };
            let mut p = t.pose_of(c.x, c.z, c.yaw, c.speed, c.seg_hint);
            let mut out = None;
            for k in 0..200 {
                // El jugador acelera y endereza hacia la pista, apartándose un poco del muro (15°).
                let steer = ((p.rel_yaw - 15_f32.to_radians()) * 2.0).clamp(-1.0, 1.0);
                let input = CarInput { throttle: 1.0, steer, ..Default::default() };
                step_car_predicted_with_neighbors(&mut c, input, &t, &[], TICK_DT);
                p = t.pose_of(c.x, c.z, c.yaw, c.speed, c.seg_hint);
                if c.speed > 5.0 && p.rel_yaw.cos() > 0.5 && max_lat - p.lat > 1.0 {
                    out = Some(((k + 1) as f32 * TICK_DT, p.lat));
                    break;
                }
            }
            let (secs, lat) = out.unwrap_or_else(|| panic!("{entry_deg}°: no se soltó en 10 s"));
            println!("entrada {entry_deg}°: suelto a los {secs:.2} s, a {:.2} m del tope", max_lat - lat);
            assert!(secs < 2.5, "{entry_deg}°: {secs} s");
        }
    }

    /// Dos humanos en fila: el de detrás, con turbo, alcanza al de delante. Se tocan a la distancia de
    /// contacto (1,7 m entre centros) y el de delante recibe el empujón. Cada uno se simula contra el
    /// otro tal como quedó en el tick anterior, como en el servidor. Antes se paraban a 1,7 m + v·dt
    /// (2,7 m) sin tocarse y el de delante no notaba nada.
    #[test]
    fn humanos_en_fila_se_tocan_y_empujan() {
        let t = TrackData::build();
        // Recta larga de la meta: de la celda 26 a la 3.
        let s0 = t.segments[26].s0 + 10.0;
        let place = |s: f32, speed: f32| {
            let smp = t.sample_at_distance(s, 0.0);
            CarState { x: smp.x, z: smp.z, yaw: smp.yaw, speed, seg_hint: Some(smp.seg_idx) }
        };
        let lead_in = CarInput { throttle: 0.85, ..Default::default() };
        let follow_in = CarInput { throttle: 1.0, boost: true, ..Default::default() };
        let mut lead = place(s0 + 12.0, 20.0);
        let mut solo = lead;
        let mut follow = place(s0, 20.0);
        let (mut min_d, mut max_push) = (f32::INFINITY, 0.0_f32);
        for _ in 0..60 {
            let (nl, nf) = ([sphere(&follow)], [sphere(&lead)]);
            step_car_predicted_with_neighbors(&mut lead, lead_in, &t, &nl, TICK_DT);
            step_car_predicted_with_neighbors(&mut follow, follow_in, &t, &nf, TICK_DT);
            step_car_predicted_with_neighbors(&mut solo, lead_in, &t, &[], TICK_DT);
            min_d = min_d.min((lead.x - follow.x).hypot(lead.z - follow.z));
            max_push = max_push.max(lead.speed - solo.speed);
        }
        println!("distancia mínima {min_d:.2} m, empujón máximo al de delante {max_push:.2} m/s");
        assert!(min_d < 1.85 && min_d > 1.2, "distancia mínima {min_d}");
        assert!(max_push > 2.0, "el de delante no recibió el golpe: {max_push}");
    }

    /// Dos humanos en paralelo a 118 km/h montados medio metro: en un tick quedan casi separados.
    /// Antes, comparados con la posición del otro al principio del tick (1,6 m atrás), ni se tocaban.
    #[test]
    fn humanos_en_paralelo_se_separan() {
        let t = TrackData::build();
        let s = t.segments[27].s0 + 5.0;
        let place = |lat: f32| {
            let smp = t.sample_at_distance(s, lat);
            CarState { x: smp.x, z: smp.z, yaw: smp.yaw, speed: 32.8, seg_hint: Some(smp.seg_idx) }
        };
        let (mut a, mut b) = (place(-0.5), place(0.5));
        let input = CarInput { throttle: 1.0, boost: true, ..Default::default() };
        for _ in 0..2 {
            let (na, nb) = ([sphere(&b)], [sphere(&a)]);
            step_car_predicted_with_neighbors(&mut a, input, &t, &na, TICK_DT);
            step_car_predicted_with_neighbors(&mut b, input, &t, &nb, TICK_DT);
        }
        let d = (a.x - b.x).hypot(a.z - b.z);
        println!("separación tras dos ticks {d:.2} m");
        assert!(d > 1.6, "siguen montados: {d}");
    }

    /// Dos humanos de frente por la recta, a 81 o 118 km/h cada uno (hasta 3,3 m más cerca por tick) y
    /// con hasta 1,4 m de desplazamiento lateral: chocan en cualquier fase del tick y no se atraviesan.
    /// Antes, mirando solo el final del tick, uno de cada dos cruces se atravesaba.
    #[test]
    fn humanos_de_frente_no_se_atraviesan() {
        let t = TrackData::build();
        let s_mid = t.segments[27].s0 + 11.0;
        let (mut cases, mut through, mut hits) = (0, 0, 0);
        for speed in [22.5_f32, 32.8] {
            let input = CarInput { throttle: 1.0, boost: speed > 25.0, ..Default::default() };
            for off in [0.0_f32, 0.5, 1.0, 1.4] {
                for k in 0..20 {
                    let gap = 12.0 + k as f32 * 2.0 * speed * TICK_DT / 20.0;
                    let (pa, pb) = (t.sample_at_distance(s_mid - gap / 2.0, -off / 2.0), t.sample_at_distance(s_mid + gap / 2.0, off / 2.0));
                    let mut a = CarState { x: pa.x, z: pa.z, yaw: pa.yaw, speed, seg_hint: Some(pa.seg_idx) };
                    let mut b = CarState { x: pb.x, z: pb.z, yaw: normalize_angle(pb.yaw + PI), speed, seg_hint: Some(pb.seg_idx) };
                    cases += 1;
                    let mut hit = false;
                    for _ in 0..30 {
                        let (na, nb) = ([sphere(&b)], [sphere(&a)]);
                        let va = a.speed;
                        step_car_predicted_with_neighbors(&mut a, input, &t, &na, TICK_DT);
                        step_car_predicted_with_neighbors(&mut b, input, &t, &nb, TICK_DT);
                        hit |= a.speed < va - 5.0;
                        let (qa, qb) = (t.pose_of(a.x, a.z, a.yaw, a.speed, a.seg_hint), t.pose_of(b.x, b.z, b.yaw, b.speed, b.seg_hint));
                        // Al pasar uno junto al otro (si se desvían lo bastante) tienen que ir de lado.
                        if qa.s > qb.s {
                            through += usize::from((qa.lat - qb.lat).abs() < 1.5);
                            break;
                        }
                    }
                    hits += usize::from(hit);
                }
            }
        }
        println!("de frente: {cases} cruces, {through} atravesados, {hits} con golpe");
        assert_eq!(through, 0);
        assert!(hits * 10 >= cases * 9, "{hits} de {cases}");
    }
}
