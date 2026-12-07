mod udp_tuning;

use std::collections::{BTreeMap, HashMap};
use std::net::{IpAddr, Ipv4Addr, SocketAddr};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use avian3d::prelude::*;
use bevy::app::ScheduleRunnerPlugin;
use bevy::asset::AssetPlugin;
use bevy::scene::ScenePlugin;
use bevy::diagnostic::DiagnosticsPlugin;
use bevy::prelude::*;
use bevy::tasks::ComputeTaskPool;
use bytes::Bytes;
use futures_util::{SinkExt, StreamExt};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpListener;
use tokio::sync::{mpsc, watch};
use tokio_tungstenite::tungstenite::Message;

use shared::constants::*;
use shared::physics::{lerp, normalize_angle, step_car_kinematics, CarInput, CarState};
use shared::protocol::*;
use shared::spatial_hash::SpatialHashGrid;
use shared::track::TrackData;

struct FastRng(u32);
impl FastRng {
    fn next_u32(&mut self) -> u32 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.0 = x;
        x
    }
    fn next_f32(&mut self) -> f32 {
        (self.next_u32() & 0x00ff_ffff) as f32 / 16_777_215.0
    }
}

/// Componente ECS en cada camión dinámico gestionado por Avian 3D.
#[derive(Component)]
struct TruckSlotId(u16);

enum NetEvent {
    Connected {
        session_id: u32,
        transport_name: &'static str,
        reliable_tx: mpsc::Sender<Bytes>,
        unreliable_tx: watch::Sender<Bytes>,
    },
    Inputs {
        session_id: u32,
        latest_tick: u32,
        frames: Vec<(u32, CarInput)>,
    },
    Config {
        session_id: u32,
        target_racers: u16,
        ring1_radius: u16,
    },
    Disconnected {
        session_id: u32,
    },
}

#[derive(Resource, Clone)]
struct NetInbox(Arc<Mutex<Vec<NetEvent>>>);

struct HumanSession {
    entity_id: u16,
    ring1_radius: f32,
    ring2_radius: f32,
    far_cursor: usize,
    ack_client_tick: u32,
    /// Jitter buffer ordenado por `client_tick` alimentado por los paquetes redundantes de 4 ticks.
    input_queue: BTreeMap<u32, CarInput>,
    fallback_input: CarInput,
    pending_reset: bool,
    _reliable_tx: mpsc::Sender<Bytes>,
    unreliable_tx: watch::Sender<Bytes>,
    /// Buffer pre-alojado reutilizable por sesión (evita realojar vectores temporales en cada tick).
    packet_scratch: Vec<u8>,
}

#[derive(Resource)]
struct ArenaMeta {
    track: TrackData,
    grid: SpatialHashGrid,
    rng: FastRng,
    server_tick: u32,
    target_total_racers: usize,
    /// Último objetivo de flota pedido por un cliente, pendiente de aplicar.
    pending_target_racers: Option<usize>,
    /// Tick en que se aplicó el último cambio de flota (se admite como mucho uno por segundo).
    last_fleet_change_tick: u32,
    sim_start_instant: Instant,

    active: Vec<bool>,
    is_bot: Vec<bool>,
    bevy_entity: Vec<Option<Entity>>,
    car: Vec<CarState>,
    steer_vis: Vec<f32>,
    is_boosting: Vec<bool>,
    is_drifting: Vec<bool>,
    color_idx: Vec<u8>,
    lap: Vec<u8>,
    track_s: Vec<f32>,
    total_progress: Vec<f32>,
    rank_by_id: Vec<u16>,
    active_ids_dense: Vec<u16>,

    bot_lane: Vec<f32>,
    bot_skill: Vec<f32>,
    bot_timer: Vec<f32>,

    sessions: HashMap<u32, HumanSession>,
}

impl ArenaMeta {
    fn new(track: TrackData) -> Self {
        Self {
            track,
            grid: SpatialHashGrid::new(),
            rng: FastRng(0xA71A_0800),
            server_tick: 0,
            target_total_racers: DEFAULT_TOTAL_RACERS as usize,
            pending_target_racers: None,
            last_fleet_change_tick: 0,
            sim_start_instant: Instant::now(),

            active: vec![false; MAX_ENTITIES],
            is_bot: vec![false; MAX_ENTITIES],
            bevy_entity: vec![None; MAX_ENTITIES],
            car: vec![CarState::default(); MAX_ENTITIES],
            steer_vis: vec![0.0; MAX_ENTITIES],
            is_boosting: vec![false; MAX_ENTITIES],
            is_drifting: vec![false; MAX_ENTITIES],
            color_idx: vec![0; MAX_ENTITIES],
            lap: vec![1; MAX_ENTITIES],
            track_s: vec![0.0; MAX_ENTITIES],
            total_progress: vec![0.0; MAX_ENTITIES],
            rank_by_id: vec![1; MAX_ENTITIES],
            active_ids_dense: Vec::with_capacity(MAX_ENTITIES),

            bot_lane: vec![0.0; MAX_ENTITIES],
            bot_skill: vec![0.85; MAX_ENTITIES],
            bot_timer: vec![1.0; MAX_ENTITIES],

            sessions: HashMap::new(),
        }
    }

    fn alloc_id(&self) -> Option<u16> {
        for i in 1..MAX_ENTITIES {
            if !self.active[i] {
                return Some(i as u16);
            }
        }
        None
    }

    fn spawn_truck(&mut self, commands: &mut Commands, bot: bool, slot_idx: usize) -> Option<u16> {
        let id = self.alloc_id()?;
        let idx = id as usize;
        self.active[idx] = true;
        self.is_bot[idx] = bot;

        let total_len = self.track.total_length;
        let (start_s, lane, init_spd, c_idx) = if bot {
            let s = ((slot_idx as f32) * 0.42 + self.rng.next_f32() * 3.5).rem_euclid(total_len);
            let l = ((slot_idx % 6) as f32 - 2.5) * 2.7 + (self.rng.next_f32() - 0.5) * 0.7;
            self.bot_lane[idx] = l;
            self.bot_skill[idx] = 0.70 + self.rng.next_f32() * 0.34;
            self.bot_timer[idx] = 1.5 + self.rng.next_f32() * 4.5;
            (s, l, 14.0 + self.rng.next_f32() * 6.0, (id % 7) as u8)
        } else {
            let h_count = self.sessions.len();
            let l = ((h_count % 5) as f32 - 2.0) * 2.8;
            let s = (total_len - 14.0 - ((h_count * 4) % 28) as f32).rem_euclid(total_len);
            (s, l, 0.0, 0)
        };

        let sample = self.track.sample_at_distance(start_s, lane);
        self.car[idx] = CarState {
            x: sample.x,
            z: sample.z,
            yaw: sample.yaw,
            speed: init_spd,
            seg_hint: Some(sample.seg_idx),
        };
        self.steer_vis[idx] = 0.0;
        self.is_boosting[idx] = false;
        self.is_drifting[idx] = false;
        self.color_idx[idx] = c_idx;
        self.lap[idx] = 1;
        self.track_s[idx] = start_s;
        self.total_progress[idx] = if bot { start_s } else { 0.0 };

        let vx = sample.yaw.sin() * init_spd;
        let vz = sample.yaw.cos() * init_spd;

        // Entidad física nativa en Avian 3D (resuelta por el solver paralelo Graph-Coloring)
        let ent = commands
            .spawn((
                TruckSlotId(id),
                RigidBody::Dynamic,
                Collider::sphere(CAR_RADIUS),
                LockedAxes::ROTATION_LOCKED.lock_translation_y(),
                LinearVelocity(Vec3::new(vx, 0.0, vz)),
                LinearDamping(0.15),
                Friction::new(0.05),
                Restitution::new(0.25),
                Transform::from_xyz(sample.x, CAR_RADIUS, sample.z),
            ))
            .id();

        self.bevy_entity[idx] = Some(ent);
        Some(id)
    }

    fn despawn_truck(&mut self, commands: &mut Commands, id: u16) {
        let idx = id as usize;
        if idx > 0 && idx < MAX_ENTITIES && self.active[idx] {
            self.active[idx] = false;
            self.is_bot[idx] = false;
            if let Some(ent) = self.bevy_entity[idx].take() {
                commands.entity(ent).despawn();
            }
        }
    }

    fn sync_bot_population(&mut self, commands: &mut Commands) {
        let humans = self.sessions.len();
        let desired_bots = self
            .target_total_racers
            .saturating_sub(humans)
            .min(MAX_ENTITIES - 2 - humans);

        let mut current_bots = (1..MAX_ENTITIES)
            .filter(|&i| self.active[i] && self.is_bot[i])
            .count();

        let mut slot = current_bots;
        while current_bots < desired_bots {
            if self.spawn_truck(commands, true, slot).is_none() {
                break;
            }
            slot += 1;
            current_bots += 1;
        }

        if current_bots > desired_bots {
            for i in (1..MAX_ENTITIES).rev() {
                if current_bots <= desired_bots {
                    break;
                }
                if self.active[i] && self.is_bot[i] {
                    self.despawn_truck(commands, i as u16);
                    current_bots -= 1;
                }
            }
        }
    }
}

/// Crea los colisionadores estáticos de los muros del circuito en Avian 3D al arrancar.
fn setup_static_walls_system(mut commands: Commands, mut arena: ResMut<ArenaMeta>) {
    for w in arena.track.generate_wall_boxes() {
        commands.spawn((
            RigidBody::Static,
            // En Avian 3D, Collider::cuboid recibe longitudes completas (2 * half_extents)
            Collider::cuboid(w.hx * 2.0, w.hy * 2.0, w.hz * 2.0),
            Friction::new(0.05),
            Restitution::new(0.2),
            Transform::from_xyz(w.x, w.y, w.z).with_rotation(Quat::from_rotation_y(w.yaw)),
        ));
    }
    arena.sync_bot_population(&mut commands);
}

/// Fase 1 (antes del solver paralelo de Avian 3D): procesa red, jitter buffer e inyecta `LinearVelocity`.
fn pre_physics_driver_system(
    mut commands: Commands,
    inbox: Res<NetInbox>,
    mut arena: ResMut<ArenaMeta>,
    mut q_trucks: Query<(&TruckSlotId, &mut Transform, &mut LinearVelocity)>,
) {
    arena.sim_start_instant = Instant::now();
    arena.server_tick = arena.server_tick.wrapping_add(1);

    let events: Vec<NetEvent> = {
        let mut guard = inbox.0.lock().unwrap();
        std::mem::take(&mut *guard)
    };

    for ev in events {
        match ev {
            NetEvent::Connected {
                session_id,
                transport_name,
                reliable_tx,
                unreliable_tx,
            } => {
                if let Some(eid) = arena.spawn_truck(&mut commands, false, 0) {
                    let welcome = encode_welcome(WelcomeMsg {
                        my_id: eid,
                        ring1_radius: DEFAULT_RING1_RADIUS as u16,
                        tick_rate: TICK_RATE,
                    });
                    // Se envía por canal FIABLE dedicado: no compite con snapshots
                    let _ = reliable_tx.try_send(Bytes::copy_from_slice(&welcome));

                    arena.sessions.insert(
                        session_id,
                        HumanSession {
                            entity_id: eid,
                            ring1_radius: DEFAULT_RING1_RADIUS,
                            ring2_radius: DEFAULT_RING2_RADIUS,
                            far_cursor: 0,
                            ack_client_tick: 0,
                            input_queue: BTreeMap::new(),
                            fallback_input: CarInput::default(),
                            pending_reset: false,
                            _reliable_tx: reliable_tx,
                            unreliable_tx,
                            packet_scratch: vec![0u8; MAX_DATAGRAM_BYTES],
                        },
                    );
                    arena.sync_bot_population(&mut commands);
                    let total_active = arena.active.iter().filter(|&&a| a).count();
                    println!(
                        "[+] Piloto #{} conectado vía {} (humanos: {}, total pista: {})",
                        eid,
                        transport_name,
                        arena.sessions.len(),
                        total_active
                    );
                }
            }
            NetEvent::Inputs {
                session_id,
                latest_tick,
                frames,
            } => {
                if let Some(s) = arena.sessions.get_mut(&session_id) {
                    for (tick, inp) in frames {
                        if tick > s.ack_client_tick {
                            if inp.reset {
                                s.pending_reset = true;
                            }
                            s.input_queue.entry(tick).or_insert(inp);
                        }
                    }
                    while s.input_queue.len() > 8 {
                        s.input_queue.pop_first();
                    }
                    if latest_tick > s.ack_client_tick && s.input_queue.is_empty() {
                        s.ack_client_tick = latest_tick;
                    }
                }
            }
            NetEvent::Config {
                session_id,
                target_racers,
                ring1_radius,
            } => {
                let known = if let Some(s) = arena.sessions.get_mut(&session_id) {
                    s.ring1_radius = (ring1_radius as f32).clamp(25.0, 90.0);
                    s.ring2_radius = (s.ring1_radius * 2.8).clamp(80.0, 200.0);
                    true
                } else {
                    false
                };
                // target 0 = "sin cambio" (el cliente lo manda al ajustar solo su radio AoI). El
                // cambio no se aplica aquí: se guarda el último y se aplica abajo, como mucho uno por
                // segundo, porque cada uno puede crear o destruir ~1.500 cuerpos de Avian y cualquier
                // cliente anónimo podría alternar 50 y 1534 muchas veces por tick.
                if known && target_racers > 0 {
                    arena.pending_target_racers =
                        Some((target_racers as usize).clamp(50, MAX_ENTITIES - 2));
                }
            }
            NetEvent::Disconnected { session_id } => {
                if let Some(s) = arena.sessions.remove(&session_id) {
                    arena.despawn_truck(&mut commands, s.entity_id);
                    arena.sync_bot_population(&mut commands);
                    println!(
                        "[-] Piloto #{} desconectado (humanos: {})",
                        s.entity_id,
                        arena.sessions.len()
                    );
                }
            }
        }
    }

    if let Some(target) = arena.pending_target_racers {
        if arena.server_tick.wrapping_sub(arena.last_fleet_change_tick) >= TICK_RATE as u32 {
            arena.pending_target_racers = None;
            if target != arena.target_total_racers {
                arena.target_total_racers = target;
                arena.last_fleet_change_tick = arena.server_tick;
                arena.sync_bot_population(&mut commands);
            }
        }
    }

    // Extraer 1 frame del jitter buffer por cada humano conectado
    let mut human_cmds: HashMap<u16, (CarInput, bool)> = HashMap::with_capacity(arena.sessions.len());
    for s in arena.sessions.values_mut() {
        let rst = s.pending_reset;
        s.pending_reset = false;
        let inp = if let Some((tick, queued_inp)) = s.input_queue.pop_first() {
            s.ack_client_tick = tick;
            s.fallback_input = queued_inp;
            queued_inp
        } else {
            s.fallback_input
        };
        human_cmds.insert(s.entity_id, (inp, rst));
    }

    // Actualizar velocidades deseadas directamente sobre los componentes Avian 3D
    for (slot_id, mut tf, mut lin_vel) in &mut q_trucks {
        let idx = slot_id.0 as usize;
        if !arena.active[idx] {
            continue;
        }

        if arena.is_bot[idx] {
            arena.bot_timer[idx] -= TICK_DT;
            if arena.bot_timer[idx] <= 0.0 {
                arena.bot_timer[idx] = 2.0 + arena.rng.next_f32() * 4.5;
                arena.bot_lane[idx] = (arena.rng.next_f32() * 2.0 - 1.0) * (ROAD_HALF_WIDTH - 1.6);
            }

            let look_ahead = 11.0 + arena.car[idx].speed * 0.42;
            let aim = arena
                .track
                .sample_at_distance(arena.track_s[idx] + look_ahead, arena.bot_lane[idx]);
            let desired_yaw = (aim.x - tf.translation.x).atan2(aim.z - tf.translation.z);
            let yaw_err = normalize_angle(desired_yaw - arena.car[idx].yaw);

            let turn = (yaw_err * 3.0).clamp(-3.2, 3.2);
            arena.car[idx].yaw = normalize_angle(arena.car[idx].yaw + turn * TICK_DT);
            arena.steer_vis[idx] = (-yaw_err * 1.3).clamp(-1.0, 1.0);

            let corner_brake = (1.0 - yaw_err.abs() * 0.42).max(0.56);
            let target_spd = MAX_SPEED * arena.bot_skill[idx] * corner_brake;
            arena.car[idx].speed = lerp(arena.car[idx].speed, target_spd, TICK_DT * 2.2);
            arena.is_boosting[idx] = false;
            arena.is_drifting[idx] = yaw_err.abs() > 0.35 && arena.car[idx].speed > 14.0;

            lin_vel.0 = Vec3::new(
                arena.car[idx].yaw.sin() * arena.car[idx].speed,
                0.0,
                arena.car[idx].yaw.cos() * arena.car[idx].speed,
            );
        } else if let Some(&(mut inp, rst)) = human_cmds.get(&slot_id.0) {
            if rst {
                let sample = arena.track.sample_at_distance(arena.track_s[idx], 0.0);
                tf.translation = Vec3::new(sample.x, CAR_RADIUS, sample.z);
                lin_vel.0 = Vec3::ZERO;
                arena.car[idx] = CarState {
                    x: sample.x,
                    z: sample.z,
                    yaw: sample.yaw,
                    speed: 0.0,
                    seg_hint: Some(sample.seg_idx),
                };
                continue;
            }
            inp.reset = false;
            let mut st = arena.car[idx];
            let (vx, vz) = step_car_kinematics(&mut st, inp, TICK_DT);
            arena.car[idx] = st;
            arena.steer_vis[idx] = inp.steer;
            arena.is_boosting[idx] = inp.boost && st.speed > 5.0;
            arena.is_drifting[idx] = inp.steer.abs() > 0.5 && st.speed > 15.0;
            lin_vel.0 = Vec3::new(vx, 0.0, vz);
        }
    }
}

/// Fase 2 (después del solver paralelo de Avian 3D): lee `Transform` resueltos, calcula el
/// ranking O(N log N) una sola vez y construye en paralelo (`ComputeTaskPool`) los paquetes
/// del AoI de 3 Anillos para todos los humanos conectados.
fn post_physics_broadcast_system(
    mut arena: ResMut<ArenaMeta>,
    mut q_trucks: Query<(&TruckSlotId, &mut Transform, &mut LinearVelocity)>,
) {
    let total_len = arena.track.total_length;
    let max_lat = WALL_HALF_WIDTH - CAR_RADIUS;

    arena.grid.clear();
    arena.active_ids_dense.clear();

    let mut pos_x_arr = [0.0_f32; MAX_ENTITIES];
    let mut pos_z_arr = [0.0_f32; MAX_ENTITIES];

    for (slot_id, mut tf, mut lin_vel) in &mut q_trucks {
        let id = slot_id.0;
        let idx = id as usize;
        if !arena.active[idx] {
            continue;
        }

        let mut rx = tf.translation.x;
        let mut rz = tf.translation.z;
        let proj = arena.track.project(rx, rz, arena.car[idx].seg_hint);
        arena.car[idx].seg_hint = Some(proj.seg_idx);

        if proj.lateral.abs() > max_lat {
            let sign = proj.lateral.signum();
            let excess = proj.lateral.abs() - max_lat;
            rx -= proj.rx * sign * excess;
            rz -= proj.rz * sign * excess;
            tf.translation.x = rx;
            tf.translation.z = rz;
            lin_vel.0 *= 0.84;
            arena.car[idx].speed *= 0.84;
        } else {
            arena.car[idx].speed =
                lin_vel.0.x * arena.car[idx].yaw.sin() + lin_vel.0.z * arena.car[idx].yaw.cos();
        }

        let prev_s = arena.track_s[idx];
        arena.track_s[idx] = proj.s;
        if prev_s > total_len * 0.8 && proj.s < total_len * 0.2 {
            arena.lap[idx] = arena.lap[idx].saturating_add(1);
        } else if prev_s < total_len * 0.2 && proj.s > total_len * 0.8 && arena.lap[idx] > 1 {
            arena.lap[idx] -= 1;
        }
        arena.total_progress[idx] = (arena.lap[idx] as f32 - 1.0) * total_len + proj.s;

        arena.car[idx].x = rx;
        arena.car[idx].z = rz;
        pos_x_arr[idx] = rx;
        pos_z_arr[idx] = rz;

        arena.grid.insert(id, rx, rz);
        arena.active_ids_dense.push(id);
    }

    let total_racers = arena.active_ids_dense.len() as u16;

    // 1. Ranking global único en O(N log N) fuera del bucle de sesiones
    let mut sorted_ids = arena.active_ids_dense.clone();
    sorted_ids.sort_unstable_by(|&a, &b| {
        arena.total_progress[b as usize].total_cmp(&arena.total_progress[a as usize])
    });
    for (pos, &id) in sorted_ids.iter().enumerate() {
        arena.rank_by_id[id as usize] = (pos + 1) as u16;
    }

    let tick_us = (arena.sim_start_instant.elapsed().as_micros() as u64).min(65535) as u16;
    if arena.sessions.is_empty() {
        return;
    }

    // 2. Construcción paralela de snapshots AoI en 3 Anillos en `ComputeTaskPool`
    let ArenaMeta {
        ref grid,
        ref active_ids_dense,
        ref is_bot,
        ref car,
        ref steer_vis,
        ref is_boosting,
        ref is_drifting,
        ref color_idx,
        ref lap,
        ref rank_by_id,
        ref mut sessions,
        server_tick,
        ..
    } = *arena;

    let mut session_refs: Vec<&mut HumanSession> = sessions.values_mut().collect();

    ComputeTaskPool::get().scope(|scope| {
        for session in session_refs.iter_mut() {
            let pos_x_ref = &pos_x_arr;
            let pos_z_ref = &pos_z_arr;

            scope.spawn(async move {
                let my_id = session.entity_id;
                let my_idx = my_id as usize;
                let my_x = pos_x_ref[my_idx];
                let my_z = pos_z_ref[my_idx];

                let mut near_ids = Vec::with_capacity(MAX_RING1_COUNT);
                let mut mid_ids = Vec::with_capacity(MAX_RING2_COUNT);

                grid.query_rings_1_and_2(
                    my_x,
                    my_z,
                    session.ring1_radius,
                    session.ring2_radius,
                    server_tick,
                    pos_x_ref,
                    pos_z_ref,
                    my_id,
                    MAX_RING1_COUNT,
                    MAX_RING2_COUNT,
                    &mut near_ids,
                    &mut mid_ids,
                );

                // Presupuesto restante en el datagrama (< 1180 B) para el Anillo 3 (horizonte lejano)
                let used_bytes = SNAPSHOT_HEADER_BYTES
                    + near_ids.len() * NEAR_RECORD_BYTES
                    + mid_ids.len() * MID_RECORD_BYTES;
                let max_far = MAX_DATAGRAM_BYTES
                    .saturating_sub(used_bytes)
                    / FAR_RECORD_BYTES;
                let max_far = max_far.min(180);

                // Ids ya enviados en este tick por los anillos 1 y 2. El anillo 3 rota sobre todos
                // los demás, también los que están dentro de R2 pero no cupieron en los topes: antes
                // solo admitía d > R2 y esos camiones no se enviaban nunca.
                let mut sent = [0u64; MAX_ENTITIES.div_ceil(64)];
                for &id in near_ids.iter().chain(mid_ids.iter()) {
                    let i = id as usize;
                    sent[i >> 6] |= 1u64 << (i & 63);
                }
                let mut far_ids = Vec::with_capacity(max_far);
                let dense_len = active_ids_dense.len();

                if dense_len > 0 && max_far > 0 {
                    let mut scanned = 0;
                    while scanned < dense_len && far_ids.len() < max_far {
                        let cursor = (session.far_cursor + scanned) % dense_len;
                        let cand_id = active_ids_dense[cursor];
                        scanned += 1;

                        if cand_id == my_id {
                            continue;
                        }
                        let cidx = cand_id as usize;
                        if sent[cidx >> 6] & (1u64 << (cidx & 63)) == 0 {
                            far_ids.push(cand_id);
                        }
                    }
                    session.far_cursor = (session.far_cursor + scanned) % dense_len;
                }

                let buf = &mut session.packet_scratch;
                write_snapshot_header(
                    buf,
                    SnapshotHeader {
                        server_tick,
                        ack_client_tick: session.ack_client_tick,
                        total_racers,
                        tick_duration_us: tick_us,
                        my_rank: rank_by_id[my_idx],
                        my_lap: lap[my_idx],
                        my_speed_mps: car[my_idx].speed,
                        near_count: near_ids.len() as u8,
                        mid_count: mid_ids.len() as u8,
                        far_count: far_ids.len() as u8,
                    },
                );

                let make_flags = |eidx: usize| -> u8 {
                    (if is_bot[eidx] { FLAG_IS_BOT } else { 0 })
                        | (if is_boosting[eidx] { FLAG_IS_BOOSTING } else { 0 })
                        | (if is_drifting[eidx] { FLAG_IS_DRIFTING } else { 0 })
                        | ((color_idx[eidx] & COLOR_MASK) << COLOR_SHIFT)
                };

                let mut off = SNAPSHOT_HEADER_BYTES;
                for &eid in &near_ids {
                    let eidx = eid as usize;
                    off = write_near_record(
                        buf,
                        off,
                        NearEntity {
                            id: eid,
                            x: car[eidx].x,
                            z: car[eidx].z,
                            yaw: car[eidx].yaw,
                            speed_mps: car[eidx].speed,
                            flags: make_flags(eidx),
                            steer: steer_vis[eidx],
                        },
                    );
                }
                for &eid in &mid_ids {
                    let eidx = eid as usize;
                    off = write_mid_record(
                        buf,
                        off,
                        MidEntity {
                            id: eid,
                            x: car[eidx].x,
                            z: car[eidx].z,
                            yaw: car[eidx].yaw,
                            speed_mps: car[eidx].speed,
                            flags: make_flags(eidx),
                        },
                    );
                }
                for &eid in &far_ids {
                    let eidx = eid as usize;
                    off = write_far_record(
                        buf,
                        off,
                        FarEntity {
                            id: eid,
                            x: car[eidx].x,
                            z: car[eidx].z,
                            yaw: car[eidx].yaw,
                            speed_mps: car[eidx].speed,
                            flags: make_flags(eidx),
                        },
                    );
                }

                let _ = session.unreliable_tx.send(Bytes::copy_from_slice(&buf[..off]));
            });
        }
    });
}

fn dispatch_incoming_packet(session_id: u32, raw: &[u8], inbox: &Arc<Mutex<Vec<NetEvent>>>) {
    if raw.is_empty() {
        return;
    }
    match raw[0] {
        MSG_INPUT => {
            if let Some((latest_tick, frames)) = decode_redundant_inputs(raw) {
                inbox.lock().unwrap().push(NetEvent::Inputs {
                    session_id,
                    latest_tick,
                    frames,
                });
            }
        }
        MSG_CONFIG => {
            if let Some((target_racers, ring1_radius)) = decode_config(raw) {
                inbox.lock().unwrap().push(NetEvent::Config {
                    session_id,
                    target_racers,
                    ring1_radius,
                });
            }
        }
        _ => {}
    }
}

async fn run_cert_hash_http_server(cert_hash: [u8; 32]) {
    let addr = SocketAddr::new(IpAddr::V4(Ipv4Addr::UNSPECIFIED), CERT_PORT);
    let Ok(listener) = TcpListener::bind(addr).await else {
        return;
    };

    loop {
        if let Ok((mut socket, _)) = listener.accept().await {
            tokio::spawn(async move {
                let mut req_buf = [0u8; 512];
                let _ = socket.read(&mut req_buf).await;
                let headers = concat!(
                    "HTTP/1.1 200 OK\r\n",
                    "Content-Type: application/octet-stream\r\n",
                    "Access-Control-Allow-Origin: *\r\n",
                    "Cache-Control: no-store\r\n",
                    "Content-Length: 32\r\n",
                    "Connection: close\r\n\r\n"
                );
                let _ = socket.write_all(headers.as_bytes()).await;
                let _ = socket.write_all(&cert_hash).await;
            });
        }
    }
}

#[cfg(feature = "webtransport")]
async fn run_webtransport_server(
    inbox: Arc<Mutex<Vec<NetEvent>>>,
    next_id: Arc<std::sync::atomic::AtomicU32>,
) {
    use std::sync::atomic::Ordering;
    use wtransport::{Endpoint, Identity, ServerConfig};

    let identity = match Identity::self_signed(["localhost", "127.0.0.1", "::1"]) {
        Ok(id) => id,
        Err(e) => {
            eprintln!("[!] Error creando certificado WebTransport: {:?}", e);
            return;
        }
    };

    let cert_hash: [u8; 32] = *identity.certificate_chain().as_slice()[0].hash().as_ref();
    tokio::spawn(run_cert_hash_http_server(cert_hash));

    let bind_addr = SocketAddr::new(IpAddr::V4(Ipv4Addr::UNSPECIFIED), WT_PORT);
    let config = ServerConfig::builder()
        .with_bind_address(bind_addr)
        .with_identity(identity)
        .keep_alive_interval(Some(Duration::from_secs(3)))
        .build();

    let server = match Endpoint::server(config) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("[!] Error abriendo Endpoint WebTransport UDP {}: {:?}", WT_PORT, e);
            return;
        }
    };

    println!(
        "⚡ WebTransport (Streams QUIC fiables + Datagramas AoI 3-Anillos) en https://127.0.0.1:{}",
        WT_PORT
    );

    loop {
        let incoming = server.accept().await;
        let inbox_clone = inbox.clone();
        let session_id = next_id.fetch_add(1, Ordering::Relaxed);

        tokio::spawn(async move {
            let Ok(req) = incoming.await else { return };
            let Ok(conn) = req.accept().await else { return };

            let (rel_tx, mut rel_rx) = mpsc::channel::<Bytes>(16);
            let (unrel_tx, mut unrel_rx) = watch::channel(Bytes::new());

            inbox_clone.lock().unwrap().push(NetEvent::Connected {
                session_id,
                transport_name: "WebTransport (QUIC/UDP)",
                reliable_tx: rel_tx,
                unreliable_tx: unrel_tx,
            });

            // Tarea 1: Enviar mensajes críticos (MSG_WELCOME) por Stream Unidireccional FIABLE
            let conn_rel = conn.clone();
            let rel_send_task = tokio::spawn(async move {
                while let Some(pkt) = rel_rx.recv().await {
                    if let Ok(opening) = conn_rel.open_uni().await {
                        if let Ok(mut stream) = opening.await {
                            let _ = stream.write_all(&pkt).await;
                            let _ = stream.finish().await;
                        }
                    }
                }
            });

            // Tarea 2: Enviar snapshots de 3 anillos por Datagramas QUIC NO FIABLES
            let conn_dgram = conn.clone();
            let dgram_send_task = tokio::spawn(async move {
                while unrel_rx.changed().await.is_ok() {
                    let payload = unrel_rx.borrow_and_update().clone();
                    if !payload.is_empty() && conn_dgram.send_datagram(&payload).is_err() {
                        break;
                    }
                }
            });

            // Tarea 3: Recibir streams fiables entrantes (MSG_CONFIG)
            let conn_uni_in = conn.clone();
            let inbox_uni = inbox_clone.clone();
            let uni_recv_task = tokio::spawn(async move {
                while let Ok(mut stream) = conn_uni_in.accept_uni().await {
                    let mut buf = Vec::with_capacity(64);
                    if stream.read_to_end(&mut buf).await.is_ok() {
                        dispatch_incoming_packet(session_id, &buf, &inbox_uni);
                    }
                }
            });

            // Bucle principal: recibir datagramas de input redundante (MSG_INPUT)
            while let Ok(dgram) = conn.receive_datagram().await {
                dispatch_incoming_packet(session_id, &dgram, &inbox_clone);
            }

            rel_send_task.abort();
            dgram_send_task.abort();
            uni_recv_task.abort();
            inbox_clone
                .lock()
                .unwrap()
                .push(NetEvent::Disconnected { session_id });
        });
    }
}

fn guess_mime_type(path: &str) -> &'static str {
    if path.ends_with(".html") {
        "text/html; charset=utf-8"
    } else if path.ends_with(".wasm") {
        "application/wasm"
    } else if path.ends_with(".js") || path.ends_with(".mjs") {
        "application/javascript; charset=utf-8"
    } else if path.ends_with(".wgsl") || path.ends_with(".wesl") {
        "text/plain; charset=utf-8"
    } else if path.ends_with(".css") {
        "text/css; charset=utf-8"
    } else if path.ends_with(".json") {
        "application/json"
    } else if path.ends_with(".png") {
        "image/png"
    } else {
        "application/octet-stream"
    }
}

/// Tope de conexiones TCP abiertas a la vez (HTTP + WebSocket) para que una avalancha no agote la memoria.
const MAX_OPEN_CONNECTIONS: usize = 2048;
/// Plazo sin avanzar al enviar una respuesta: libera la conexión si el cliente deja de leer.
const WRITE_IDLE_TIMEOUT: Duration = Duration::from_secs(30);
/// Tiempo máximo para recibir la cabecera de una conexión nueva o completar el handshake WebSocket.
const FIRST_READ_TIMEOUT: Duration = Duration::from_secs(10);
/// Tamaño máximo de mensaje y de frame WebSocket entrante.
const MAX_WS_MESSAGE_BYTES: usize = 64 * 1024;

/// Cuenta una conexión abierta mientras vive.
struct ConnGuard(Arc<std::sync::atomic::AtomicUsize>);

impl ConnGuard {
    fn new(counter: Arc<std::sync::atomic::AtomicUsize>) -> Self {
        counter.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        Self(counter)
    }
}

impl Drop for ConnGuard {
    fn drop(&mut self) {
        self.0.fetch_sub(1, std::sync::atomic::Ordering::Relaxed);
    }
}

/// Trunk pone en el nombre un hash de contenido en hex (`client-1be0e17dbafba43e_bg.wasm`): esos
/// archivos no cambian nunca y se pueden cachear un año. El resto (index.html, assets/) no. El hash
/// es un u64 sin ceros a la izquierda, así que puede tener menos de 16 cifras (visto: 15).
fn has_content_hash(rel: &str) -> bool {
    let name = rel.rsplit('/').next().unwrap_or(rel);
    name.split(['-', '_', '.']).any(|part| {
        (12..=16).contains(&part.len()) && part.bytes().all(|b| b.is_ascii_hexdigit())
    })
}

/// Caché en memoria de los archivos con hash de contenido. Todas las respuestas comparten los mismos
/// `Bytes`: sin ella, cada descarga del .wasm reservaba su propia copia de ~26 MB y unas decenas de
/// conexiones que no leen podían agotar la memoria de la instancia. Un nombre con hash nunca cambia
/// de contenido, así que no hay que invalidar nada; el resto (index.html, shaders) pesa poco y se lee
/// de disco en cada petición, para que un `trunk build` en desarrollo se vea sin reiniciar. Las
/// entradas de builds que ya no están en dist se descartan al guardar una nueva.
type StaticCache = Arc<Mutex<HashMap<String, Bytes>>>;

/// Normaliza la ruta pedida a una ruta relativa de `STATIC_DIR` ("/" → index.html), sin query.
/// Quita segmentos vacíos y "." (así `/./x.wasm` y `//x.wasm` son la misma entrada de la caché) y
/// rechaza lo que podría salir de la carpeta: "..", "\" y ":" (en Windows `C:/...` es absoluta y
/// `Path::join` saldría de dist). También rechaza los segmentos que empiezan por punto: trunk deja
/// en dist su carpeta de trabajo `.stage` (con builds a medias) y su `.trunk-lock`.
fn normalize_static_path(req_path: &str) -> Option<String> {
    let clean = req_path.split(['?', '#']).next().unwrap_or("/");
    if clean.contains("..") || clean.contains('\\') || clean.contains(':') {
        return None;
    }
    let parts: Vec<&str> = clean
        .split('/')
        .filter(|seg| !seg.is_empty() && *seg != ".")
        .collect();
    if parts.iter().any(|seg| seg.starts_with('.')) {
        return None;
    }
    if parts.is_empty() {
        Some("index.html".to_string())
    } else {
        Some(parts.join("/"))
    }
}

/// Archivo estático listo para enviar: tipo MIME, cuerpo y si se puede cachear para siempre.
struct StaticAsset {
    mime: &'static str,
    body: Bytes,
    immutable: bool,
}

/// Resuelve de forma segura un archivo dentro de `dist_dir`. E/S bloqueante: llamar desde
/// `spawn_blocking`.
fn read_static_asset(dist_dir: &str, req_path: &str, cache: &StaticCache) -> Option<StaticAsset> {
    let rel = normalize_static_path(req_path)?;
    let full = std::path::Path::new(dist_dir).join(&rel);
    if full.is_file() {
        // Windows y macOS no distinguen mayúsculas, y Windows ignora el punto final y acepta nombres
        // cortos 8.3 (`CLIENT~1.WAS`): sin esta comprobación, `/CLIENT-….WASM.` o `/ASSETS/x.png`
        // abrían el mismo archivo y cada variante creaba otra entrada de 26 MB en la caché. Se exige
        // la ruta exacta (carpetas incluidas), como en Linux, donde esas variantes dan 404.
        let real = std::fs::canonicalize(&full).ok()?;
        if !real.ends_with(std::path::Path::new(&rel)) {
            return None;
        }
        let mime = guess_mime_type(&rel);
        let immutable = has_content_hash(&rel);
        if !immutable {
            let body = Bytes::from(std::fs::read(&full).ok()?);
            return Some(StaticAsset { mime, body, immutable });
        }
        // Se lee con el lock tomado: con la caché fría (tras cada arranque o despliegue), N peticiones
        // simultáneas hacían N lecturas y retenían N copias. Así lee solo la primera; las demás esperan
        // unos milisegundos y comparten sus `Bytes`.
        let mut cache = cache.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(body) = cache.get(&rel) {
            return Some(StaticAsset { mime, body: body.clone(), immutable });
        }
        let body = Bytes::from(std::fs::read(&full).ok()?);
        // Cada `trunk build` borra de dist la versión anterior: sin esto, en desarrollo cada build
        // dejaba ~26 MB retenidos hasta reiniciar.
        cache.retain(|k, _| std::path::Path::new(dist_dir).join(k).is_file());
        cache.insert(rel, body.clone());
        return Some(StaticAsset { mime, body, immutable });
    }
    // Un archivo con extensión que no existe (p. ej. el `.meta` que pide el AssetServer de Bevy)
    // debe dar 404, no index.html: si no, Bevy intenta leer HTML como metadatos y descarta el asset.
    if rel.rsplit('/').next().unwrap_or(&rel).contains('.') {
        return None;
    }
    // SPA fallback a index.html (solo rutas sin extensión). Nunca cacheable: una ruta como
    // /client-<hash> guardaría para siempre un index.html que apunta a una versión vieja.
    let idx = std::path::Path::new(dist_dir).join("index.html");
    let body = Bytes::from(std::fs::read(&idx).ok()?);
    Some(StaticAsset {
        mime: "text/html; charset=utf-8",
        body,
        immutable: false,
    })
}

/// Escribe por trozos de 64 KiB, cada uno con `WRITE_IDLE_TIMEOUT`. Devuelve false si el cliente dejó
/// de leer o se cortó la conexión.
async fn write_with_idle_timeout(stream: &mut tokio::net::TcpStream, data: &[u8]) -> bool {
    for chunk in data.chunks(64 * 1024) {
        match tokio::time::timeout(WRITE_IDLE_TIMEOUT, stream.write_all(chunk)).await {
            Ok(Ok(())) => {}
            _ => return false,
        }
    }
    true
}

/// Servidor unificado en un único puerto (`PORT` de entorno o `WS_PORT` 8081):
/// - Si la petición HTTP incluye `Upgrade: websocket` (ej. `/ws` o `/`), acepta la sesión binaria del juego.
/// - Si es una petición HTTP normal (`GET /`, `.wasm`, `.js`, shaders), sirve `STATIC_DIR` (`client/dist`),
///   permitiendo desplegar Servidor + Cliente en 1 solo contenedor Railway / Render / Fly.io / Codespaces.
async fn run_unified_http_and_ws_server(
    inbox: Arc<Mutex<Vec<NetEvent>>>,
    next_id: Arc<std::sync::atomic::AtomicU32>,
) {
    use std::sync::atomic::Ordering;

    let port: u16 = std::env::var("PORT")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(WS_PORT);

    let static_dir = std::env::var("STATIC_DIR").unwrap_or_else(|_| "client/dist".to_string());

    let addr = SocketAddr::new(IpAddr::V4(Ipv4Addr::UNSPECIFIED), port);
    let listener = match TcpListener::bind(addr).await {
        Ok(listener) => listener,
        Err(e) => {
            eprintln!("[!] No se pudo abrir el puerto {}: {:?}", port, e);
            std::process::exit(1);
        }
    };

    println!(
        "🌐 Servidor Unificado HTTP + WebSocket activo en http://0.0.0.0:{} (WS en /ws, estáticos desde '{}')",
        port, static_dir
    );

    let open_conns = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let static_cache: StaticCache = Arc::new(Mutex::new(HashMap::new()));

    loop {
        let (mut stream, _) = match listener.accept().await {
            Ok(conn) => conn,
            Err(e) => {
                // Un error de accept (p. ej. EMFILE) es transitorio: no debe apagar la red.
                eprintln!("[!] accept falló: {:?}", e);
                tokio::time::sleep(Duration::from_millis(100)).await;
                continue;
            }
        };
        if open_conns.load(Ordering::Relaxed) >= MAX_OPEN_CONNECTIONS {
            continue; // se cierra al soltar `stream`
        }
        let conn_guard = ConnGuard::new(open_conns.clone());
        let _ = stream.set_nodelay(true);
        let inbox_clone = inbox.clone();
        let static_dir_clone = static_dir.clone();
        let static_cache_clone = static_cache.clone();
        let session_id = next_id.fetch_add(1, Ordering::Relaxed);

        tokio::spawn(async move {
            let _conn_guard = conn_guard;
            // Inspeccionar cabecera sin consumir el stream para distinguir HTTP GET vs WebSocket Upgrade
            let mut peek_buf = [0u8; 1024];
            let Ok(Ok(n)) = tokio::time::timeout(FIRST_READ_TIMEOUT, stream.peek(&mut peek_buf)).await
            else {
                return;
            };
            if n == 0 {
                return;
            }

            let head_str = String::from_utf8_lossy(&peek_buf[..n]);
            let head_lower = head_str.to_ascii_lowercase();
            let is_ws_upgrade =
                head_lower.contains("upgrade: websocket") || head_lower.starts_with("get /ws ");

            if !is_ws_upgrade {
                // Leer la cabecera entera (hasta \r\n\r\n, máx. 16 KiB): si al cerrar quedan bytes sin
                // leer, Linux responde con RST y un proxy (Railway) puede perder la respuesta.
                let mut req = Vec::with_capacity(2048);
                let mut chunk = [0u8; 2048];
                loop {
                    let Ok(Ok(rn)) =
                        tokio::time::timeout(FIRST_READ_TIMEOUT, stream.read(&mut chunk)).await
                    else {
                        return;
                    };
                    if rn == 0 {
                        break;
                    }
                    req.extend_from_slice(&chunk[..rn]);
                    if req.windows(4).any(|w| w == b"\r\n\r\n") || req.len() >= 16 * 1024 {
                        break;
                    }
                }
                let req_line = String::from_utf8_lossy(&req);
                let path = req_line
                    .lines()
                    .next()
                    .and_then(|l| l.split_whitespace().nth(1))
                    .unwrap_or("/");

                // Respuestas con CRLF y `Connection: close`, como pide HTTP/1.1 (un proxy estricto
                // rechaza cabeceras terminadas solo en LF).
                if path == "/healthz" {
                    let resp = b"HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nContent-Length: 2\r\nConnection: close\r\n\r\nok";
                    let _ = stream.write_all(resp).await;
                } else if let Some(asset) = {
                    // E/S de disco bloqueante (el .wasm pesa ~26 MB): fuera de los hilos de tokio.
                    let dir = static_dir_clone.clone();
                    let req_path = path.to_string();
                    let cache = static_cache_clone.clone();
                    tokio::task::spawn_blocking(move || read_static_asset(&dir, &req_path, &cache))
                        .await
                        .ok()
                        .flatten()
                } {
                    let cache_control = if asset.immutable {
                        "public, max-age=31536000, immutable"
                    } else {
                        "no-cache"
                    };
                    let header = format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: {}\r\nCache-Control: {}\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                        asset.mime,
                        cache_control,
                        asset.body.len()
                    );
                    if !write_with_idle_timeout(&mut stream, header.as_bytes()).await
                        || !write_with_idle_timeout(&mut stream, &asset.body).await
                    {
                        return;
                    }
                } else {
                    let msg = b"Bevy 0.20 Server OK (ejecuta trunk serve en client/ o compila client/dist para servir la web aqui)";
                    let header = format!(
                        "HTTP/1.1 404 Not Found\r\nContent-Type: text/plain; charset=utf-8\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                        msg.len()
                    );
                    let _ = stream.write_all(header.as_bytes()).await;
                    let _ = stream.write_all(msg).await;
                }
                let _ = stream.shutdown().await;
                return;
            }

            // Upgrade a WebSocket binario del juego. Los mensajes del protocolo ocupan pocos bytes:
            // el tope evita que un cliente reserve hasta 64 MiB por mensaje (valor por defecto).
            let ws_config = tokio_tungstenite::tungstenite::protocol::WebSocketConfig::default()
                .read_buffer_size(4 * 1024)
                .max_message_size(Some(MAX_WS_MESSAGE_BYTES))
                .max_frame_size(Some(MAX_WS_MESSAGE_BYTES));
            let Ok(Ok(ws)) = tokio::time::timeout(
                FIRST_READ_TIMEOUT,
                tokio_tungstenite::accept_async_with_config(stream, Some(ws_config)),
            )
            .await
            else {
                return;
            };
            let (mut ws_write, mut ws_read) = ws.split();
            let (rel_tx, mut rel_rx) = mpsc::channel::<Bytes>(16);
            let (unrel_tx, mut unrel_rx) = watch::channel(Bytes::new());

            inbox_clone.lock().unwrap().push(NetEvent::Connected {
                session_id,
                transport_name: "WebSocket (WSS/WS Cloud)",
                reliable_tx: rel_tx,
                unreliable_tx: unrel_tx,
            });

            let send_task = tokio::spawn(async move {
                loop {
                    tokio::select! {
                        biased;
                        Some(rel_pkt) = rel_rx.recv() => {
                            if ws_write.send(Message::Binary(rel_pkt.to_vec().into())).await.is_err() {
                                break;
                            }
                        }
                        Ok(()) = unrel_rx.changed() => {
                            let snap = unrel_rx.borrow_and_update().clone();
                            if !snap.is_empty()
                                && ws_write.send(Message::Binary(snap.to_vec().into())).await.is_err()
                            {
                                break;
                            }
                        }
                        else => break,
                    }
                }
            });

            while let Some(Ok(msg)) = ws_read.next().await {
                if let Message::Binary(bin) = msg {
                    dispatch_incoming_packet(session_id, &bin, &inbox_clone);
                }
            }

            send_task.abort();
            inbox_clone
                .lock()
                .unwrap()
                .push(NetEvent::Disconnected { session_id });
        });
    }
}

fn main() {
    let inbox = Arc::new(Mutex::new(Vec::<NetEvent>::with_capacity(512)));
    let inbox_net = inbox.clone();

    std::thread::spawn(move || {
        let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(move || {
            let rt = tokio::runtime::Builder::new_multi_thread()
                .enable_all()
                .build()
                .expect("Tokio runtime");

            rt.block_on(async move {
                let next_id = Arc::new(std::sync::atomic::AtomicU32::new(1));
                #[cfg(feature = "webtransport")]
                tokio::spawn(run_webtransport_server(inbox_net.clone(), next_id.clone()));

                run_unified_http_and_ws_server(inbox_net, next_id).await;
            });
        }));
        // Sin red el proceso no sirve: salir para que la plataforma (restartPolicy ON_FAILURE) lo
        // reinicie en vez de dejarlo vivo y sordo.
        eprintln!(
            "[!] El hilo de red terminó ({}); se cierra el proceso.",
            if outcome.is_err() { "pánico" } else { "sin error" }
        );
        std::process::exit(1);
    });

    println!(
        "🏁 Bevy 0.20 Headless + Avian 0.8 (Graph-Coloring Paralelo) @ {} Hz | {}–{} camiones",
        TICK_RATE, DEFAULT_TOTAL_RACERS, MAX_ENTITIES - 2
    );

    let track = TrackData::build();

    App::new()
        .add_plugins((
            MinimalPlugins.set(ScheduleRunnerPlugin::run_loop(Duration::from_millis(4))),
            TransformPlugin,
            AssetPlugin::default(),
            ScenePlugin,
            DiagnosticsPlugin,
            PhysicsPlugins::default(),
        ))
        .init_asset::<Mesh>()
        .insert_resource(Gravity(Vec3::ZERO))
        .insert_resource(SubstepCount(4))
        .insert_resource(Time::<Fixed>::from_hz(TICK_RATE as f64))
        .insert_resource(NetInbox(inbox))
        .insert_resource(ArenaMeta::new(track))
        .add_systems(Startup, setup_static_walls_system)
        .add_systems(FixedUpdate, pre_physics_driver_system)
        .add_systems(FixedLast, post_physics_broadcast_system)
        .run();
}
