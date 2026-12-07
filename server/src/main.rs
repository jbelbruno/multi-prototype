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
use shared::physics::{
    normalize_angle, resolve_wall, step_car_predicted_with_neighbors, turn_capacity, CarInput,
    CarState, NeighborSphere,
};
use shared::protocol::*;
use shared::spatial_hash::SpatialHashGrid;
use shared::track::{bot_cruise_speed, TrackData};

/// Inputs como mucho en la cola de un jugador (2 s); los más viejos se descartan.
const MAX_INPUT_QUEUE: usize = 40;
/// Con más inputs que estos en la cola se simulan dos ticks del jugador en uno del servidor.
const CATCHUP_INPUT_DEPTH: usize = 4;
/// Un input más de 3 s por delante del último tick simulado resincroniza la cola.
const MAX_INPUT_LEAD: u32 = 60;
/// Radio (m) en el que se buscan los camiones que pueden tocar a un humano en un tick.
const HUMAN_CONTACT_QUERY_RADIUS: f32 = 9.0;
// IA de los bots. Con 800 camiones en ~630 m de pista hay uno cada ~5 m por carril: cualquier regla
// de "seguir al de delante" acaba en un atasco que llena la pista (se probó: los bots se quedaban
// arrastrándose o parados). Así que no frenan por los demás bots; evitan los conflictos: cambian a
// carriles cercanos, se apartan de los que llevan al lado, frenan solo por las curvas y nunca embisten
// a un humano.
/// Distancia (m) entre centros por debajo de la cual un bot se aparta de un camión que lleva al lado.
const BOT_SEPARATION: f32 = 2.6;
/// Distancia (m) por delante, sobre la pista, a la que un bot ve a un jugador humano para rodearlo.
const BOT_HUMAN_LOOKAHEAD: f32 = 30.0;
/// Un humano por debajo de esta velocidad (m/s), o recién colocado, es transparente para los bots: si
/// no, era una roca en mitad del tráfico contra la que rebotaban en casi cada tick.
const HUMAN_GHOST_SPEED: f32 = 3.0;
/// Ticks (2 s) que un humano es transparente para los bots al entrar o tras un reset.
const HUMAN_GHOST_TICKS: u32 = 40;
/// Capas de colisión de Avian (los muros quedan en la capa por defecto).
const LAYER_BOT: u32 = 1 << 1;
const LAYER_HUMAN: u32 = 1 << 2;

fn human_layers(ghost: bool) -> CollisionLayers {
    // Los humanos solo chocan con los bots en Avian: con los muros y entre ellos los resuelve la
    // física compartida (son cinemáticos).
    CollisionLayers::from_bits(LAYER_HUMAN, if ghost { 0 } else { LAYER_BOT })
}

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
    /// Último tick del cliente simulado. El siguiente es siempre `ack_client_tick + 1`, haya llegado
    /// su input o no (ver `pre_physics_driver_system`).
    ack_client_tick: u32,
    /// Jitter buffer ordenado por `client_tick` alimentado por los paquetes redundantes de 4 ticks.
    input_queue: BTreeMap<u32, CarInput>,
    /// Input para un tick cuyo input no llegó a tiempo: el más nuevo recibido.
    fallback_input: CarInput,
    /// Tick más nuevo recibido, aunque llegara tarde.
    newest_tick: u32,
    /// Último tick con reset aplicado: las copias redundantes de un reset no lo repiten.
    last_reset_tick: u32,
    /// Un reset llegó tarde (su tick ya se había simulado sin él): se aplica en el siguiente.
    pending_reset: bool,
    /// Tick del cliente en el que se aplicó su último reset (va en el snapshot: `reset_age`).
    reset_applied_tick: Option<u32>,
    /// `server_tick` del último paquete de inputs.
    last_input_server_tick: u32,
    /// Ticks simulados sin input (cola vacía) desde el último snapshot.
    starved: u8,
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

    /// Carril actual de cada bot (se desplaza hacia `bot_lane_target`) y el que busca.
    bot_lane: Vec<f32>,
    bot_lane_target: Vec<f32>,
    bot_timer: Vec<f32>,
    /// Desvío lateral (m) de cada camión respecto al eje de la pista, y su velocidad (m/s) a lo largo
    /// de ella (negativa en contramano), del último tick.
    track_lat: Vec<f32>,
    track_v: Vec<f32>,
    /// Ritmo de giro (rad/s) de cada bot: cambia de forma gradual.
    bot_turn: Vec<f32>,
    /// Empuje lateral (m/s) de cada bot para separarse de los camiones de al lado, y el humano más
    /// cercano por delante en su zona: distancia (INFINITY = ninguno), desvío lateral, velocidad a lo
    /// largo de la pista y si es transparente.
    bot_push: Vec<f32>,
    bot_h_gap: Vec<f32>,
    bot_h_lat: Vec<f32>,
    bot_h_speed: Vec<f32>,
    bot_h_ghost: Vec<bool>,
    /// Tick del servidor hasta el que cada humano es transparente para los bots, y si lo es ahora.
    ghost_until: Vec<u32>,
    is_ghost: Vec<bool>,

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
            bot_lane_target: vec![0.0; MAX_ENTITIES],
            bot_timer: vec![1.0; MAX_ENTITIES],
            track_lat: vec![0.0; MAX_ENTITIES],
            track_v: vec![0.0; MAX_ENTITIES],
            bot_turn: vec![0.0; MAX_ENTITIES],
            bot_push: vec![0.0; MAX_ENTITIES],
            bot_h_gap: vec![f32::INFINITY; MAX_ENTITIES],
            bot_h_lat: vec![0.0; MAX_ENTITIES],
            bot_h_speed: vec![0.0; MAX_ENTITIES],
            bot_h_ghost: vec![false; MAX_ENTITIES],
            ghost_until: vec![0; MAX_ENTITIES],
            is_ghost: vec![false; MAX_ENTITIES],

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
            // Repartidos por toda la pista (secuencia de la razón áurea) en vez de amontonados en la
            // mitad: al arrancar el servidor eran un montón con el doble de densidad.
            let s = ((slot_idx as f32 * 0.618_034).fract() * total_len + self.rng.next_f32() * 0.4)
                .rem_euclid(total_len);
            let l = ((slot_idx % 6) as f32 - 2.5) * 2.7 + (self.rng.next_f32() - 0.5) * 0.7;
            self.bot_lane[idx] = l;
            self.bot_lane_target[idx] = l;
            self.bot_turn[idx] = 0.0;
            // Su velocidad de crucero sale del id (`bot_cruise_speed`): el cliente la conoce.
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
        self.track_lat[idx] = lane;
        self.track_v[idx] = init_spd;
        self.total_progress[idx] = if bot { start_s } else { 0.0 };
        self.ghost_until[idx] = self.server_tick + HUMAN_GHOST_TICKS;
        self.is_ghost[idx] = !bot;

        let vx = sample.yaw.sin() * init_spd;
        let vz = sample.yaw.cos() * init_spd;

        // Entidad física en Avian 3D. Los bots son dinámicos. Los humanos son cinemáticos: su
        // movimiento lo calcula la física compartida (la misma que predice el cliente) y Avian solo
        // los usa para empujar a los bots; ni los bots ni los muros los mueven.
        let mut ent = commands.spawn((
            TruckSlotId(id),
            Collider::sphere(CAR_RADIUS),
            LockedAxes::ROTATION_LOCKED.lock_translation_y(),
            LinearVelocity(Vec3::new(vx, 0.0, vz)),
            Friction::new(0.05),
            Transform::from_xyz(sample.x, CAR_RADIUS, sample.z),
        ));
        if bot {
            // Sin rebote ni amortiguación propia de Avian (la velocidad la fija la IA en cada tick).
            ent.insert((
                RigidBody::Dynamic,
                Restitution::ZERO,
                CollisionLayers::from_bits(LAYER_BOT, u32::MAX),
            ));
        } else {
            ent.insert((RigidBody::Kinematic, human_layers(true)));
        }
        let ent = ent.id();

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
            Restitution::ZERO,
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
                    let now_tick = arena.server_tick;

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
                            newest_tick: 0,
                            last_reset_tick: 0,
                            pending_reset: false,
                            reset_applied_tick: None,
                            last_input_server_tick: now_tick,
                            starved: 0,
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
                let server_tick = arena.server_tick;
                if let Some(s) = arena.sessions.get_mut(&session_id) {
                    s.last_input_server_tick = server_tick;
                    // Un cliente muy por delante (reconexión con su contador de ticks, o tras un parón
                    // de la red con el jugador ya dado por parado) se resincroniza: sus ticks de este
                    // paquete son los siguientes que se simulan.
                    if latest_tick > s.ack_client_tick.saturating_add(MAX_INPUT_LEAD) {
                        s.input_queue.clear();
                        s.ack_client_tick = latest_tick.saturating_sub(frames.len() as u32);
                    }
                    for (tick, inp) in frames {
                        if tick > s.ack_client_tick {
                            s.input_queue.entry(tick).or_insert(inp);
                        } else if inp.reset && tick > s.last_reset_tick {
                            // Su tick ya se simuló sin él: el reset se aplica en el siguiente.
                            s.pending_reset = true;
                            s.last_reset_tick = tick;
                        }
                        if tick > s.newest_tick {
                            s.newest_tick = tick;
                            s.fallback_input = CarInput {
                                reset: false,
                                ..inp
                            };
                        }
                    }
                    while s.input_queue.len() > MAX_INPUT_QUEUE {
                        s.input_queue.pop_first();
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

    // Inputs de cada humano para este tick. Se simula siempre el tick siguiente al último
    // (`ack_client_tick + 1`): con su input si llegó y, si no, con el último recibido (o sin mandos
    // si lleva 0,5 s sin mandar nada). Antes se
    // tomaba el primero de la cola, así que un input perdido o tardío desfasaba la simulación del
    // servidor respecto de la predicción del cliente (un tick de más o de menos) y eso se corregía
    // con un tirón. Con la cola demasiado llena se simulan dos ticks; además el cliente ajusta su
    // reloj para mantenerla cerca de `INPUT_TARGET_DEPTH` (ver `input_depth` en el snapshot).
    let server_tick = arena.server_tick;
    let mut human_plan: Vec<(u16, [Option<CarInput>; 2])> = Vec::with_capacity(arena.sessions.len());
    for s in arena.sessions.values_mut() {
        let silent = server_tick.wrapping_sub(s.last_input_server_tick) > SILENT_INPUT_TICKS;
        let steps = if s.input_queue.len() > CATCHUP_INPUT_DEPTH { 2 } else { 1 };
        let mut inputs = [None, None];
        for slot in inputs.iter_mut().take(steps) {
            if s.newest_tick == 0 && s.input_queue.is_empty() {
                // Aún no ha llegado ningún input suyo (cargando): no se gastan ticks.
                break;
            }
            let next = s.ack_client_tick.wrapping_add(1);
            let mut inp = match s.input_queue.remove(&next) {
                Some(inp) => {
                    if inp.reset {
                        s.last_reset_tick = next;
                    }
                    inp
                }
                None => {
                    if s.input_queue.is_empty() {
                        s.starved = s.starved.saturating_add(1);
                    }
                    if silent && s.input_queue.is_empty() {
                        // Lleva 0,5 s sin mandar nada (pestaña oculta, red caída): se le sueltan los
                        // mandos y rueda hasta pararse, gastando sus ticks. Antes el camión se movía
                        // sin gastarlos, y al volver la red sus inputs atrasados se simulaban de dos en
                        // dos por encima: saltos de metros, para él y para los demás.
                        CarInput::default()
                    } else {
                        s.fallback_input
                    }
                }
            };
            if s.pending_reset {
                s.pending_reset = false;
                inp.reset = true;
            }
            if inp.reset {
                s.reset_applied_tick = Some(next);
            }
            s.ack_client_tick = next;
            *slot = Some(inp);
        }
        human_plan.push((s.entity_id, inputs));
    }

    // Humanos: la física compartida, la misma que predice el cliente, contra los camiones tal como
    // quedaron al final del tick anterior (lo que el cliente recibió en el snapshot), que el paso
    // avanza un tick con su velocidad. Se calculan todos antes de mover nada para que el orden no
    // importe. Se anota si hubo un reset.
    let mut human_moves: HashMap<usize, (CarState, CarState, CarInput, bool)> =
        HashMap::with_capacity(human_plan.len());
    {
        let a = &*arena;
        let mut nb_cars: Vec<CarState> = Vec::with_capacity(32);
        let mut nbs: Vec<NeighborSphere> = Vec::with_capacity(32);
        for (eid, inputs) in &human_plan {
            let idx = *eid as usize;
            if idx == 0 || idx >= MAX_ENTITIES || !a.active[idx] {
                continue;
            }
            let start = a.car[idx];
            nb_cars.clear();
            a.grid.for_each_near(start.x, start.z, HUMAN_CONTACT_QUERY_RADIUS, |id| {
                let j = id as usize;
                // Solo otros humanos: los bots no mueven a un humano (lo rodean o rebotan en él), así
                // que el cliente lo predice sin depender de dónde cree que están los bots.
                if j != idx && a.active[j] && !a.is_bot[j] {
                    let c = a.car[j];
                    let (dx, dz) = (c.x - start.x, c.z - start.z);
                    if dx * dx + dz * dz < HUMAN_CONTACT_QUERY_RADIUS * HUMAN_CONTACT_QUERY_RADIUS {
                        nb_cars.push(c);
                    }
                }
            });
            nbs.clear();
            nbs.extend(nb_cars.iter().map(|c| NeighborSphere {
                x: c.x,
                z: c.z,
                vx: c.yaw.sin() * c.speed,
                vz: c.yaw.cos() * c.speed,
            }));

            let mut st = start;
            let mut last = CarInput::default();
            let mut stepped = false;
            for (k, inp) in inputs.iter().flatten().enumerate() {
                if k > 0 {
                    // Segundo tick del jugador en este: vecinos un tick más adelante, extrapolados
                    // como los extrapola el cliente.
                    nbs.clear();
                    nbs.extend(nb_cars.iter().map(|c| {
                        let pose = a.track.pose_of(c.x, c.z, c.yaw, c.speed, c.seg_hint);
                        neighbor_from_pose(&a.track, &a.track.extrapolate_pose(&pose, TICK_DT * k as f32))
                    }));
                }
                step_car_predicted_with_neighbors(&mut st, *inp, &a.track, &nbs, TICK_DT);
                last = *inp;
                stepped = true;
            }
            if !stepped {
                step_car_predicted_with_neighbors(&mut st, CarInput::default(), &a.track, &nbs, TICK_DT);
            }
            let reset = inputs.iter().flatten().any(|i| i.reset);
            human_moves.insert(idx, (start, st, last, reset));
        }
    }

    // Bots: camiones al lado de los que apartarse y el humano más cercano por delante, con las
    // posiciones del final del tick anterior.
    {
        let a = &mut *arena;
        let humans: Vec<usize> = a
            .active_ids_dense
            .iter()
            .map(|&id| id as usize)
            .filter(|&j| a.active[j] && !a.is_bot[j])
            .collect();
        let half_len = a.track.total_length * 0.5;
        for &id in &a.active_ids_dense {
            let i = id as usize;
            if !a.is_bot[i] || !a.active[i] {
                continue;
            }
            let c = a.car[i];
            let (sy, cy) = (c.yaw.sin(), c.yaw.cos());
            let lat_i = a.track_lat[i];
            let mut push = 0.0;
            let (car, active, is_bot, track_lat) = (&a.car, &a.active, &a.is_bot, &a.track_lat);
            a.grid.for_each_near(c.x, c.z, BOT_SEPARATION + 1.5, |oid| {
                let j = oid as usize;
                if j == i || !active[j] {
                    return;
                }
                let o = &car[j];
                let (dx, dz) = (o.x - c.x, o.z - c.z);
                // Más margen, y más empuje, con los humanos.
                let (extra, weight) = if is_bot[j] { (0.0, 1.0) } else { (1.5, 2.0) };
                let lim = BOT_SEPARATION + extra;
                let d2 = dx * dx + dz * dz;
                if d2 >= lim * lim || (dx * sy + dz * cy).abs() >= 2.2 + extra {
                    return;
                }
                let dl = track_lat[j] - lat_i;
                let sgn = if dl != 0.0 {
                    dl.signum()
                } else if j > i {
                    1.0
                } else {
                    -1.0
                };
                push -= sgn * (lim - d2.sqrt()) * weight;
            });
            a.bot_push[i] = push;

            let mut h_gap = f32::INFINITY;
            for &j in &humans {
                let mut ds = a.track_s[j] - a.track_s[i];
                if ds > half_len {
                    ds -= 2.0 * half_len;
                } else if ds < -half_len {
                    ds += 2.0 * half_len;
                }
                if ds > 0.0
                    && ds < BOT_HUMAN_LOOKAHEAD
                    && (a.track_lat[j] - lat_i).abs() < 3.2
                    && ds - 1.7 < h_gap
                {
                    h_gap = ds - 1.7;
                    a.bot_h_lat[i] = a.track_lat[j];
                    // A lo largo de la pista: uno cruzado o en contramano no "va" a su velocidad
                    // (con la de su rumbo los bots no frenaban y lo embestían).
                    a.bot_h_speed[i] = a.track_v[j];
                    a.bot_h_ghost[i] = a.is_ghost[j];
                }
            }
            a.bot_h_gap[i] = h_gap;
        }
    }

    for (slot_id, mut tf, mut lin_vel) in &mut q_trucks {
        let idx = slot_id.0 as usize;
        if !arena.active[idx] {
            continue;
        }

        if arena.is_bot[idx] {
            let speed = arena.car[idx].speed;
            let s_i = arena.track_s[idx];

            // Carril: de vez en cuando uno cercano (antes, cualquier punto de la calzada: cruzaban la
            // pista en diagonal entre el tráfico).
            arena.bot_timer[idx] -= TICK_DT;
            if arena.bot_timer[idx] <= 0.0 {
                arena.bot_timer[idx] = 4.0 + arena.rng.next_f32() * 6.0;
                arena.bot_lane_target[idx] = (arena.bot_lane[idx]
                    + (arena.rng.next_f32() * 2.0 - 1.0) * 2.5)
                    .clamp(-6.5, 6.5);
            }

            // Velocidad: su ritmo, limitado por las curvas de los próximos 28 m de su carril (antes
            // frenaba según el error de rumbo, que cambia en cada tick, y el pelotón iba a tirones). La
            // regla está en `shared` porque el cliente la usa para extrapolar los bots.
            let lane_cur = arena.bot_lane[idx];
            let v_limit = arena.track.bot_speed_limit(s_i, lane_cur);
            let mut target_spd = bot_cruise_speed(slot_id.0).min(v_limit);

            // Un humano delante en su zona: lo rodea por el lado que le queda más cerca y, mientras
            // siga en su pasillo, no va más rápido que él (no lo embiste). Uno transparente (parado o
            // recién colocado) solo se rodea: los bots lo atraviesan si no les da tiempo.
            let h_gap = arena.bot_h_gap[idx];
            if h_gap.is_finite() {
                let (h_lat, h_v) = (arena.bot_h_lat[idx], arena.bot_h_speed[idx]);
                let lat = arena.track_lat[idx];
                let side = if lat >= h_lat { 1.0 } else { -1.0 };
                let mut pass = h_lat + side * 3.4;
                if pass.abs() > 7.4 {
                    pass = h_lat - side * 3.4;
                }
                arena.bot_lane_target[idx] = pass.clamp(-7.4, 7.4);
                if !arena.bot_h_ghost[idx] && (lat - h_lat).abs() < 2.4 && speed > h_v {
                    target_spd = target_spd.min((h_v + 0.8 * (h_gap - 1.0).max(0.0)).max(h_v));
                }
            }

            // El carril seguido va hacia el buscado poco a poco y se aparta de los de al lado. El
            // empujón mueve también el carril buscado: si no, el bot volvía a él en el tick siguiente y
            // no se apartaba más de 6 cm (seguían rozándose en paralelo). Pero no lo saca de la banda
            // de los cambios de carril (±6,5 m) salvo rodeando a un humano: con ±7,4, el pelotón
            // empujaba los carriles hacia los muros y los bots iban rozándolos.
            let dl = (arena.bot_lane_target[idx] - lane_cur)
                .clamp(-BOT_LANE_SPEED * TICK_DT, BOT_LANE_SPEED * TICK_DT);
            let push = (arena.bot_push[idx] * 0.6).clamp(-1.2, 1.2) * TICK_DT;
            arena.bot_lane[idx] = (lane_cur + dl + push).clamp(-7.6, 7.6);
            let target = arena.bot_lane_target[idx];
            let band = if h_gap.is_finite() { 7.4 } else { target.abs().clamp(6.5, 7.4) };
            arena.bot_lane_target[idx] = (target + push).clamp(-band, band);

            // Dirección: persecución pura del punto de mira, con el ritmo de giro limitado por la
            // aceleración lateral y cambiando de forma gradual (antes, giro proporcional al error de
            // rumbo: morros que oscilaban). La regla está en `shared`: el cliente la usa para
            // extrapolar los bots.
            let w_target = arena.track.bot_turn_target(
                tf.translation.x,
                tf.translation.z,
                arena.car[idx].yaw,
                s_i,
                arena.bot_lane[idx],
                speed,
            );
            let w_prev = arena.bot_turn[idx];
            let w = w_prev + (w_target - w_prev).clamp(-12.0 * TICK_DT, 12.0 * TICK_DT);
            arena.bot_turn[idx] = w;
            arena.car[idx].yaw = normalize_angle(arena.car[idx].yaw + w * TICK_DT);
            arena.steer_vis[idx] = (-w / turn_capacity(speed).max(0.8)).clamp(-1.0, 1.0);

            arena.car[idx].speed = (speed
                + (target_spd - speed).clamp(-BOT_MAX_BRAKE * TICK_DT, BOT_MAX_ACCEL * TICK_DT))
                .max(0.0);
            arena.is_boosting[idx] = false;
            arena.is_drifting[idx] = speed > 14.0 && (w * speed).abs() > 26.0;

            lin_vel.0 = Vec3::new(
                arena.car[idx].yaw.sin() * arena.car[idx].speed,
                0.0,
                arena.car[idx].yaw.cos() * arena.car[idx].speed,
            );
        } else if let Some(&(start, end, inp, reset)) = human_moves.get(&idx) {
            let (dx, dz) = (end.x - start.x, end.z - start.z);
            if reset || dx * dx + dz * dz > 16.0 {
                // Reset: se coloca sin arrastrar a los bots que haya en medio y es transparente para
                // ellos 2 s. Antes solo contaba si movía el camión más de 4 m: con uno a menos de 4 m
                // del eje, el camión parado se volvía sólido a los 0,2 s en mitad del tráfico.
                tf.translation = Vec3::new(end.x, CAR_RADIUS, end.z);
                lin_vel.0 = Vec3::ZERO;
                arena.ghost_until[idx] = arena.server_tick + HUMAN_GHOST_TICKS;
            } else {
                // Avian lo lleva exactamente a `end` en este paso (es cinemático) y empuja a los bots
                // que encuentre.
                lin_vel.0 = Vec3::new(dx / TICK_DT, 0.0, dz / TICK_DT);
            }
            arena.car[idx] = end;
            let ghost =
                end.speed.abs() < HUMAN_GHOST_SPEED || arena.server_tick < arena.ghost_until[idx];
            if ghost != arena.is_ghost[idx] {
                arena.is_ghost[idx] = ghost;
                if let Some(e) = arena.bevy_entity[idx] {
                    commands.entity(e).insert(human_layers(ghost));
                }
            }
            arena.steer_vis[idx] = inp.steer;
            arena.is_boosting[idx] = inp.boost && end.speed > 5.0;
            arena.is_drifting[idx] = inp.steer.abs() > 0.5 && end.speed > 15.0;
        }
    }

    // Una línea cada 600 ticks (30 s a 20 Hz) para vigilar que el tráfico de bots fluye: un atasco
    // general se ve aquí como muchos parados.
    if arena.server_tick % 600 == 0 {
        let (mut n, mut sum, mut stopped) = (0u32, 0.0f32, 0u32);
        for &id in &arena.active_ids_dense {
            let i = id as usize;
            if arena.is_bot[i] && arena.active[i] {
                n += 1;
                sum += arena.car[i].speed;
                if arena.car[i].speed.abs() < 2.0 {
                    stopped += 1;
                }
            }
        }
        if n > 0 {
            println!(
                "[i] Bots: {} | velocidad media {:.0} km/h | parados {}",
                n,
                sum / n as f32 * 3.6,
                stopped
            );
        }
    }
}

/// Vecino para la física compartida a partir de una pose extrapolada.
fn neighbor_from_pose(track: &TrackData, pose: &shared::track::TrackPose) -> NeighborSphere {
    let (x, z, yaw) = track.pose_to_world(pose);
    NeighborSphere {
        x,
        z,
        vx: yaw.sin() * pose.speed,
        vz: yaw.cos() * pose.speed,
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

        if arena.is_bot[idx] {
            // Bots: la posición la resuelve Avian (contactos entre camiones); los muros, la misma
            // respuesta que los humanos.
            let mut st = arena.car[idx];
            st.x = tf.translation.x;
            st.z = tf.translation.z;
            st.speed = lin_vel.0.x * st.yaw.sin() + lin_vel.0.z * st.yaw.cos();
            if resolve_wall(&arena.track, &mut st) {
                tf.translation.x = st.x;
                tf.translation.z = st.z;
                lin_vel.0 = Vec3::new(st.yaw.sin() * st.speed, 0.0, st.yaw.cos() * st.speed);
            }
            arena.car[idx] = st;
        } else {
            // Humanos: su estado es el de la física compartida; Avian solo ha llevado allí su cuerpo
            // cinemático (se fija aquí para que no acumule errores de redondeo).
            tf.translation.x = arena.car[idx].x;
            tf.translation.z = arena.car[idx].z;
        }
        let rx = arena.car[idx].x;
        let rz = arena.car[idx].z;
        let proj = arena.track.project(rx, rz, arena.car[idx].seg_hint);
        arena.car[idx].seg_hint = Some(proj.seg_idx);
        arena.track_lat[idx] = proj.lateral;
        let c = arena.car[idx];
        arena.track_v[idx] = c.speed * (c.yaw.sin() * proj.tx + c.yaw.cos() * proj.tz);

        let prev_s = arena.track_s[idx];
        arena.track_s[idx] = proj.s;
        if prev_s > total_len * 0.8 && proj.s < total_len * 0.2 {
            arena.lap[idx] = arena.lap[idx].saturating_add(1);
        } else if prev_s < total_len * 0.2 && proj.s > total_len * 0.8 && arena.lap[idx] > 1 {
            arena.lap[idx] -= 1;
        }
        arena.total_progress[idx] = (arena.lap[idx] as f32 - 1.0) * total_len + proj.s;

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
                        input_depth: (session.newest_tick as i64 - session.ack_client_tick as i64)
                            .clamp(-128, 127) as i8,
                        input_starved: session.starved,
                        reset_age: session.reset_applied_tick.map_or(0, |t| {
                            let age = session.ack_client_tick.wrapping_sub(t);
                            if age < RESET_ECHO_TICKS {
                                age as u8 + 1
                            } else {
                                0
                            }
                        }),
                    },
                );
                session.starved = 0;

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
