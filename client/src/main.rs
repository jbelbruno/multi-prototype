mod fleet_render;
mod net;
#[cfg(not(target_arch = "wasm32"))]
mod net_native;
#[cfg(target_arch = "wasm32")]
mod net_wasm;
mod track_mesh;

use std::collections::VecDeque;
use std::f32::consts::{PI, TAU};

use bevy::core_pipeline::tonemapping::Tonemapping;
use bevy::diagnostic::{DiagnosticsStore, FrameTimeDiagnosticsPlugin};
use bevy::prelude::*;
use bevy::render::storage::ShaderStorageBuffer;

use fleet_render::{spawn_gpu_fleet_entity, FleetGpuHandle, TruckFleetMaterial};
use net::NetClient;
use shared::constants::*;
use shared::physics::{
    step_car_predicted_with_neighbors, CarInput, CarState, NeighborSphere,
};
use shared::protocol::*;
use shared::track::TrackData;
use track_mesh::spawn_continuous_track;

#[derive(Component)]
struct HudText;

#[derive(Component)]
struct MainCamera;

#[derive(Resource)]
struct ClientTrack(TrackData);

#[derive(Clone, Copy)]
struct HistoryEntry {
    tick: u32,
    input: CarInput,
    state: CarState,
}

#[derive(Resource)]
struct NetGameState {
    my_id: u16,
    client_tick: u32,
    initialized_pred: bool,
    prev_pred_state: CarState,
    curr_pred_state: CarState,
    visual_err_x: f32,
    visual_err_z: f32,
    history: VecDeque<HistoryEntry>,
    recent_inputs: VecDeque<CarInput>,
    rollback_count: u32,
    pending_reset: bool,
    touch_steer: f32,
    touch_throttle: f32,
    touch_boost: bool,
    touch_active: bool,

    // Configuración ajustable en vivo
    target_racers: u16,
    /// Momento (s, `real_secs`) del último cambio local de flota.
    last_fleet_change: f64,
    /// Último total enviado que aún no ha aparecido en ningún snapshot. Mientras lo esté (2 s como
    /// mucho) `target_racers` no se pisa con el total del servidor, para que dos pulsaciones seguidas
    /// se sumen; en cuanto un snapshot lo muestra se vuelve a seguir al servidor, y así un cambio que
    /// otro jugador haga justo después no se pierde en la siguiente pulsación propia.
    fleet_sent: Option<u16>,
    /// Total del último snapshot procesado al enviar `fleet_sent`. Si son iguales (una pulsación que
    /// deshace la anterior, o un tope), un snapshot con ese total puede ser anterior al pedido y no
    /// prueba nada: entonces solo se suelta a los 2 s.
    fleet_sent_base: u16,
    /// ±100 pedidos y aún no enviados (ver `hotkeys_system`).
    pending_fleet_delta: i32,
    /// Llegada (s, `real_secs`) del último snapshot de la sesión actual; -100 sin conexión y hasta el
    /// primer snapshot tras cada MSG_WELCOME. La calcula `receive_network_system` en cada frame.
    last_snapshot_at: f64,
    /// `server_tick` del último snapshot procesado. Si el primero de una sesión trae uno menor, es otra
    /// instancia del servidor (un redespliegue o un reinicio).
    last_server_tick: Option<u32>,
    /// El próximo snapshot es el primero de la sesión (se activa con cada MSG_WELCOME).
    session_first_snapshot: bool,
    ring1_radius: u16,
    camera_mode: u8,

    // Telemetría de los 3 anillos AoI
    total_racers: u16,
    last_near_count: u8,
    last_mid_count: u8,
    last_far_count: u8,
    tracked_on_screen: usize,
    server_tick_ms: f32,
    my_rank: u16,
    my_lap: u8,

    // Vecinos inmediatos del Anillo 1 para predicción local de colisiones
    ring1_neighbors: Vec<NeighborSphere>,

    // Estado SoA de los 1.536 posibles camiones (Dead-Reckoning + Convergencia exponencial)
    /// Llegada (s, `real_secs`) del snapshot más nuevo de la bandeja que trajo el último registro de
    /// cada camión (el propio lo refresca el render en cada frame); -100 = no visto.
    last_seen_time: Vec<f64>,
    /// Número de la bandeja (una por frame) en la que se colocó de golpe cada camión, y el de la actual.
    placed_batch: Vec<u32>,
    ingest_batch: u32,
    render_x: Vec<f32>,
    render_z: Vec<f32>,
    render_yaw: Vec<f32>,
    auth_x: Vec<f32>,
    auth_z: Vec<f32>,
    auth_yaw: Vec<f32>,
    auth_speed: Vec<f32>,
    flags: Vec<u8>,
}

impl NetGameState {
    fn new() -> Self {
        Self {
            my_id: 0,
            client_tick: 0,
            initialized_pred: false,
            prev_pred_state: CarState::default(),
            curr_pred_state: CarState::default(),
            visual_err_x: 0.0,
            visual_err_z: 0.0,
            history: VecDeque::with_capacity(128),
            recent_inputs: VecDeque::with_capacity(INPUT_REDUNDANCY),
            rollback_count: 0,
            pending_reset: false,
            touch_steer: 0.0,
            touch_throttle: 0.0,
            touch_boost: false,
            touch_active: false,

            target_racers: DEFAULT_TOTAL_RACERS,
            last_fleet_change: -100.0,
            fleet_sent: None,
            fleet_sent_base: 0,
            pending_fleet_delta: 0,
            last_snapshot_at: -100.0,
            last_server_tick: None,
            session_first_snapshot: false,
            ring1_radius: DEFAULT_RING1_RADIUS as u16,
            camera_mode: 0,

            total_racers: DEFAULT_TOTAL_RACERS,
            last_near_count: 0,
            last_mid_count: 0,
            last_far_count: 0,
            tracked_on_screen: 0,
            server_tick_ms: 0.0,
            my_rank: 1,
            my_lap: 1,

            ring1_neighbors: Vec::with_capacity(MAX_RING1_COUNT),

            last_seen_time: vec![-100.0; MAX_RENDER_TRUCKS],
            placed_batch: vec![0; MAX_RENDER_TRUCKS],
            ingest_batch: 0,
            render_x: vec![0.0; MAX_RENDER_TRUCKS],
            render_z: vec![0.0; MAX_RENDER_TRUCKS],
            render_yaw: vec![0.0; MAX_RENDER_TRUCKS],
            auth_x: vec![0.0; MAX_RENDER_TRUCKS],
            auth_z: vec![0.0; MAX_RENDER_TRUCKS],
            auth_yaw: vec![0.0; MAX_RENDER_TRUCKS],
            auth_speed: vec![0.0; MAX_RENDER_TRUCKS],
            flags: vec![0; MAX_RENDER_TRUCKS],
        }
    }

    fn ingest_remote_update(
        &mut self,
        id: u16,
        x: f32,
        z: f32,
        yaw: f32,
        speed: f32,
        flags: u8,
        now: f64,
    ) {
        let idx = id as usize;
        if idx == 0 || idx >= MAX_RENDER_TRUCKS {
            return;
        }
        // Si se colocó de golpe en esta misma bandeja, se sigue colocando con los registros más nuevos:
        // con varios snapshots acumulados (al volver de segundo plano, al reconectar) quedaba en la
        // pose del más viejo y se deslizaba desde allí.
        let stale =
            (now - self.last_seen_time[idx]) > 2.5 || self.placed_batch[idx] == self.ingest_batch;
        self.last_seen_time[idx] = now;
        self.auth_x[idx] = x;
        self.auth_z[idx] = z;
        self.auth_yaw[idx] = yaw;
        self.auth_speed[idx] = speed;
        self.flags[idx] = flags;

        if stale {
            self.placed_batch[idx] = self.ingest_batch;
            self.render_x[idx] = x;
            self.render_z[idx] = z;
            self.render_yaw[idx] = yaw;
        }
    }
}

fn setup_scene(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut std_materials: ResMut<Assets<StandardMaterial>>,
    mut fleet_materials: ResMut<Assets<TruckFleetMaterial>>,
    mut storage_buffers: ResMut<Assets<ShaderStorageBuffer>>,
    track_res: Res<ClientTrack>,
) {
    commands.spawn((
        DirectionalLight {
            illuminance: 12_000.0,
            shadows_enabled: true,
            ..default()
        },
        Transform::from_xyz(35.0, 58.0, -28.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));

    // Luz de relleno celeste suave (evita depender de AmbientLight / GlobalAmbientLight entre versiones)
    commands.spawn((
        DirectionalLight {
            color: Color::srgb(0.82, 0.90, 1.0),
            illuminance: 4_200.0,
            shadows_enabled: false,
            ..default()
        },
        Transform::from_xyz(-40.0, 45.0, 35.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));

    commands.spawn((
        Camera3d::default(),
        Tonemapping::Reinhard,
        Transform::from_xyz(25.0, 22.0, 25.0).looking_at(Vec3::new(11.0, 0.0, 11.0), Vec3::Y),
        MainCamera,
    ));

    // Pradera base
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(620.0, 0.2, 620.0))),
        MeshMaterial3d(std_materials.add(StandardMaterial {
            base_color: Color::srgb(0.33, 0.49, 0.27),
            perceptual_roughness: 0.95,
            metallic: 0.0,
            ..default()
        })),
        Transform::from_xyz(-55.0, -0.12, 0.0),
    ));

    // Circuito continuo en 5 mallas estáticas sin Z-fighting en curvas
    spawn_continuous_track(&mut commands, &mut meshes, &mut std_materials, &track_res.0);

    // Mega-malla GPU de 1.536 camiones alimentada por `ShaderStorageBuffer` (1 único draw call)
    spawn_gpu_fleet_entity(
        &mut commands,
        &mut meshes,
        &mut fleet_materials,
        &mut storage_buffers,
    );

    // HUD Bevy UI
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                top: Val::Px(12.0),
                left: Val::Px(12.0),
                padding: UiRect::all(Val::Px(12.0)),
                ..default()
            },
            BackgroundColor(Color::srgba(0.05, 0.08, 0.16, 0.84)),
        ))
        .with_children(|parent| {
            parent.spawn((
                Text::new("Iniciando Bevy 0.20 + StorageBuffer GPU..."),
                TextFont {
                    font_size: 13.5,
                    ..default()
                },
                TextColor(Color::WHITE),
                HudText,
            ));
        });
}

/// Segundos desde el arranque, con la hora del momento. La flota, la puerta de los ±100 y los KB/s se
/// miden con este reloj y no con `Time` (el virtual no avanza con la pestaña oculta, porque no hay
/// frames, y al volver solo suma 0,25 s) ni con `Time<Real>::elapsed`, que se actualiza con el
/// instante en que terminó el render del frame anterior: en el primer frame tras un rato sin frames
/// aún tiene la hora de antes del parón. Es el mismo reloj que `Instant::elapsed`, con el que la
/// bandeja fecha los snapshots.
fn real_secs(real_time: &Time<Real>) -> f64 {
    real_time.startup().elapsed().as_secs_f64()
}

fn receive_network_system(
    real_time: Res<Time<Real>>,
    mut net: ResMut<NetClient>,
    mut state: ResMut<NetGameState>,
    track_res: Res<ClientTrack>,
) {
    let real_now = real_secs(&real_time);

    let (packets, connected, snapshot_age): (Vec<Vec<u8>>, bool, Option<f64>) = {
        let mut guard = net.shared.lock().unwrap();
        if real_now - net.last_bw_time >= 1.0 {
            let dt = (real_now - net.last_bw_time).max(0.001);
            let bytes = guard.bytes_received_window;
            guard.bytes_received_window = 0;
            drop(guard);
            net.kbps = (bytes as f32 / 1024.0) / (dt as f32);
            net.last_bw_time = real_now;
            guard = net.shared.lock().unwrap();
        }
        (
            guard.inbox.drain(..).collect(),
            guard.connected,
            guard.last_snapshot_rx.map(|t| t.elapsed().as_secs_f64()),
        )
    };
    // Los registros de camiones se fechan con la llegada del snapshot más nuevo de la bandeja y no con
    // el momento de procesarlos: al volver de segundo plano con la conexión caída, las poses de antes
    // del corte no deben contar como recientes (se dibujaba la flota entera unos 3 s donde estaba). Y
    // con la conexión viva, si la pestaña estuvo oculta más de 2,5 s, los camiones vistos antes de
    // ocultarla cuentan como `stale` y se colocan de golpe en vez de cruzar la pista deslizándose; tras
    // un parón más corto se deslizan hasta su registro nuevo, como tras un tirón.
    let rx_now = snapshot_age.map_or(real_now, |age| real_now - age);
    // Nunca 0, que es el valor inicial de `placed_batch` (camión aún no colocado).
    state.ingest_batch = state.ingest_batch.wrapping_add(1).max(1);

    for pkt in packets {
        if pkt.is_empty() {
            continue;
        }
        match pkt[0] {
            MSG_WELCOME => {
                if let Some(w) = decode_welcome(&pkt) {
                    // Al reconectar el servidor puede dar otro id. El render refrescaba el viejo en
                    // cada frame como propio: se marca como no visto para que desaparezca ya, y para
                    // que, si el servidor lo da a otro camión, este aparezca en su sitio sin deslizarse.
                    let old = state.my_id as usize;
                    if old != 0 && old != w.my_id as usize && old < MAX_RENDER_TRUCKS {
                        state.last_seen_time[old] = -100.0;
                    }
                    state.my_id = w.my_id;
                    state.ring1_radius = w.ring1_radius;
                    // Sesión nueva (quizá otro servidor, con otro total): su primer snapshot fija la
                    // base de los ±100 aunque el último cambio local sea reciente.
                    state.fleet_sent = None;
                    state.session_first_snapshot = true;
                }
            }
            MSG_SNAPSHOT => {
                let Some(hdr) = read_snapshot_header(&pkt) else {
                    continue;
                };
                // Tras un redespliegue o un reinicio, la instancia nueva usa los mismos ids para
                // otros camiones en otros sitios: los del servidor muerto seguían en pantalla o
                // cruzaban la pista deslizándose hasta su sitio nuevo. Su `server_tick` empieza en 0,
                // así que el primer snapshot de la sesión lo delata. Se olvida toda la flota: cada id
                // queda oculto hasta su primer registro, que entra como `stale` y se coloca de golpe
                // (el propio lo refresca el render). Al reconectar al mismo servidor no se activa.
                if std::mem::take(&mut state.session_first_snapshot)
                    && state.last_server_tick.is_some_and(|t| hdr.server_tick < t)
                {
                    state.last_seen_time.fill(-100.0);
                }
                state.last_server_tick = Some(hdr.server_tick);
                state.total_racers = hdr.total_racers;
                // La flota es global (otro jugador puede cambiarla): el HUD y los ±100 parten del total
                // del servidor, salvo mientras se espera a que muestre el que acabamos de enviar.
                if let Some(sent) = state.fleet_sent {
                    // Un `+100` y enseguida un `-100` envían el total que aún traen los snapshots en
                    // vuelo, generados antes del primer cambio: esa coincidencia no cuenta.
                    let applied = hdr.total_racers == sent && sent != state.fleet_sent_base;
                    if applied || real_now - state.last_fleet_change > 2.0 {
                        // Ya aplicado, o lo pisó el pedido de otro jugador: volver a seguir al servidor.
                        state.fleet_sent = None;
                    }
                }
                if state.fleet_sent.is_none() {
                    state.target_racers = hdr.total_racers.clamp(50, (MAX_ENTITIES - 2) as u16);
                }
                state.server_tick_ms = hdr.tick_duration_us as f32 / 1000.0;
                state.my_rank = hdr.my_rank;
                state.my_lap = hdr.my_lap;
                state.last_near_count = hdr.near_count;
                state.last_mid_count = hdr.mid_count;
                state.last_far_count = hdr.far_count;

                state.ring1_neighbors.clear();
                let mut offset = SNAPSHOT_HEADER_BYTES;
                let mut auth_self: Option<NearEntity> = None;

                // 1. Anillo 1 (Near @ 20 Hz, 12 B): alimenta colisión predicha + interpolación fina
                for _ in 0..hdr.near_count {
                    let Some((ent, next_off)) = read_near_record(&pkt, offset) else {
                        break;
                    };
                    offset = next_off;

                    if ent.id == state.my_id {
                        auth_self = Some(ent);
                        let idx = ent.id as usize;
                        if idx < MAX_RENDER_TRUCKS {
                            state.last_seen_time[idx] = rx_now;
                            state.flags[idx] = ent.flags;
                        }
                    } else {
                        state.ingest_remote_update(
                            ent.id,
                            ent.x,
                            ent.z,
                            ent.yaw,
                            ent.speed_mps,
                            ent.flags,
                            rx_now,
                        );
                        state.ring1_neighbors.push(NeighborSphere {
                            x: ent.x,
                            z: ent.z,
                            vx: ent.yaw.sin() * ent.speed_mps,
                            vz: ent.yaw.cos() * ent.speed_mps,
                        });
                    }
                }

                // 2. Anillo 2 (Mid @ 10 Hz, 8 B)
                for _ in 0..hdr.mid_count {
                    let Some((ent, next_off)) = read_mid_record(&pkt, offset) else {
                        break;
                    };
                    offset = next_off;
                    if ent.id != state.my_id {
                        state.ingest_remote_update(
                            ent.id,
                            ent.x,
                            ent.z,
                            ent.yaw,
                            ent.speed_mps,
                            ent.flags,
                            rx_now,
                        );
                    }
                }

                // 3. Anillo 3 (Far @ 2–4 Hz rotativo, 7 B -> horizonte de hasta 1.500 camiones)
                for _ in 0..hdr.far_count {
                    let Some((ent, next_off)) = read_far_record(&pkt, offset) else {
                        break;
                    };
                    offset = next_off;
                    if ent.id != state.my_id {
                        state.ingest_remote_update(
                            ent.id,
                            ent.x,
                            ent.z,
                            ent.yaw,
                            ent.speed_mps,
                            ent.flags,
                            rx_now,
                        );
                    }
                }

                // --- Reconciliación + Rollback con colisión local de vecinos ---
                if let Some(auth) = auth_self {
                    let auth_car = CarState {
                        x: auth.x,
                        z: auth.z,
                        yaw: auth.yaw,
                        speed: hdr.my_speed_mps,
                        seg_hint: state.curr_pred_state.seg_hint,
                    };

                    if !state.initialized_pred {
                        state.prev_pred_state = auth_car;
                        state.curr_pred_state = auth_car;
                        state.initialized_pred = true;
                    } else if let Some(pos) = state
                        .history
                        .iter()
                        .position(|h| h.tick == hdr.ack_client_tick)
                    {
                        let hist = state.history[pos];
                        let err = (hist.state.x - auth_car.x).hypot(hist.state.z - auth_car.z);

                        while let Some(front) = state.history.front() {
                            if front.tick <= hdr.ack_client_tick {
                                state.history.pop_front();
                            } else {
                                break;
                            }
                        }

                        if err > 0.22 {
                            let old_x = state.curr_pred_state.x;
                            let old_z = state.curr_pred_state.z;

                            let mut replay = auth_car;
                            let track = &track_res.0;
                            let neighbors_snapshot = state.ring1_neighbors.clone();

                            for entry in state.history.iter_mut() {
                                step_car_predicted_with_neighbors(
                                    &mut replay,
                                    entry.input,
                                    track,
                                    &neighbors_snapshot,
                                    TICK_DT,
                                );
                                entry.state = replay;
                            }

                            state.visual_err_x += old_x - replay.x;
                            state.visual_err_z += old_z - replay.z;
                            state.curr_pred_state = replay;
                            state.prev_pred_state = replay;
                            state.rollback_count += 1;
                        }
                    } else if state.history.is_empty() {
                        state.curr_pred_state = auth_car;
                        state.prev_pred_state = auth_car;
                    }
                }
            }
            _ => {}
        }
    }

    // Ventana de los ±100 (ver `hotkeys_system`): cuenta desde la llegada del último snapshot de la
    // sesión actual y se cierra mientras el transporte esté caído. Se calcula después de procesar la
    // bandeja para que los snapshots viejos que se vacían al volver de segundo plano no la reabran.
    state.last_snapshot_at = match snapshot_age {
        Some(age) if connected => real_now - age,
        _ => -100.0,
    };
}

fn hotkeys_system(
    real_time: Res<Time<Real>>,
    keys: Res<ButtonInput<KeyCode>>,
    mut state: ResMut<NetGameState>,
    mut net: ResMut<NetClient>,
) {
    let mut fleet_changed = false;
    let mut ring_changed = false;

    #[cfg(target_arch = "wasm32")]
    {
        let touch = crate::net_wasm::poll_touch_state();
        state.touch_active = touch.active;
        state.touch_steer = touch.steer;
        state.touch_throttle = touch.throttle;
        state.touch_boost = touch.boost;

        if touch.cam_clicks > 0 {
            state.camera_mode = ((state.camera_mode as u32 + touch.cam_clicks) % 3) as u8;
        }
        if touch.reset_clicks > 0 {
            state.pending_reset = true;
        }
        state.pending_fleet_delta += touch.fleet_delta;
    }

    if keys.just_pressed(KeyCode::KeyC) {
        state.camera_mode = (state.camera_mode + 1) % 3;
    }
    if keys.just_pressed(KeyCode::KeyR) {
        state.pending_reset = true;
    }

    if keys.just_pressed(KeyCode::Minus) {
        state.pending_fleet_delta -= 100;
    }
    if keys.just_pressed(KeyCode::Equal) {
        state.pending_fleet_delta += 100;
    }
    if keys.just_pressed(KeyCode::BracketLeft) {
        state.ring1_radius = state.ring1_radius.saturating_sub(5).max(25);
        ring_changed = true;
    }
    if keys.just_pressed(KeyCode::BracketRight) {
        state.ring1_radius = (state.ring1_radius + 5).min(90);
        ring_changed = true;
    }

    // El mensaje lleva el total absoluto, así que los ±100 se aplican sobre el total real del
    // servidor: hasta el primer snapshot de la sesión `target_racers` vale DEFAULT_TOTAL_RACERS, y un
    // +100 pulsado durante la carga podía bajar a 900 una flota que otro jugador había dejado en
    // 1200. Además, antes de abrirse la conexión el envío se descartaba sin aviso. Mientras no haya
    // snapshots recientes de una conexión abierta (cargando, reconectando, o al volver de segundo
    // plano con el socket muerto) los ±100 se acumulan y se envían después. Un socket medio abierto
    // que aún no ha avisado del cierre no se detecta: haría falta un acuse del servidor.
    let now = real_secs(&real_time);
    if state.pending_fleet_delta != 0 && now - state.last_snapshot_at < 1.0 {
        let next = (state.target_racers as i32 + state.pending_fleet_delta)
            .clamp(50, (MAX_ENTITIES - 2) as i32);
        state.target_racers = next as u16;
        state.fleet_sent = Some(state.target_racers);
        state.fleet_sent_base = state.total_racers;
        state.pending_fleet_delta = 0;
        state.last_fleet_change = now;
        fleet_changed = true;
    }
    if fleet_changed || ring_changed {
        // target 0 = "sin cambio": ajustar el radio AoI propio no debe reajustar la flota de todos
        // con un valor local quizá desactualizado.
        let target = if fleet_changed { state.target_racers } else { 0 };
        let pkt = encode_config(target, state.ring1_radius);
        net.send_reliable(pkt.to_vec());
        net.flush();
    }
}

/// Predicción a 20 Hz con colisión contra vecinos del Anillo 1 + envío redundante de 4 ticks.
fn fixed_prediction_system(
    keys: Res<ButtonInput<KeyCode>>,
    mut state: ResMut<NetGameState>,
    mut net: ResMut<NetClient>,
    track_res: Res<ClientTrack>,
) {
    if state.my_id == 0 || !state.initialized_pred {
        return;
    }

    let mut throttle = 0.0_f32;
    let mut steer = 0.0_f32;
    if keys.pressed(KeyCode::KeyW) || keys.pressed(KeyCode::ArrowUp) {
        throttle += 1.0;
    }
    if keys.pressed(KeyCode::KeyS) || keys.pressed(KeyCode::ArrowDown) {
        throttle -= 1.0;
    }
    if keys.pressed(KeyCode::KeyA) || keys.pressed(KeyCode::ArrowLeft) {
        steer -= 1.0;
    }
    if keys.pressed(KeyCode::KeyD) || keys.pressed(KeyCode::ArrowRight) {
        steer += 1.0;
    }

    if state.touch_active && throttle.abs() < 0.05 && steer.abs() < 0.05 {
        throttle = state.touch_throttle;
        steer = state.touch_steer;
    }

    let input = CarInput {
        throttle: throttle.clamp(-1.0, 1.0),
        steer: steer.clamp(-1.0, 1.0),
        boost: keys.pressed(KeyCode::Space) || state.touch_boost,
        reset: state.pending_reset,
    };
    state.pending_reset = false;

    // Avanzar también las esferas vecinas 1 tick para predecir choques con precisión
    for nb in &mut state.ring1_neighbors {
        nb.x += nb.vx * TICK_DT;
        nb.z += nb.vz * TICK_DT;
    }

    state.client_tick = state.client_tick.wrapping_add(1);
    state.prev_pred_state = state.curr_pred_state;

    let mut next_state = state.curr_pred_state;
    step_car_predicted_with_neighbors(
        &mut next_state,
        input,
        &track_res.0,
        &state.ring1_neighbors,
        TICK_DT,
    );
    state.curr_pred_state = next_state;

    let c_tick = state.client_tick;
    if state.history.len() >= 120 {
        state.history.pop_front();
    }
    state.history.push_back(HistoryEntry {
        tick: c_tick,
        input,
        state: next_state,
    });

    // Mantener ventana de los últimos 4 inputs (0 = más reciente)
    state.recent_inputs.push_front(input);
    while state.recent_inputs.len() > INPUT_REDUNDANCY {
        state.recent_inputs.pop_back();
    }
    let frames: Vec<CarInput> = state.recent_inputs.iter().copied().collect();
    net.send_datagram(encode_redundant_inputs(c_tick, &frames));
    net.flush();
}

#[inline]
fn lerp_angle(a: f32, b: f32, t: f32) -> f32 {
    let mut diff = b - a;
    while diff > PI {
        diff -= TAU;
    }
    while diff < -PI {
        diff += TAU;
    }
    a + diff * t
}

/// Avanza Dead-Reckoning + Convergencia para los 1.500 camiones y sube los 24 KB al `ShaderStorageBuffer`.
fn update_gpu_fleet_buffer_system(
    time: Res<Time>,
    real_time: Res<Time<Real>>,
    fixed_time: Res<Time<Fixed>>,
    mut state: ResMut<NetGameState>,
    mut fleet_gpu: ResMut<FleetGpuHandle>,
    mut storage_buffers: ResMut<Assets<ShaderStorageBuffer>>,
    mut fleet_materials: ResMut<Assets<TruckFleetMaterial>>,
) {
    // Las edades de los registros van en el reloj de `real_secs`, como `last_seen_time`; el movimiento
    // sigue con el delta virtual, acotado.
    let now = real_secs(&real_time);
    let dt = time.delta_secs().min(0.05);

    let err_decay = (-dt * 14.0).exp();
    state.visual_err_x *= err_decay;
    state.visual_err_z *= err_decay;

    // Sub-tick del camión propio predicho
    let overstep = fixed_time.overstep_fraction();
    let my_x = state.prev_pred_state.x
        + (state.curr_pred_state.x - state.prev_pred_state.x) * overstep
        + state.visual_err_x;
    let my_z = state.prev_pred_state.z
        + (state.curr_pred_state.z - state.prev_pred_state.z) * overstep
        + state.visual_err_z;
    let my_yaw = lerp_angle(state.prev_pred_state.yaw, state.curr_pred_state.yaw, overstep);

    let my_idx = state.my_id as usize;
    if my_idx > 0 && my_idx < MAX_RENDER_TRUCKS {
        state.render_x[my_idx] = my_x;
        state.render_z[my_idx] = my_z;
        state.render_yaw[my_idx] = my_yaw;
        state.last_seen_time[my_idx] = now;
    }

    let corr_blend = 1.0 - (-dt * 11.0).exp();
    let mut active_rendered = 0usize;

    for idx in 1..MAX_RENDER_TRUCKS {
        let age = (now - state.last_seen_time[idx]) as f32;
        // `total_racers` es un recuento, no el id máximo: aplicarlo a todos ocultaba el camión propio
        // (y a otros humanos, que tienen ids altos) en cuanto alguien bajaba la flota. Para los bots
        // sí vale: el servidor retira primero los de id más alto y reutiliza los ids libres más bajos,
        // así que un bot con id por encima del total ya no existe y no debe seguir 3 s en pantalla.
        let retired_bot = idx != my_idx
            && (state.flags[idx] & FLAG_IS_BOT) != 0
            && idx > state.total_racers as usize;
        if age > 3.0 || retired_bot {
            if retired_bot {
                // Queda marcado como no visto: si la flota vuelve a subir antes de 3 s, el servidor
                // reutiliza el id para otro bot en otro sitio, y sin esto el viejo reaparecía con su
                // pose y cruzaba la pista deslizándose. Así sigue oculto hasta que llega un registro
                // nuevo de ese id, que entra como `stale` y se coloca de golpe.
                state.last_seen_time[idx] = -100.0;
            }
            fleet_gpu.cpu_mirror[idx] = Vec4::ZERO;
            continue;
        }

        if idx != my_idx {
            // Dead-reckoning sobre la velocidad recibida + convergencia suave hacia la última pose
            let spd = state.auth_speed[idx];
            let ayaw = state.auth_yaw[idx];
            state.auth_x[idx] += ayaw.sin() * spd * dt;
            state.auth_z[idx] += ayaw.cos() * spd * dt;

            state.render_x[idx] += (state.auth_x[idx] - state.render_x[idx]) * corr_blend;
            state.render_z[idx] += (state.auth_z[idx] - state.render_z[idx]) * corr_blend;
            state.render_yaw[idx] = lerp_angle(state.render_yaw[idx], ayaw, corr_blend);
        }

        let flags = state.flags[idx];
        let is_bot = (flags & FLAG_IS_BOT) != 0;
        let is_boost = (flags & FLAG_IS_BOOSTING) != 0;
        let color_code = ((flags >> COLOR_SHIFT) & COLOR_MASK) as u32;

        let palette_meta: f32 = if is_boost {
            3.0
        } else if idx == my_idx {
            1.0
        } else if !is_bot {
            2.0
        } else {
            (4 + (color_code % 7)) as f32
        };

        fleet_gpu.cpu_mirror[idx] = Vec4::new(
            state.render_x[idx],
            state.render_z[idx],
            state.render_yaw[idx],
            palette_meta,
        );
        active_rendered += 1;
    }

    state.tracked_on_screen = active_rendered;

    if let Some(gpu_buf) = storage_buffers.get_mut(&fleet_gpu.storage_buffer) {
        gpu_buf.set_data(fleet_gpu.cpu_mirror.as_slice());
    }
    // En Bevy 0.15, `set_data` hace que se cree un buffer de GPU nuevo, pero el bind group del
    // material sigue apuntando al anterior: sin este `get_mut`, que marca el material como modificado
    // para que se vuelva a preparar, la GPU dibuja siempre los datos del primer frame y la flota
    // queda congelada. Es lo mismo que hace el ejemplo oficial `examples/shader/storage_buffer.rs`.
    let _ = fleet_materials.get_mut(&fleet_gpu.material);
}

fn update_camera_system(
    time: Res<Time>,
    state: Res<NetGameState>,
    mut q_cam: Query<&mut Transform, With<MainCamera>>,
) {
    if state.my_id == 0 || !state.initialized_pred {
        return;
    }
    let Some(mut cam_tf) = q_cam.iter_mut().next() else {
        return;
    };

    let idx = state.my_id as usize;
    let tx = state.render_x[idx];
    let tz = state.render_z[idx];
    let yaw = state.render_yaw[idx];
    let dt = time.delta_secs();

    let (desired_pos, look_target) = match state.camera_mode {
        0 => (
            Vec3::new(tx + 15.0, 15.5, tz + 15.0),
            Vec3::new(tx, 0.5, tz),
        ),
        1 => (
            // Aérea Panorámica para observar los 800–1.500 camiones simultáneos en los 3 anillos
            Vec3::new(tx + 42.0, 52.0, tz + 42.0),
            Vec3::new(tx - 15.0, 0.0, tz),
        ),
        _ => {
            let fx = yaw.sin();
            let fz = yaw.cos();
            (
                Vec3::new(tx - fx * 10.5, 5.2, tz - fz * 10.5),
                Vec3::new(tx + fx * 6.0, 1.0, tz + fz * 6.0),
            )
        }
    };

    let blend = 1.0 - (-dt * 7.0).exp();
    cam_tf.translation = cam_tf.translation.lerp(desired_pos, blend);
    cam_tf.look_at(look_target, Vec3::Y);
}

fn update_hud_system(
    diagnostics: Res<DiagnosticsStore>,
    state: Res<NetGameState>,
    net: Res<NetClient>,
    mut q_text: Query<&mut Text, With<HudText>>,
) {
    let Some(mut text) = q_text.iter_mut().next() else {
        return;
    };

    let fps = diagnostics
        .get(&FrameTimeDiagnosticsPlugin::FPS)
        .and_then(|d| d.smoothed())
        .unwrap_or(0.0);

    let transport = { net.shared.lock().unwrap().transport_label.clone() };
    // Lo pendiente se muestra aparte: sumarlo al número daría un total falso, porque la base real no
    // se conoce hasta el primer snapshot de la sesión.
    let fleet = if state.pending_fleet_delta != 0 {
        format!("{} {:+} pendiente", state.target_racers, state.pending_fleet_delta)
    } else {
        state.target_racers.to_string()
    };
    let kmh = (state.curr_pred_state.speed.abs() * 3.6).round() as i32;
    let cam_name = match state.camera_mode {
        0 => "Isometrica",
        1 => "Panoramica 1500",
        _ => "Persecucion",
    };

    text.0 = format!(
        "BEVY 0.20 + AVIAN 0.8 + GPU STORAGEBUFFER (1 DRAW CALL)
         Transporte  : {}
         FPS         : {:>3.0}    | Tick Servidor : {:.2} ms
         Posicion    : #{}/{}  | Vuelta : {}   | {:>3} km/h
         Render GPU  : {:>4} camiones activos en 1 StorageBuffer (24 KB)
         AoI 3-Anill : R1={} (20Hz) | R2={} (10Hz) | R3={} (2-4Hz) | {:.1} KB/s
         Rollbacks   : {} (Prediccion con colision local + 4x Input UDP)
         ---------------------------------------------------------------
         [WASD/Flechas] Conducir   [Espacio] Turbo   [R] Reset
         [C] Camara ({})   [- / =] Flota ({})   [[ / ]] R1 ({}m)",
        transport,
        fps,
        state.server_tick_ms,
        state.my_rank,
        state.total_racers,
        state.my_lap,
        kmh,
        state.tracked_on_screen,
        state.last_near_count,
        state.last_mid_count,
        state.last_far_count,
        net.kbps,
        state.rollback_count,
        cam_name,
        fleet,
        state.ring1_radius,
    );
}

/// La conexión se abre en Startup y no en main(): bevy_winit solo ejecuta el primer `update()`
/// cuando el renderer está listo, así que un navegador sin WebGPU (que entra en pánico al crear la
/// superficie) no llega a conectarse ni deja un camión parado en el servidor.
fn connect_network_system(mut commands: Commands) {
    commands.insert_resource(NetClient::connect_auto());
}

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.62, 0.77, 0.91)))
        .insert_resource(Time::<Fixed>::from_hz(TICK_RATE as f64))
        .insert_resource(ClientTrack(TrackData::build()))
        .insert_resource(NetGameState::new())
        .add_plugins(
            DefaultPlugins
                .set(WindowPlugin {
                    primary_window: Some(Window {
                        title: "Bevy 0.20 + Avian 0.8 Racing — 1.500 Camiones (WebGPU StorageBuffer)".into(),
                        fit_canvas_to_parent: true,
                        prevent_default_event_handling: false,
                        ..default()
                    }),
                    ..default()
                })
                // En la web no hay archivos `.meta`: sin esto el AssetServer los pide, el hosting
                // responde HTML o 404 y el shader de la flota no llega a cargarse.
                .set(AssetPlugin {
                    meta_check: bevy::asset::AssetMetaCheck::Never,
                    ..default()
                }),
        )
        .add_plugins(MaterialPlugin::<TruckFleetMaterial>::default())
        .add_plugins(FrameTimeDiagnosticsPlugin::default())
        .add_systems(Startup, (connect_network_system, setup_scene))
        .add_systems(FixedUpdate, fixed_prediction_system)
        .add_systems(
            Update,
            (
                receive_network_system,
                hotkeys_system,
                update_gpu_fleet_buffer_system,
                update_camera_system,
                update_hud_system,
            )
                .chain(),
        )
        .run();
}
