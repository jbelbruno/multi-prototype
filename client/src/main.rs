mod fleet_render;
mod net;
#[cfg(not(target_arch = "wasm32"))]
mod net_native;
#[cfg(target_arch = "wasm32")]
mod net_wasm;
mod track_mesh;
#[cfg(all(feature = "telemetry", target_arch = "wasm32"))]
mod telemetry;

use std::collections::VecDeque;
use std::f32::consts::{PI, TAU};
use std::time::Duration;

use bevy::core_pipeline::tonemapping::Tonemapping;
use bevy::diagnostic::{DiagnosticsStore, FrameTimeDiagnosticsPlugin};
use bevy::prelude::*;
use bevy::render::storage::ShaderStorageBuffer;
use bevy::time::{TimeSystem, TimeUpdateStrategy};
use bevy::winit::{UpdateMode, WinitSettings};

use fleet_render::{
    spawn_gpu_fleet_entity, FleetGpuHandle, FleetRenderPlugin, FleetShadowMaterial,
    TruckFleetMaterial,
};
use net::NetClient;
use shared::constants::*;
use shared::physics::{
    normalize_angle, step_car_predicted_with_neighbors, turn_capacity, CarInput, CarState,
    NeighborSphere,
};
use shared::protocol::*;
use shared::track::{bot_cruise_speed, TrackData, TrackPose};
use track_mesh::spawn_continuous_track;

/// Un desfase mayor (m) entre lo dibujado y el estado corregido se coloca de golpe en vez de fundirse.
const SNAP_DISTANCE: f32 = 6.0;
/// Ritmo (1/s) al que se absorbe el desfase visual del camión propio tras una corrección.
const OWN_ERR_DECAY: f32 = 10.0;
/// Frecuencia (rad/s) del muelle críticamente amortiguado que absorbe el desfase de los camiones
/// ajenos (~0,6 s) y tope de la velocidad de ese desfase (m/s).
const REMOTE_ERR_OMEGA: f32 = 8.0;
const REMOTE_ERR_MAX_SPEED: f32 = 15.0;
/// Ajuste máximo del reloj de ticks del cliente para mantener la cola de inputs del servidor.
const TICK_CLOCK_MAX_ADJUST: f32 = 0.03;
/// Lo más que se extrapola un registro de un camión ajeno (s): los lejanos se refrescan cada ~0,9 s
/// (con 800 camiones) y al volver de segundo plano el más nuevo de uno puede ser así de viejo.
const MAX_REMOTE_LEAD: f32 = 2.0;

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
    /// Último tick predicho (el de `curr_pred_state`).
    client_tick: u32,
    initialized_pred: bool,
    prev_pred_state: CarState,
    curr_pred_state: CarState,
    /// Desfase visual del camión propio que queda por absorber tras una corrección: lo dibujado no
    /// salta, se va acercando al estado corregido.
    visual_err_x: f32,
    visual_err_z: f32,
    visual_err_yaw: f32,
    /// Parte del desfase visual que viene del último adelanto del reloj (se funde al mismo ritmo): no
    /// cuenta para colocar de golpe el camión en las correcciones siguientes (ver `absorb_correction`).
    jump_allow: f32,
    history: VecDeque<HistoryEntry>,
    recent_inputs: VecDeque<CarInput>,
    /// Último input predicho (sin reset): con él se rellenan los ticks al adelantar el reloj.
    last_input: CarInput,
    /// Dirección suavizada: el teclado da ±1 de golpe.
    steer_smooth: f32,
    /// Media de `input_depth` de los snapshots (ver `INPUT_TARGET_DEPTH`).
    input_depth_ema: f32,
    /// Tras un adelanto, la primera profundidad que cuenta sustituye a la media en vez de fundirse.
    reseed_depth: bool,
    /// Último tick del último adelanto del reloj. Un snapshot cuyo input más nuevo (`ack + depth`)
    /// es anterior se generó antes de que el servidor recibiera ese adelanto: no cuenta para las
    /// medias ni pide otro (ver `sync_tick_clock`).
    resync_guard: u32,
    /// Ida y vuelta en ticks (media): lo que va del último input que tenía el servidor al generar un
    /// snapshot hasta el tick predicho cuando ese snapshot llega.
    rtt_ticks_ema: f32,
    /// Adelantos de golpe del reloj de ticks y snapshots descartados por llegar desordenados.
    clock_jumps: u32,
    stale_snapshots: u32,
    /// Camiones ajenos colocados de golpe: al aparecer, y los que se recolocan porque su registro nuevo
    /// quedaba a más de `SNAP_DISTANCE` de lo dibujado.
    remote_placed: u32,
    remote_snaps: u32,
    rollback_count: u32,
    /// Corrección (m) del último rollback.
    last_rollback_err: f32,
    pending_reset: bool,
    /// Tick del último reset predicho mientras el servidor no lo muestre (ver `reconcile`).
    unconfirmed_reset: Option<u32>,
    /// El camión propio se acaba de colocar de golpe (inicio de la predicción, reset o una corrección
    /// grande): sus señales visuales (alabeo, cabeceo, freno) empiezan de cero.
    own_placed: bool,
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

    /// `ack_client_tick` del último snapshot: el tick propio que el servidor acababa de simular cuando
    /// tomó las posiciones de ese snapshot.
    last_ack: u32,
    /// Tiempo de la predicción (en ticks) dibujado en el frame anterior: los camiones ajenos avanzan
    /// al mismo ritmo que el propio.
    last_pred_time: f64,

    // Vecinos del Anillo 1 del último snapshot, tal como llegaron y como pose sobre la pista, para
    // predecir contactos (ver `neighbors_for_tick`).
    nb_raw: Vec<NeighborSphere>,
    nb_pose: Vec<TrackPose>,
    nb_scratch: Vec<NeighborSphere>,

    // Estado SoA de los 1.536 posibles camiones
    /// Llegada (s, `real_secs`) del snapshot más nuevo de la bandeja que trajo el último registro de
    /// cada camión (el propio lo refresca el render en cada frame); -100 = no visto.
    last_seen_time: Vec<f64>,
    /// Número de la bandeja (una por frame) en la que se colocó de golpe cada camión, y el de la actual.
    placed_batch: Vec<u32>,
    ingest_batch: u32,
    render_x: Vec<f32>,
    render_z: Vec<f32>,
    render_yaw: Vec<f32>,
    /// Último registro recibido de cada camión ajeno, como pose sobre la pista, y el `server_tick` del
    /// snapshot que lo trajo.
    rec_pose: Vec<TrackPose>,
    rec_stick: Vec<u32>,
    /// 0 = nada nuevo; 1 = registro nuevo que se funde con lo dibujado; 2 = colocar de golpe.
    rec_fresh: Vec<u8>,
    /// Pose que se dibuja (el último registro extrapolado hasta el presente de la predicción) y el
    /// desfase visual que queda por absorber tras cada registro nuevo.
    cur_pose: Vec<TrackPose>,
    err_x: Vec<f32>,
    err_z: Vec<f32>,
    err_yaw: Vec<f32>,
    /// Velocidad de ese desfase: al llegar un registro, lo dibujado sigue con la velocidad que llevaba.
    errv_x: Vec<f32>,
    errv_z: Vec<f32>,
    errv_yaw: Vec<f32>,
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
            visual_err_yaw: 0.0,
            jump_allow: 0.0,
            history: VecDeque::with_capacity(128),
            recent_inputs: VecDeque::with_capacity(INPUT_REDUNDANCY),
            last_input: CarInput::default(),
            steer_smooth: 0.0,
            input_depth_ema: INPUT_TARGET_DEPTH,
            reseed_depth: false,
            resync_guard: 0,
            rtt_ticks_ema: 2.0,
            clock_jumps: 0,
            stale_snapshots: 0,
            remote_placed: 0,
            remote_snaps: 0,
            rollback_count: 0,
            last_rollback_err: 0.0,
            pending_reset: false,
            unconfirmed_reset: None,
            own_placed: false,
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

            last_ack: 0,
            last_pred_time: 0.0,

            nb_raw: Vec::with_capacity(MAX_RING1_COUNT),
            nb_pose: Vec::with_capacity(MAX_RING1_COUNT),
            nb_scratch: Vec::with_capacity(MAX_RING1_COUNT),

            last_seen_time: vec![-100.0; MAX_RENDER_TRUCKS],
            placed_batch: vec![0; MAX_RENDER_TRUCKS],
            ingest_batch: 0,
            render_x: vec![0.0; MAX_RENDER_TRUCKS],
            render_z: vec![0.0; MAX_RENDER_TRUCKS],
            render_yaw: vec![0.0; MAX_RENDER_TRUCKS],
            rec_pose: vec![TrackPose::default(); MAX_RENDER_TRUCKS],
            rec_stick: vec![0; MAX_RENDER_TRUCKS],
            rec_fresh: vec![0; MAX_RENDER_TRUCKS],
            cur_pose: vec![TrackPose::default(); MAX_RENDER_TRUCKS],
            err_x: vec![0.0; MAX_RENDER_TRUCKS],
            err_z: vec![0.0; MAX_RENDER_TRUCKS],
            err_yaw: vec![0.0; MAX_RENDER_TRUCKS],
            errv_x: vec![0.0; MAX_RENDER_TRUCKS],
            errv_z: vec![0.0; MAX_RENDER_TRUCKS],
            errv_yaw: vec![0.0; MAX_RENDER_TRUCKS],
            flags: vec![0; MAX_RENDER_TRUCKS],
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn ingest_remote_update(
        &mut self,
        track: &TrackData,
        id: u16,
        x: f32,
        z: f32,
        yaw: f32,
        speed: f32,
        flags: u8,
        now: f64,
        stick: u32,
    ) {
        let idx = id as usize;
        if idx == 0 || idx >= MAX_RENDER_TRUCKS {
            return;
        }
        // Si se colocó de golpe en esta misma bandeja, se sigue colocando con los registros más nuevos:
        // con varios snapshots acumulados (al volver de segundo plano, al reconectar) quedaba en la
        // pose del más viejo y se deslizaba desde allí.
        let gap = now - self.last_seen_time[idx];
        let stale = gap > 2.5 || self.placed_batch[idx] == self.ingest_batch;
        self.last_seen_time[idx] = now;
        self.flags[idx] = flags;
        // El tramo del registro anterior solo sirve de pista si es reciente: `project` solo busca dos
        // tramos alrededor y, con una pista vieja, puede aceptar un tramo equivocado (s ~20 m mal).
        let hint = (gap < 0.5).then_some(self.rec_pose[idx].seg);
        self.rec_pose[idx] = track.pose_of(x, z, yaw, speed, hint);
        self.rec_stick[idx] = stick;
        if stale {
            self.placed_batch[idx] = self.ingest_batch;
            self.rec_fresh[idx] = 2;
        } else if self.rec_fresh[idx] != 2 {
            self.rec_fresh[idx] = 1;
        }
    }

    /// Vecinos del Anillo 1 en el momento en que el servidor simulará el tick `tick` propio. El
    /// snapshot trae sus posiciones al final del tick del servidor que simuló `last_ack`; el tick
    /// `last_ack + k` se simula k ticks del servidor después, con las posiciones del final del
    /// anterior, así que se extrapolan k − 1 ticks siguiendo la pista (y el paso compartido los
    /// avanza uno más, hasta el final del tick que simula). Antes se avanzaban en línea recta un tick
    /// por cada tick predicho desde que llegaba el snapshot, sin relación con ese momento, y el replay
    /// los usaba sin mover.
    fn neighbors_for_tick(&self, track: &TrackData, tick: u32, out: &mut Vec<NeighborSphere>) {
        out.clear();
        let lead = tick as i64 - self.last_ack as i64 - 1;
        if lead <= 0 {
            out.extend_from_slice(&self.nb_raw);
            return;
        }
        let h = lead.min(40) as f32 * TICK_DT;
        for p in &self.nb_pose {
            let e = track.extrapolate_pose(p, h);
            let (x, z, yaw) = track.pose_to_world(&e);
            out.push(NeighborSphere {
                x,
                z,
                vx: yaw.sin() * e.speed,
                vz: yaw.cos() * e.speed,
            });
        }
    }

    /// Predice un tick propio con `input`, lo guarda en el historial y devuelve el paquete con los
    /// últimos inputs para el servidor.
    fn predict_tick(&mut self, track: &TrackData, input: CarInput) -> Vec<u8> {
        self.client_tick = self.client_tick.wrapping_add(1);
        let tick = self.client_tick;
        let mut nbs = std::mem::take(&mut self.nb_scratch);
        self.neighbors_for_tick(track, tick, &mut nbs);
        self.prev_pred_state = self.curr_pred_state;
        let mut next = self.curr_pred_state;
        step_car_predicted_with_neighbors(&mut next, input, track, &nbs, TICK_DT);
        self.nb_scratch = nbs;
        self.curr_pred_state = next;
        if input.reset {
            // Un reset coloca el camión: se dibuja ya en su sitio, sin cruzar la pista durante un tick
            // ni arrastrar el desfase de una corrección anterior.
            self.unconfirmed_reset = Some(tick);
            self.prev_pred_state = next;
            self.visual_err_x = 0.0;
            self.visual_err_z = 0.0;
            self.visual_err_yaw = 0.0;
            self.jump_allow = 0.0;
            self.own_placed = true;
        }

        if self.history.len() >= 120 {
            self.history.pop_front();
        }
        self.history.push_back(HistoryEntry {
            tick,
            input,
            state: next,
        });
        self.last_input = CarInput {
            reset: false,
            ..input
        };

        // Ventana de los últimos 4 inputs (0 = más reciente)
        self.recent_inputs.push_front(input);
        while self.recent_inputs.len() > INPUT_REDUNDANCY {
            self.recent_inputs.pop_back();
        }
        let frames: Vec<CarInput> = self.recent_inputs.iter().copied().collect();
        encode_redundant_inputs(tick, &frames)
    }

    /// Posición y rumbo del camión propio tal como se dibujan (sin el desfase visual).
    fn own_render_pose(&self, overstep: f32) -> (f32, f32, f32) {
        let (p, c) = (self.prev_pred_state, self.curr_pred_state);
        (
            p.x + (c.x - p.x) * overstep,
            p.z + (c.z - p.z) * overstep,
            lerp_angle(p.yaw, c.yaw, overstep),
        )
    }

    /// Tras cambiar `prev/curr_pred_state` por una corrección: lo dibujado no salta, el desfase pasa
    /// al visual y se absorbe en unas décimas (salvo si el desfase total pasa de `snap_distance`, como
    /// con un reset: entonces se coloca).
    fn absorb_correction(&mut self, before: (f32, f32, f32), overstep: f32, snap_distance: f32) {
        let after = self.own_render_pose(overstep);
        let (dx, dz) = (before.0 - after.0, before.1 - after.1);
        // Cuenta el desfase total, sin lo que queda por fundir del último adelanto del reloj (que se
        // funde aunque pase de `SNAP_DISTANCE`). Sin descontarlo, cualquier corrección pequeña de los
        // ticks siguientes colocaba de golpe el camión. Y contando solo cada corrección, las de una
        // bandeja de snapshots al volver de segundo plano se sumaban hasta 24 m, dibujados como un
        // acelerón de 240 m/s.
        let (ex, ez) = (self.visual_err_x + dx, self.visual_err_z + dz);
        if ex.hypot(ez) > snap_distance + self.jump_allow {
            self.visual_err_x = 0.0;
            self.visual_err_z = 0.0;
            self.visual_err_yaw = 0.0;
            self.jump_allow = 0.0;
            self.own_placed = true;
        } else {
            self.visual_err_x += dx;
            self.visual_err_z += dz;
            self.visual_err_yaw = normalize_angle(self.visual_err_yaw + normalize_angle(before.2 - after.2));
        }
    }

    /// Reconciliación con el estado del servidor tras el tick `ack`. Si no coincide con lo predicho
    /// para ese tick, se rehace la predicción desde él con los inputs guardados. La física es la
    /// misma en los dos lados, así que solo difiere si hubo un contacto con un vecino que se movió
    /// distinto de lo extrapolado, o un input perdido.
    fn reconcile(
        &mut self,
        track: &TrackData,
        auth: CarState,
        ack: u32,
        reset_age: u8,
        overstep: f32,
    ) {
        let predicted = self.history.iter().find(|h| h.tick == ack).map(|h| h.state);
        while self.history.front().is_some_and(|f| f.tick <= ack) {
            self.history.pop_front();
        }
        // Un reset predicho que el servidor dice no haber aplicado aún (`reset_age`) le llegó tarde:
        // simuló ese tick sin él y lo aplicará en el siguiente que simule. Se rehace igual. Antes el
        // camión volvía a donde iba sin el reset y, al aplicarlo el servidor, otra vez al sitio del
        // reset: dos saltos de hasta 20 m en medio segundo.
        let mut inject_reset = false;
        if let Some(rt) = self.unconfirmed_reset {
            if ack >= rt {
                let applied = (reset_age > 0)
                    .then(|| ack.wrapping_sub(reset_age as u32 - 1))
                    .is_some_and(|t| t >= rt);
                // Pasada la ventana de `reset_age` ya no se sabe: se deja de rehacer.
                if applied || ack - rt >= RESET_ECHO_TICKS {
                    self.unconfirmed_reset = None;
                } else if let Some(first) = self.history.front_mut() {
                    first.input.reset = true;
                    inject_reset = true;
                }
            }
        }
        let mut err = None;
        if let Some(h) = predicted {
            let pos_err = (h.x - auth.x).hypot(h.z - auth.z);
            let yaw_err = normalize_angle(h.yaw - auth.yaw).abs();
            let spd_err = (h.speed - auth.speed).abs();
            if pos_err <= 0.03 && yaw_err <= 0.01 && spd_err <= 0.08 && !inject_reset {
                return;
            }
            err = Some(pos_err);
        }
        // Si el tick no está en el historial (ya se reconcilió, o el servidor va por delante de lo
        // predicho) se rehace todo desde el servidor igualmente.

        let old_curr = self.curr_pred_state;
        let before = self.own_render_pose(overstep);
        let mut nbs = std::mem::take(&mut self.nb_scratch);
        let mut replay = auth;
        let mut before_last = auth;
        let last_reset = self.history.back().is_some_and(|h| h.input.reset);
        for i in 0..self.history.len() {
            let entry = self.history[i];
            self.neighbors_for_tick(track, entry.tick, &mut nbs);
            before_last = replay;
            step_car_predicted_with_neighbors(&mut replay, entry.input, track, &nbs, TICK_DT);
            self.history[i].state = replay;
        }
        self.nb_scratch = nbs;
        // Antes `prev` y `curr` quedaban iguales: el camión se paraba hasta el siguiente tick y luego
        // saltaba. Ahora `prev` es el tick anterior rehecho y la interpolación sigue (salvo si el
        // último es un reset, que se dibuja ya colocado).
        self.prev_pred_state = if last_reset { replay } else { before_last };
        self.curr_pred_state = replay;
        self.absorb_correction(before, overstep, SNAP_DISTANCE);
        self.rollback_count += 1;
        // Sin el tick en el historial, lo que se movió la predicción del tick actual. Antes se medía la
        // distancia del tick actual al de `ack`: varios metros de error que no existían.
        self.last_rollback_err =
            err.unwrap_or_else(|| (replay.x - old_curr.x).hypot(replay.z - old_curr.z));
    }

    /// Reloj de ticks: lo que diga el servidor de su cola de inputs propios. Con margen de sobra o
    /// escaso, el paso fijo se alarga o acorta un poco. Si los inputs llegan tarde de forma sostenida
    /// (no por un pico suelto) o el servidor ya va por delante del último tick predicho, se adelanta
    /// de golpe prediciendo los ticks que faltan con el input que usará el servidor: el último, o
    /// ninguno en los que simule sin mandos antes de que le lleguen. `newest_in_batch`: el snapshot es
    /// el más nuevo de los que se procesan en este frame.
    #[allow(clippy::too_many_arguments)]
    fn sync_tick_clock(
        &mut self,
        track: &TrackData,
        net: &mut NetClient,
        fixed_time: &mut Time<Fixed>,
        ack: u32,
        depth: i8,
        starved: u8,
        overstep: f32,
        newest_ack: u32,
        newest_in_batch: bool,
        late_ticks: f32,
    ) {
        // Un snapshot que no va por detrás no muestra un déficit mucho mayor que una ida y vuelta: uno
        // mayor es de antes de un corte de la red (el servidor siguió gastando ticks sin mandos
        // mientras los inputs no llegaban), y adelantaba el reloj de 5 a 17 ticks sin que se hubiera
        // desfasado. Con 4 ticks de margen, una subida sostenida de la latencia de subida se sigue
        // alcanzando igual de rápido (con 1, la media vieja de la ida y vuelta la frenaba).
        let d = (depth as f32).max(-(self.rtt_ticks_ema + 4.0));
        // Un snapshot cuyo input más nuevo (`ack + depth`) es anterior a `resync_guard` se generó antes
        // de que el servidor recibiera los ticks del último adelanto, y su profundidad no los cuenta:
        // no entra en las medias ni pide otro adelanto. Antes solo se miraba `ack`, que el servidor
        // alcanza rellenando con el último input antes de que llegue la ráfaga, y la media seguía
        // acumulando esas profundidades viejas: el adelanto siguiente salía de varios ticks de más.
        // Con la profundidad saturada (-128: el servidor lleva más de 6 s sin inputs, p. ej. con el
        // canal de subida perdido) `ack + depth` ya no es el input más nuevo que tenía, y un adelanto no
        // ayudaría.
        let seen = depth != i8::MIN && ack as i64 + depth as i64 >= self.resync_guard as i64;
        if seen {
            if std::mem::take(&mut self.reseed_depth) {
                // La primera tras un adelanto se toma tal cual: fundida desde 2, si el adelanto se
                // había quedado corto el siguiente llegaba 11 snapshots después, con el servidor
                // rellenando mientras tanto con el último input.
                self.input_depth_ema = d;
            } else {
                self.input_depth_ema += (d - self.input_depth_ema) * 0.15;
            }
            // Con la cola sana, el tick predicho menos el último input que tenía el servidor es la ida
            // y vuelta en ticks. Solo con el snapshot más nuevo de la bandeja: los anteriores se
            // comparan con el mismo tick predicho y la inflaban (de 2 a 7,7 ticks tras un parón de 1 s).
            if newest_in_batch && ack < self.client_tick && depth >= 0 {
                let rtt = (self.client_tick - ack) as f32 - d;
                if (0.0..=30.0).contains(&rtt) {
                    self.rtt_ticks_ema += (rtt - self.rtt_ticks_ema) * 0.1;
                }
            }
        }

        // Si el servidor ya va por delante del último tick predicho, se adelanta con el snapshot más
        // nuevo de la bandeja: al volver de segundo plano llegan juntos muchos que ya van por delante
        // (el servidor siguió simulando el camión sin mandos), y adelantar con cada uno de ellos
        // encadenaba adelantos y dejaba el reloj corto.
        let behind = ack >= self.client_tick;
        // Si el más nuevo de la bandeja va por detrás, el adelanto lo hace él (y lo mide por la ida y
        // vuelta). Antes uno anterior de la misma bandeja podía adelantar por la media, dejar el reloj
        // corto y por delante del más nuevo, y encadenar dos a cuatro adelantos.
        let newest_behind = newest_ack >= self.client_tick;
        if (behind && newest_in_batch)
            || (!behind && !newest_behind && seen && self.input_depth_ema < -0.5)
        {
            let ahead = if behind {
                // El servidor ya simuló, con el último input o sin mandos, ticks que aquí no se
                // predijeron (la pestaña se paró, o se dio al jugador por ausente). `reconcile` ya
                // dejó el estado propio en el de `ack` con el historial vacío: el reloj se pone en
                // `ack` y se predice el margen más la ida y vuelta, para que los inputs siguientes
                // lleguen a tiempo. Antes se predecían desde ese estado los ticks que faltaban sin
                // mover el reloj, y la predicción quedaba `ack - client_tick` ticks por delante de su
                // número: al siguiente snapshot, un rollback de varios metros.
                self.client_tick = ack;
                // Más lo que se tardó en procesar la bandeja hasta aquí (`late_ticks`): al volver de
                // segundo plano trae decenas de snapshots, y mientras se procesan el servidor sigue
                // simulando. Sin contarlo la cola quedaba en 1 tras 4 s oculta y tardaba unos 3 s en
                // volver a 2. Medio tick de margen: quedarse corto deja al servidor sin inputs.
                INPUT_TARGET_DEPTH + self.rtt_ticks_ema + late_ticks.max(0.0) + 0.5
            } else {
                INPUT_TARGET_DEPTH - self.input_depth_ema
            };
            let skip = (ahead.ceil() as i64).clamp(1, 40) as u32;
            self.clock_jumps += 1;
            let before = self.own_render_pose(overstep);
            let input = self.last_input;
            // Los ticks que el servidor simule antes de que le llegue la ráfaga los simula con el
            // último input que recibió o, si ya lleva `SILENT_INPUT_TICKS` sin paquetes, sin mandos:
            // su input más nuevo, `ack + depth`, le llegó con la cola en `INPUT_TARGET_DEPTH`. Antes
            // se predecían todos con el último input y, tras un parón del hilo con las teclas
            // pulsadas, venían varios rollbacks seguidos.
            let coast_after = if depth == i8::MIN {
                Some(ack)
            } else {
                (behind && depth < 0).then(|| {
                    (ack as i64 + depth as i64 + SILENT_INPUT_TICKS as i64
                        - INPUT_TARGET_DEPTH as i64)
                        .max(0) as u32
                })
            };
            let before_burst = if behind {
                (self.rtt_ticks_ema + late_ticks.max(0.0)).round().max(0.0) as u32
            } else {
                0
            };
            for k in 0..skip {
                let tick = self.client_tick.wrapping_add(1);
                let coast = k < before_burst && coast_after.is_some_and(|c| tick > c);
                let pkt = self.predict_tick(track, if coast { CarInput::default() } else { input });
                net.send_datagram(pkt);
            }
            net.flush();
            // Lo que avanza el reloj es tiempo, no una corrección: se funde aunque pase de
            // `SNAP_DISTANCE` (con turbo, 4 ticks son 6,5 m y el camión propio saltaba de golpe).
            let travel = skip as f32 * self.curr_pred_state.speed.abs() * TICK_DT;
            self.absorb_correction(before, overstep, SNAP_DISTANCE + travel);
            self.jump_allow = self.jump_allow.max(self.visual_err_x.hypot(self.visual_err_z));
            self.resync_guard = self.client_tick;
            self.input_depth_ema = INPUT_TARGET_DEPTH;
            self.reseed_depth = true;
        }

        let mut scale = 1.0
            + ((self.input_depth_ema - INPUT_TARGET_DEPTH) * 0.015)
                .clamp(-TICK_CLOCK_MAX_ADJUST, TICK_CLOCK_MAX_ADJUST);
        if starved > 0 && seen {
            scale = scale.min(1.0 - TICK_CLOCK_MAX_ADJUST * 0.5);
        }
        fixed_time.set_timestep(Duration::from_secs_f64(TICK_DT as f64 * scale as f64));
    }
}

fn setup_scene(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut std_materials: ResMut<Assets<StandardMaterial>>,
    mut fleet_materials: ResMut<Assets<TruckFleetMaterial>>,
    mut shadow_materials: ResMut<Assets<FleetShadowMaterial>>,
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
        &mut shadow_materials,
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
    mut fixed_time: ResMut<Time<Fixed>>,
    mut net: ResMut<NetClient>,
    mut state: ResMut<NetGameState>,
    track_res: Res<ClientTrack>,
) {
    let real_now = real_secs(&real_time);
    let track = &track_res.0;
    let overstep = fixed_time.overstep_fraction();

    // Para medir lo que tarda en procesarse la bandeja (ver `sync_tick_clock`).
    let batch_start = bevy::utils::Instant::now();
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
    // `server_tick` y `ack` del snapshot más nuevo de la bandeja (ver `sync_tick_clock`).
    let newest_snapshot = packets
        .iter()
        .filter(|p| p.first() == Some(&MSG_SNAPSHOT))
        .filter_map(|p| read_snapshot_header(p))
        .max_by_key(|h| h.server_tick)
        .map(|h| (h.server_tick, h.ack_client_tick));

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
                    // Su reloj de ticks empieza de nuevo: la predicción se reinicia con el primer
                    // snapshot de la sesión.
                    state.initialized_pred = false;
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
                let first = std::mem::take(&mut state.session_first_snapshot);
                if first && state.last_server_tick.is_some_and(|t| hdr.server_tick < t) {
                    state.last_seen_time.fill(-100.0);
                }
                // Dentro de la sesión, un snapshot que no es más nuevo que el último procesado llegó
                // desordenado (los datagramas de WebTransport no guardan el orden) y se descarta:
                // rehacer la predicción desde él la dejaba un tick atrasada, con un rollback en el
                // snapshot siguiente, y devolvía los camiones ajenos a donde estaban.
                if !first && state.last_server_tick.is_some_and(|t| hdr.server_tick <= t) {
                    state.stale_snapshots += 1;
                    continue;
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

                let ack = hdr.ack_client_tick;
                state.nb_raw.clear();
                state.nb_pose.clear();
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
                            track,
                            ent.id,
                            ent.x,
                            ent.z,
                            ent.yaw,
                            ent.speed_mps,
                            ent.flags,
                            rx_now,
                            hdr.server_tick,
                        );
                        // Para predecir contactos solo cuentan los otros humanos: en el servidor los
                        // bots no mueven al camión propio (lo rodean o rebotan en él).
                        if (ent.flags & FLAG_IS_BOT) == 0 {
                            state.nb_raw.push(NeighborSphere {
                                x: ent.x,
                                z: ent.z,
                                vx: ent.yaw.sin() * ent.speed_mps,
                                vz: ent.yaw.cos() * ent.speed_mps,
                            });
                            let pose = if (ent.id as usize) < MAX_RENDER_TRUCKS {
                                state.rec_pose[ent.id as usize]
                            } else {
                                track.pose_of(ent.x, ent.z, ent.yaw, ent.speed_mps, None)
                            };
                            state.nb_pose.push(pose);
                        }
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
                            track,
                            ent.id,
                            ent.x,
                            ent.z,
                            ent.yaw,
                            ent.speed_mps,
                            ent.flags,
                            rx_now,
                            hdr.server_tick,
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
                            track,
                            ent.id,
                            ent.x,
                            ent.z,
                            ent.yaw,
                            ent.speed_mps,
                            ent.flags,
                            rx_now,
                            hdr.server_tick,
                        );
                    }
                }

                // --- Reconciliación con el estado del servidor y reloj de ticks ---
                state.last_ack = ack;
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
                        state.visual_err_x = 0.0;
                        state.visual_err_z = 0.0;
                        state.visual_err_yaw = 0.0;
                        state.jump_allow = 0.0;
                        state.history.clear();
                        state.recent_inputs.clear();
                        state.unconfirmed_reset = None;
                        // El siguiente tick predicho es el siguiente que simulará el servidor; el
                        // reloj se adelanta lo que haga falta con los snapshots que vengan.
                        state.client_tick = ack;
                        state.resync_guard = 0;
                        state.input_depth_ema = INPUT_TARGET_DEPTH;
                        state.reseed_depth = false;
                        state.initialized_pred = true;
                        state.own_placed = true;
                        // Unos ticks neutros por delante, para que el servidor empiece con margen en
                        // la cola (el camión está parado).
                        for _ in 0..INPUT_TARGET_DEPTH as u32 {
                            let pkt = state.predict_tick(track, CarInput::default());
                            net.send_datagram(pkt);
                        }
                        net.flush();
                    } else {
                        state.reconcile(track, auth_car, ack, hdr.reset_age, overstep);
                        state.sync_tick_clock(
                            track,
                            &mut net,
                            &mut fixed_time,
                            ack,
                            hdr.input_depth,
                            hdr.input_starved,
                            overstep,
                            newest_snapshot.map_or(ack, |n| n.1),
                            newest_snapshot.map(|n| n.0) == Some(hdr.server_tick),
                            batch_start.elapsed().as_secs_f32() / TICK_DT,
                        );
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

/// Un paso `dt` de un desfase (`e`, con velocidad `v`) que vuelve a cero como un muelle críticamente
/// amortiguado de frecuencia `REMOTE_ERR_OMEGA`; `keep` es `exp(-REMOTE_ERR_OMEGA * dt)`. Es la
/// solución exacta, estable con cualquier `dt`.
fn damp_err(e: f32, v: f32, keep: f32, dt: f32) -> (f32, f32) {
    let w = REMOTE_ERR_OMEGA;
    let t = v + w * e;
    ((e + t * dt) * keep, (v - w * t * dt) * keep)
}

/// Velocidad (vx, vz, giro) con que se mueve en el mundo una pose extrapolada siguiendo la pista (con
/// la regla de los bots si se da su velocidad de crucero).
fn pose_velocity(track: &TrackData, pose: &TrackPose, bot_cruise: Option<f32>) -> (f32, f32, f32) {
    const H: f32 = 0.05;
    let (x0, z0, y0) = track.pose_to_world(pose);
    let ahead = match bot_cruise {
        Some(c) => track.extrapolate_bot_pose(pose, H, c),
        None => track.extrapolate_pose(pose, H),
    };
    let (x1, z1, y1) = track.pose_to_world(&ahead);
    ((x1 - x0) / H, (z1 - z0) / H, normalize_angle(y1 - y0) / H)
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
    #[cfg(all(feature = "telemetry", target_arch = "wasm32"))]
    if let Some((t, s)) = telemetry::autopilot_input(&state.curr_pred_state, &track_res.0) {
        throttle = t;
        steer = s;
    }

    // Volante: el teclado da ±1 de golpe y el camión cambiaba de giro de un tick a otro. Ahora la
    // dirección llega a tope en ~0,17 s y vuelve al centro algo más deprisa.
    let target = steer.clamp(-1.0, 1.0);
    let current = state.steer_smooth;
    let returning = target.abs() < current.abs() || target * current < 0.0;
    let max_step = if returning { 9.0 } else { 6.0 } * TICK_DT;
    state.steer_smooth = current + (target - current).clamp(-max_step, max_step);

    // Cuantizado como viaja por la red: el servidor simula exactamente este input.
    let input = CarInput {
        throttle: throttle.clamp(-1.0, 1.0),
        steer: state.steer_smooth,
        boost: keys.pressed(KeyCode::Space) || state.touch_boost,
        reset: state.pending_reset,
    }
    .quantized();
    state.pending_reset = false;

    let pkt = state.predict_tick(&track_res.0, input);
    net.send_datagram(pkt);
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

/// Alabeo máximo (rad) de la carrocería en curva y cabeceo máximo (rad) al frenar o acelerar.
const MAX_BODY_ROLL: f32 = 0.085;
const MAX_BODY_PITCH: f32 = 0.05;
/// Ángulo (rad) de las ruedas delanteras con la dirección a fondo.
const MAX_WHEEL_ANGLE: f32 = 0.45;

/// Señales visuales de movimiento de cada camión: la carrocería se inclina en las curvas, cabecea al
/// frenar y al acelerar, las ruedas delanteras giran y se encienden las luces de freno. Solo afectan
/// al dibujo; se calculan a partir de lo que se dibuja (rumbo) y de la velocidad de cada camión.
struct MotionCues {
    valid: Vec<bool>,
    prev_x: Vec<f32>,
    prev_z: Vec<f32>,
    prev_yaw: Vec<f32>,
    /// Velocidad filtrada (m/s); su derivada es la aceleración longitudinal.
    speed_lp: Vec<f32>,
    a_lon: Vec<f32>,
    yaw_rate: Vec<f32>,
    roll: Vec<f32>,
    roll_v: Vec<f32>,
    pitch: Vec<f32>,
    pitch_v: Vec<f32>,
    steer: Vec<f32>,
    brake: Vec<f32>,
}

impl Default for MotionCues {
    fn default() -> Self {
        let n = MAX_RENDER_TRUCKS;
        Self {
            valid: vec![false; n],
            prev_x: vec![0.0; n],
            prev_z: vec![0.0; n],
            prev_yaw: vec![0.0; n],
            speed_lp: vec![0.0; n],
            a_lon: vec![0.0; n],
            yaw_rate: vec![0.0; n],
            roll: vec![0.0; n],
            roll_v: vec![0.0; n],
            pitch: vec![0.0; n],
            pitch_v: vec![0.0; n],
            steer: vec![0.0; n],
            brake: vec![0.0; n],
        }
    }
}

impl MotionCues {
    /// Avanza un frame las señales del camión `i` dibujado en `(x, z, yaw)` a `speed` m/s y devuelve
    /// `(alabeo, cabeceo, ángulo de las ruedas delanteras, freno)` para el shader. `steer` y
    /// `braking` se conocen para el camión propio; para los ajenos se deducen del giro y la frenada.
    /// `dt` es el del frame acotado (para los muelles) y `frame_dt`, el real. `absorbed` es lo que la
    /// corrección que se funde movió el camión en este frame, si se sabe (el propio).
    #[allow(clippy::too_many_arguments)]
    fn update(
        &mut self,
        i: usize,
        x: f32,
        z: f32,
        yaw: f32,
        speed: f32,
        steer: Option<f32>,
        braking: Option<bool>,
        dt: f32,
        frame_dt: f32,
        absorbed: f32,
    ) -> Vec4 {
        let moved = (x - self.prev_x[i]).hypot(z - self.prev_z[i]);
        // Quien coloca un camión de golpe lo marca (`valid = false`); por si acaso, también cuenta un
        // salto mayor que lo que puede moverse en el frame. Antes solo se deducía de la distancia con
        // el dt acotado a 50 ms, y saltaba con cualquier frame largo o adelanto del reloj con turbo:
        // la carrocería se enderezaba de golpe y se apagaban las luces de freno.
        if !self.valid[i] || moved > SNAP_DISTANCE + MAX_BOOST_SPEED * frame_dt + absorbed {
            // Primera vez o colocado de golpe: sin inercia que arrastrar.
            self.valid[i] = true;
            self.speed_lp[i] = speed;
            self.a_lon[i] = 0.0;
            self.yaw_rate[i] = 0.0;
            self.roll[i] = 0.0;
            self.roll_v[i] = 0.0;
            self.pitch[i] = 0.0;
            self.pitch_v[i] = 0.0;
            self.steer[i] = steer.unwrap_or(0.0);
            self.brake[i] = 0.0;
        } else if dt > 0.0 {
            let k_yaw = 1.0 - (-dt * 10.0).exp();
            let raw_rate = normalize_angle(yaw - self.prev_yaw[i]) / dt;
            self.yaw_rate[i] += (raw_rate - self.yaw_rate[i]) * k_yaw;
            // La velocidad de los ajenos cambia a saltos (con cada registro): filtrada, su derivada es
            // una aceleración suave.
            self.a_lon[i] = (speed - self.speed_lp[i]) * 4.0;
            self.speed_lp[i] += self.a_lon[i] * dt;
            let v = self.speed_lp[i];
            let a_lat = v * self.yaw_rate[i];

            // Muelle amortiguado (ζ ≈ 0,6): la carrocería se asienta con un pequeño rebote.
            const K: f32 = 140.0;
            const C: f32 = 14.0;
            let roll_t = MAX_BODY_ROLL * (a_lat / 30.0).tanh();
            let pitch_t = MAX_BODY_PITCH * (-self.a_lon[i] / 15.0).tanh();
            self.roll_v[i] += (K * (roll_t - self.roll[i]) - C * self.roll_v[i]) * dt;
            self.roll[i] += self.roll_v[i] * dt;
            self.pitch_v[i] += (K * (pitch_t - self.pitch[i]) - C * self.pitch_v[i]) * dt;
            self.pitch[i] += self.pitch_v[i] * dt;

            let steer_t = steer.unwrap_or_else(|| {
                let cap = turn_capacity(v);
                if cap > 0.3 {
                    (-self.yaw_rate[i] / (cap * v.signum())).clamp(-1.0, 1.0)
                } else {
                    0.0
                }
            });
            self.steer[i] += (steer_t - self.steer[i]) * (1.0 - (-dt * 12.0).exp());

            let on = braking.unwrap_or_else(|| {
                // Con histéresis para que no parpadee.
                let limit = if self.brake[i] > 0.5 { -2.5 } else { -6.0 };
                self.a_lon[i] < limit
            });
            let target = if on { 1.0 } else { 0.0 };
            self.brake[i] += (target - self.brake[i]) * (1.0 - (-dt * 18.0).exp());
        }
        self.prev_x[i] = x;
        self.prev_z[i] = z;
        self.prev_yaw[i] = yaw;
        Vec4::new(
            self.roll[i].clamp(-0.15, 0.15),
            self.pitch[i].clamp(-0.1, 0.1),
            -self.steer[i] * MAX_WHEEL_ANGLE,
            self.brake[i],
        )
    }
}

/// Avanza los 1.500 camiones hasta el presente de la predicción y los deja en `FleetGpuHandle`, que
/// `fleet_render` sube a la GPU en el mismo frame.
#[allow(clippy::too_many_arguments)]
fn update_gpu_fleet_buffer_system(
    time: Res<Time>,
    real_time: Res<Time<Real>>,
    fixed_time: Res<Time<Fixed>>,
    track_res: Res<ClientTrack>,
    mut state: ResMut<NetGameState>,
    mut fleet_gpu: ResMut<FleetGpuHandle>,
    mut cues: Local<MotionCues>,
) {
    let track = &track_res.0;
    // Las edades de los registros van en el reloj de `real_secs`, como `last_seen_time`; el movimiento
    // sigue con el delta virtual, acotado.
    let now = real_secs(&real_time);
    let frame_dt = time.delta_secs();
    let dt = frame_dt.min(0.05);
    let overstep = fixed_time.overstep_fraction();

    // Presente de la predicción: el camión propio se dibuja entre los ticks `client_tick - 1` y
    // `client_tick`. Los ajenos se extrapolan hasta ese mismo momento (en el servidor) y avanzan a su
    // ritmo, así un camión al lado del propio se ve donde el servidor lo tendrá cuando simule el
    // input propio, en vez de una latencia por detrás.
    let pred_time = state.client_tick as f64 - 1.0 + overstep as f64;
    let (dt_pred, lead_base) = if state.initialized_pred {
        // Acotado a dos frames: si el reloj de ticks se adelanta de golpe, los camiones ajenos no
        // saltan; el adelanto se recupera con sus registros siguientes, que se funden.
        let d = ((pred_time - state.last_pred_time) as f32 * TICK_DT).clamp(0.0, dt * 2.0);
        (d, Some(pred_time))
    } else {
        (dt, None)
    };
    state.last_pred_time = pred_time;

    // Camión propio: interpolado entre ticks más el desfase de la última corrección, que se absorbe.
    // Tras un adelanto grande del reloj ese desfase pasa de `SNAP_DISTANCE`, y lo que se funde en un
    // frame no debe contar como camión colocado de golpe.
    let decay = (-dt * OWN_ERR_DECAY).exp();
    let own_absorbed = state.visual_err_x.hypot(state.visual_err_z) * (1.0 - decay);
    state.visual_err_x *= decay;
    state.visual_err_z *= decay;
    state.visual_err_yaw *= decay;
    state.jump_allow *= decay;
    let (ox, oz, oyaw) = state.own_render_pose(overstep);
    let my_x = ox + state.visual_err_x;
    let my_z = oz + state.visual_err_z;
    let my_yaw = normalize_angle(oyaw + state.visual_err_yaw);

    let my_idx = state.my_id as usize;
    let own_placed = std::mem::take(&mut state.own_placed);
    if my_idx > 0 && my_idx < MAX_RENDER_TRUCKS {
        if own_placed {
            cues.valid[my_idx] = false;
        }
        state.render_x[my_idx] = my_x;
        state.render_z[my_idx] = my_z;
        state.render_yaw[my_idx] = my_yaw;
        state.last_seen_time[my_idx] = now;
    }

    let err_keep = (-dt * REMOTE_ERR_OMEGA).exp();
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
            fleet_gpu.cpu_extra[idx] = Vec4::ZERO;
            cues.valid[idx] = false;
            continue;
        }

        if idx != my_idx {
            // El desfase avanza hasta este frame. Antes se reducía exponencialmente: con cada registro
            // nuevo la velocidad dibujada cambiaba de golpe en un frame (un tirón pequeño cada vez que
            // llegaba uno, varias veces por segundo en los lejanos). Con un muelle críticamente
            // amortiguado la corrección arranca con la velocidad que ya llevaba.
            let (ex, vx) = damp_err(state.err_x[idx], state.errv_x[idx], err_keep, dt);
            let (ez, vz) = damp_err(state.err_z[idx], state.errv_z[idx], err_keep, dt);
            let (eyaw, vyaw) = damp_err(state.err_yaw[idx], state.errv_yaw[idx], err_keep, dt);
            (state.err_x[idx], state.errv_x[idx]) = (ex, vx);
            (state.err_z[idx], state.errv_z[idx]) = (ez, vz);
            (state.err_yaw[idx], state.errv_yaw[idx]) = (eyaw, vyaw);
            // Los bots se extrapolan con la regla de su IA (velocidad de crucero, frenan antes de las
            // curvas y giran hacia su carril); los humanos, a velocidad constante.
            let bot_cruise =
                ((state.flags[idx] & FLAG_IS_BOT) != 0).then(|| bot_cruise_speed(idx as u16));
            match bot_cruise {
                Some(c) => track.advance_bot_pose(&mut state.cur_pose[idx], dt_pred, c),
                None => track.advance_pose(&mut state.cur_pose[idx], dt_pred),
            }

            // Último registro extrapolado siguiendo la pista hasta el presente de la predicción; lo
            // que se dibujaba pasa a ser desfase (posición y velocidad) respecto del registro nuevo.
            let fresh = std::mem::take(&mut state.rec_fresh[idx]);
            if fresh != 0 {
                // Lo que el presente de la predicción va por delante del snapshot más nuevo, más lo que
                // el registro es más viejo que él. Antes se medía desde el `ack` del snapshot que lo
                // trajo, que el servidor no avanzaba mientras no simulaba ticks propios (pestaña
                // oculta): al volver, los lejanos quedaban hasta 0,8 s atrás y saltaban otra vez.
                let lead = lead_base.map_or(0.0, |t| {
                    let age = state
                        .last_server_tick
                        .map_or(0, |s| s.wrapping_sub(state.rec_stick[idx]) as i32)
                        .max(0);
                    ((t - state.last_ack as f64 + age as f64) as f32 * TICK_DT)
                        .clamp(0.0, MAX_REMOTE_LEAD)
                });
                let new_pose = match bot_cruise {
                    Some(c) => track.extrapolate_bot_pose(&state.rec_pose[idx], lead, c),
                    None => track.extrapolate_pose(&state.rec_pose[idx], lead),
                };
                let (px, pz, pyaw) = track.pose_to_world(&state.cur_pose[idx]);
                let (nx, nz, nyaw) = track.pose_to_world(&new_pose);
                let ex = px + state.err_x[idx] - nx;
                let ez = pz + state.err_z[idx] - nz;
                let snap = ex.hypot(ez) > SNAP_DISTANCE;
                if fresh == 2 {
                    state.remote_placed += 1;
                } else if snap {
                    state.remote_snaps += 1;
                }
                if fresh == 2 || snap {
                    cues.valid[idx] = false;
                    state.err_x[idx] = 0.0;
                    state.err_z[idx] = 0.0;
                    state.err_yaw[idx] = 0.0;
                    state.errv_x[idx] = 0.0;
                    state.errv_z[idx] = 0.0;
                    state.errv_yaw[idx] = 0.0;
                } else {
                    let (ovx, ovz, ow) = pose_velocity(track, &state.cur_pose[idx], bot_cruise);
                    let (nvx, nvz, nw) = pose_velocity(track, &new_pose, bot_cruise);
                    let vmax = REMOTE_ERR_MAX_SPEED;
                    state.err_x[idx] = ex;
                    state.err_z[idx] = ez;
                    state.err_yaw[idx] = normalize_angle(pyaw + state.err_yaw[idx] - nyaw);
                    state.errv_x[idx] = (ovx + state.errv_x[idx] - nvx).clamp(-vmax, vmax);
                    state.errv_z[idx] = (ovz + state.errv_z[idx] - nvz).clamp(-vmax, vmax);
                    state.errv_yaw[idx] = (ow + state.errv_yaw[idx] - nw).clamp(-6.0, 6.0);
                }
                state.cur_pose[idx] = new_pose;
            }

            let (x, z, yaw) = track.pose_to_world(&state.cur_pose[idx]);
            state.render_x[idx] = x + state.err_x[idx];
            state.render_z[idx] = z + state.err_z[idx];
            state.render_yaw[idx] = normalize_angle(yaw + state.err_yaw[idx]);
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

        let (speed, steer, braking) = if idx == my_idx {
            let (p, c) = (&state.prev_pred_state, &state.curr_pred_state);
            let braking = state.last_input.throttle < -0.05 && c.speed > 0.4;
            (
                p.speed + (c.speed - p.speed) * overstep,
                Some(state.steer_smooth),
                Some(braking),
            )
        } else {
            (state.cur_pose[idx].speed, None, None)
        };
        fleet_gpu.cpu_extra[idx] = cues.update(
            idx,
            state.render_x[idx],
            state.render_z[idx],
            state.render_yaw[idx],
            speed,
            steer,
            braking,
            dt,
            frame_dt,
            if idx == my_idx { own_absorbed } else { 0.0 },
        );
        active_rendered += 1;
    }

    state.tracked_on_screen = active_rendered;
}

fn update_camera_system(
    time: Res<Time>,
    state: Res<NetGameState>,
    mut q_cam: Query<&mut Transform, With<MainCamera>>,
    mut cam_yaw: Local<Option<f32>>,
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

    // La cámara de persecución sigue el rumbo con algo de retraso: así los giros bruscos del volante
    // o de un choque no la sacuden.
    let smooth_yaw = match *cam_yaw {
        Some(prev) => lerp_angle(prev, yaw, 1.0 - (-dt * 5.0).exp()),
        None => yaw,
    };
    *cam_yaw = Some(smooth_yaw);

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
            let fx = smooth_yaw.sin();
            let fz = smooth_yaw.cos();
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
    real_time: Res<Time<Real>>,
    diagnostics: Res<DiagnosticsStore>,
    state: Res<NetGameState>,
    net: Res<NetClient>,
    mut q_text: Query<&mut Text, With<HudText>>,
    mut last_update: Local<f64>,
) {
    // Cinco veces por segundo basta: cambiar el texto obliga a Bevy a volver a maquetar todas sus
    // letras, y hacerlo en cada frame añadía trabajo y variación al tiempo de frame.
    let now = real_secs(&real_time);
    if now - *last_update < 0.2 {
        return;
    }
    *last_update = now;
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
    // Cada camión del anillo 3 recibe un registro cada tantos snapshots como vueltas da su rotación.
    let far_pool = (state.total_racers as f32
        - state.last_near_count as f32
        - state.last_mid_count as f32
        - 1.0)
        .max(1.0);
    let far_hz = (state.last_far_count as f32 / far_pool * TICK_RATE as f32).min(TICK_RATE as f32);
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
         Render GPU  : {:>4} camiones activos en 1 StorageBuffer (48 KB)
         AoI 3-Anill : R1={} (20Hz) | R2={} (10Hz) | R3={} (~{:.1}Hz c/u) | {:.1} KB/s
         Red         : ida y vuelta ~{:.0} ms | cola de inputs {:.1} | rollbacks {}
         Correccion  : saltos de reloj {} | desordenados {} | recolocados {}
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
        far_hz,
        net.kbps,
        state.rtt_ticks_ema * TICK_DT * 1000.0,
        state.input_depth_ema,
        state.rollback_count,
        state.clock_jumps,
        state.stale_snapshots,
        state.remote_snaps,
        cam_name,
        fleet,
        state.ring1_radius,
    );
}

/// El reloj de cada frame se toma al empezarlo. Por defecto Bevy usa el instante en que terminó de
/// dibujar el frame anterior, así que cada `delta` arrastraba la variación del trabajo de dos frames
/// aunque el navegador muestre los frames a intervalos regulares: todo lo que se mueve con `delta`
/// (camiones, cámara) temblaba unos píxeles.
fn frame_clock_system(mut strategy: ResMut<TimeUpdateStrategy>) {
    *strategy = TimeUpdateStrategy::ManualInstant(bevy::utils::Instant::now());
}

/// La conexión se abre en Startup y no en main(): bevy_winit solo ejecuta el primer `update()`
/// cuando el renderer está listo, así que un navegador sin WebGPU (que entra en pánico al crear la
/// superficie) no llega a conectarse ni deja un camión parado en el servidor.
fn connect_network_system(mut commands: Commands) {
    commands.insert_resource(NetClient::connect_auto());
}

fn main() {
    let mut app = App::new();
    app.insert_resource(ClearColor(Color::srgb(0.62, 0.77, 0.91)))
        .insert_resource(Time::<Fixed>::from_hz(TICK_RATE as f64))
        .insert_resource(ClientTrack(TrackData::build()))
        .insert_resource(NetGameState::new())
        // Mismo ritmo con y sin foco: sin foco Bevy pasaba a actualizar con un temporizador de 1/60 s,
        // que se desfasa del refresco de la pantalla y se saltaba frames (tirones de 3 a 8 por segundo
        // mirando la carrera con otra ventana activa). Las pestañas ocultas ya las pausa el navegador.
        .insert_resource(WinitSettings {
            focused_mode: UpdateMode::Continuous,
            unfocused_mode: UpdateMode::Continuous,
        })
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
        .add_plugins(FleetRenderPlugin)
        .add_plugins(FrameTimeDiagnosticsPlugin::default())
        .add_systems(First, frame_clock_system.before(TimeSystem))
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
        );
    #[cfg(all(feature = "telemetry", target_arch = "wasm32"))]
    app.insert_resource(telemetry::Telemetry::new())
        .add_systems(Update, telemetry::telemetry_system.after(update_camera_system));
    app.run();
}
