use std::f32::consts::TAU;

use crate::constants::*;
use crate::physics::CarInput;

#[inline]
pub fn quantize_cm(val: f32) -> i16 {
    (val * POS_SCALE).round().clamp(-32768.0, 32767.0) as i16
}

#[inline]
pub fn dequantize_cm(raw: i16) -> f32 {
    (raw as f32) / POS_SCALE
}

#[inline]
pub fn quantize_yaw_u16(rad: f32) -> u16 {
    let norm = rad.rem_euclid(TAU) / TAU;
    (norm * 65535.0).round() as u16
}

#[inline]
pub fn dequantize_yaw_u16(raw: u16) -> f32 {
    (raw as f32 / 65535.0) * TAU
}

#[inline]
pub fn quantize_yaw_u8(rad: f32) -> u8 {
    let norm = rad.rem_euclid(TAU) / TAU;
    (norm * 255.0).round() as u8
}

#[inline]
pub fn dequantize_yaw_u8(raw: u8) -> f32 {
    (raw as f32 / 255.0) * TAU
}

#[inline]
pub fn quantize_speed_i8(spd_mps: f32) -> i8 {
    ((spd_mps / MAX_BOOST_SPEED).clamp(-1.0, 1.0) * 127.0).round() as i8
}

#[inline]
pub fn dequantize_speed_i8(raw: i8) -> f32 {
    (raw as f32 / 127.0) * MAX_BOOST_SPEED
}

/// Empaqueta coordenadas (X, Z) en 24 bits (12 bits X + 12 bits Z -> ~3.5 cm de precisión).
#[inline]
pub fn pack_xz_24bit(x: f32, z: f32) -> [u8; 3] {
    let nx = ((x - GRID_MIN_X) / (GRID_MAX_X - GRID_MIN_X)).clamp(0.0, 1.0);
    let nz = ((z - GRID_MIN_Z) / (GRID_MAX_Z - GRID_MIN_Z)).clamp(0.0, 1.0);
    let qx = (nx * 4095.0).round() as u16 & 0x0fff;
    let qz = (nz * 4095.0).round() as u16 & 0x0fff;
    [
        (qx & 0xff) as u8,
        (((qx >> 8) & 0x0f) | ((qz & 0x0f) << 4)) as u8,
        ((qz >> 4) & 0xff) as u8,
    ]
}

#[inline]
pub fn unpack_xz_24bit(b: [u8; 3]) -> (f32, f32) {
    let qx = (b[0] as u16) | (((b[1] & 0x0f) as u16) << 8);
    let qz = (((b[1] >> 4) & 0x0f) as u16) | ((b[2] as u16) << 4);
    let x = GRID_MIN_X + (qx as f32 / 4095.0) * (GRID_MAX_X - GRID_MIN_X);
    let z = GRID_MIN_Z + (qz as f32 / 4095.0) * (GRID_MAX_Z - GRID_MIN_Z);
    (x, z)
}

#[derive(Clone, Copy, Debug)]
pub struct WelcomeMsg {
    pub my_id: u16,
    pub ring1_radius: u16,
    pub tick_rate: u16,
}

pub fn encode_welcome(msg: WelcomeMsg) -> [u8; 7] {
    let mut b = [0u8; 7];
    b[0] = MSG_WELCOME;
    b[1..3].copy_from_slice(&msg.my_id.to_le_bytes());
    b[3..5].copy_from_slice(&msg.ring1_radius.to_le_bytes());
    b[5..7].copy_from_slice(&msg.tick_rate.to_le_bytes());
    b
}

pub fn decode_welcome(bytes: &[u8]) -> Option<WelcomeMsg> {
    if bytes.len() < 7 || bytes[0] != MSG_WELCOME {
        return None;
    }
    Some(WelcomeMsg {
        my_id: u16::from_le_bytes([bytes[1], bytes[2]]),
        ring1_radius: u16::from_le_bytes([bytes[3], bytes[4]]),
        tick_rate: u16::from_le_bytes([bytes[5], bytes[6]]),
    })
}

/// Empaqueta hasta `INPUT_REDUNDANCY` (4) ticks consecutivos de input en un datagrama (18 B máx).
/// `frames[0]` corresponde a `latest_tick`, `frames[1]` a `latest_tick - 1`, etc.
pub fn encode_redundant_inputs(latest_tick: u32, frames: &[CarInput]) -> Vec<u8> {
    let count = frames.len().min(INPUT_REDUNDANCY);
    let mut out = Vec::with_capacity(6 + count * 3);
    out.push(MSG_INPUT);
    out.extend_from_slice(&latest_tick.to_le_bytes());
    out.push(count as u8);
    for inp in frames.iter().take(count) {
        out.push((inp.throttle.clamp(-1.0, 1.0) * 100.0).round() as i8 as u8);
        out.push((inp.steer.clamp(-1.0, 1.0) * 100.0).round() as i8 as u8);
        let mut btns = 0u8;
        if inp.boost {
            btns |= BTN_BOOST;
        }
        if inp.reset {
            btns |= BTN_RESET;
        }
        out.push(btns);
    }
    out
}

pub fn decode_redundant_inputs(bytes: &[u8]) -> Option<(u32, Vec<(u32, CarInput)>)> {
    if bytes.len() < 6 || bytes[0] != MSG_INPUT {
        return None;
    }
    let latest_tick = u32::from_le_bytes([bytes[1], bytes[2], bytes[3], bytes[4]]);
    let count = (bytes[5] as usize).min(INPUT_REDUNDANCY);
    if bytes.len() < 6 + count * 3 {
        return None;
    }
    let mut list = Vec::with_capacity(count);
    for i in 0..count {
        let off = 6 + i * 3;
        let tick = latest_tick.wrapping_sub(i as u32);
        // Un cliente legítimo nunca pasa de ±100 (ver el encode); sin recortar, ±127 daría un 27 %
        // más de velocidad y de giro a quien manipule los paquetes.
        let throttle = ((bytes[off] as i8 as f32) / 100.0).clamp(-1.0, 1.0);
        let steer = ((bytes[off + 1] as i8 as f32) / 100.0).clamp(-1.0, 1.0);
        let btns = bytes[off + 2];
        list.push((
            tick,
            CarInput {
                throttle,
                steer,
                boost: (btns & BTN_BOOST) != 0,
                reset: (btns & BTN_RESET) != 0,
            },
        ));
    }
    Some((latest_tick, list))
}

pub fn encode_config(target_racers: u16, ring1_radius: u16) -> [u8; 5] {
    let mut b = [0u8; 5];
    b[0] = MSG_CONFIG;
    b[1..3].copy_from_slice(&target_racers.to_le_bytes());
    b[3..5].copy_from_slice(&ring1_radius.to_le_bytes());
    b
}

pub fn decode_config(bytes: &[u8]) -> Option<(u16, u16)> {
    if bytes.len() < 5 || bytes[0] != MSG_CONFIG {
        return None;
    }
    Some((
        u16::from_le_bytes([bytes[1], bytes[2]]),
        u16::from_le_bytes([bytes[3], bytes[4]]),
    ))
}

#[derive(Clone, Copy, Debug)]
pub struct SnapshotHeader {
    pub server_tick: u32,
    pub ack_client_tick: u32,
    pub total_racers: u16,
    pub tick_duration_us: u16,
    pub my_rank: u16,
    pub my_lap: u8,
    pub my_speed_mps: f32,
    pub near_count: u8,
    pub mid_count: u8,
    pub far_count: u8,
}

#[derive(Clone, Copy, Debug)]
pub struct NearEntity {
    pub id: u16,
    pub x: f32,
    pub z: f32,
    pub yaw: f32,
    pub speed_mps: f32,
    pub flags: u8,
    pub steer: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct MidEntity {
    pub id: u16,
    pub x: f32,
    pub z: f32,
    pub yaw: f32,
    pub speed_mps: f32,
    pub flags: u8,
}

#[derive(Clone, Copy, Debug)]
pub struct FarEntity {
    pub id: u16,
    pub x: f32,
    pub z: f32,
    pub yaw: f32,
    pub speed_mps: f32,
    pub flags: u8,
}

pub fn write_snapshot_header(buf: &mut [u8], h: SnapshotHeader) {
    buf[0] = MSG_SNAPSHOT;
    buf[1..5].copy_from_slice(&h.server_tick.to_le_bytes());
    buf[5..9].copy_from_slice(&h.ack_client_tick.to_le_bytes());
    buf[9..11].copy_from_slice(&h.total_racers.to_le_bytes());
    buf[11..13].copy_from_slice(&h.tick_duration_us.to_le_bytes());
    buf[13..15].copy_from_slice(&h.my_rank.to_le_bytes());
    buf[15] = h.my_lap;
    buf[16..18].copy_from_slice(&quantize_cm(h.my_speed_mps).to_le_bytes());
    buf[18] = h.near_count;
    buf[19] = h.mid_count;
    buf[20] = h.far_count;
    buf[21] = 0; // reservado / alineación futura
    buf[22] = 0;
}

pub fn read_snapshot_header(buf: &[u8]) -> Option<SnapshotHeader> {
    if buf.len() < SNAPSHOT_HEADER_BYTES || buf[0] != MSG_SNAPSHOT {
        return None;
    }
    Some(SnapshotHeader {
        server_tick: u32::from_le_bytes([buf[1], buf[2], buf[3], buf[4]]),
        ack_client_tick: u32::from_le_bytes([buf[5], buf[6], buf[7], buf[8]]),
        total_racers: u16::from_le_bytes([buf[9], buf[10]]),
        tick_duration_us: u16::from_le_bytes([buf[11], buf[12]]),
        my_rank: u16::from_le_bytes([buf[13], buf[14]]),
        my_lap: buf[15],
        my_speed_mps: dequantize_cm(i16::from_le_bytes([buf[16], buf[17]])),
        near_count: buf[18],
        mid_count: buf[19],
        far_count: buf[20],
    })
}

pub fn write_near_record(buf: &mut [u8], offset: usize, e: NearEntity) -> usize {
    buf[offset..offset + 2].copy_from_slice(&e.id.to_le_bytes());
    buf[offset + 2..offset + 4].copy_from_slice(&quantize_cm(e.x).to_le_bytes());
    buf[offset + 4..offset + 6].copy_from_slice(&quantize_cm(e.z).to_le_bytes());
    buf[offset + 6..offset + 8].copy_from_slice(&quantize_yaw_u16(e.yaw).to_le_bytes());
    buf[offset + 8..offset + 10].copy_from_slice(&quantize_cm(e.speed_mps).to_le_bytes());
    buf[offset + 10] = e.flags;
    buf[offset + 11] = (e.steer.clamp(-1.0, 1.0) * 100.0).round() as i8 as u8;
    offset + NEAR_RECORD_BYTES
}

pub fn read_near_record(buf: &[u8], offset: usize) -> Option<(NearEntity, usize)> {
    if buf.len() < offset + NEAR_RECORD_BYTES {
        return None;
    }
    Some((
        NearEntity {
            id: u16::from_le_bytes([buf[offset], buf[offset + 1]]),
            x: dequantize_cm(i16::from_le_bytes([buf[offset + 2], buf[offset + 3]])),
            z: dequantize_cm(i16::from_le_bytes([buf[offset + 4], buf[offset + 5]])),
            yaw: dequantize_yaw_u16(u16::from_le_bytes([buf[offset + 6], buf[offset + 7]])),
            speed_mps: dequantize_cm(i16::from_le_bytes([buf[offset + 8], buf[offset + 9]])),
            flags: buf[offset + 10],
            steer: (buf[offset + 11] as i8 as f32) / 100.0,
        },
        offset + NEAR_RECORD_BYTES,
    ))
}

pub fn write_mid_record(buf: &mut [u8], offset: usize, e: MidEntity) -> usize {
    buf[offset..offset + 2].copy_from_slice(&e.id.to_le_bytes());
    buf[offset + 2..offset + 4].copy_from_slice(&quantize_cm(e.x).to_le_bytes());
    buf[offset + 4..offset + 6].copy_from_slice(&quantize_cm(e.z).to_le_bytes());
    buf[offset + 6] = quantize_yaw_u8(e.yaw);
    // Combinamos velocidad cuantizada en 4 bits superiores? Mejor: usamos 8 bytes limpios:
    // sustituimos yaw u8 + flags u8 y derivamos speed en `buf[offset + 7]`?
    // ¡Aún mejor! Empaquetamos `id (11 bits) | flags_compact (5 bits)` en `u16` (2B),
    // dejando X(2B) + Z(2B) + yaw(1B) + speed_i8(1B) = 8 bytes exactos con velocidad incluida!
    let is_bot = (e.flags & FLAG_IS_BOT) != 0;
    let is_boost = (e.flags & FLAG_IS_BOOSTING) != 0;
    let color = (e.flags >> COLOR_SHIFT) & COLOR_MASK;
    let id_meta: u16 = (e.id & 0x07ff)
        | (if is_bot { 1 << 11 } else { 0 })
        | (if is_boost { 1 << 12 } else { 0 })
        | ((color as u16) << 13);
    buf[offset..offset + 2].copy_from_slice(&id_meta.to_le_bytes());
    buf[offset + 7] = quantize_speed_i8(e.speed_mps) as u8;
    offset + MID_RECORD_BYTES
}

pub fn read_mid_record(buf: &[u8], offset: usize) -> Option<(MidEntity, usize)> {
    if buf.len() < offset + MID_RECORD_BYTES {
        return None;
    }
    let id_meta = u16::from_le_bytes([buf[offset], buf[offset + 1]]);
    let id = id_meta & 0x07ff;
    let is_bot = (id_meta & (1 << 11)) != 0;
    let is_boost = (id_meta & (1 << 12)) != 0;
    let color = ((id_meta >> 13) & 0x07) as u8;
    let flags = (if is_bot { FLAG_IS_BOT } else { 0 })
        | (if is_boost { FLAG_IS_BOOSTING } else { 0 })
        | (color << COLOR_SHIFT);

    Some((
        MidEntity {
            id,
            x: dequantize_cm(i16::from_le_bytes([buf[offset + 2], buf[offset + 3]])),
            z: dequantize_cm(i16::from_le_bytes([buf[offset + 4], buf[offset + 5]])),
            yaw: dequantize_yaw_u8(buf[offset + 6]),
            speed_mps: dequantize_speed_i8(buf[offset + 7] as i8),
            flags,
        },
        offset + MID_RECORD_BYTES,
    ))
}

pub fn write_far_record(buf: &mut [u8], offset: usize, e: FarEntity) -> usize {
    let is_bot = (e.flags & FLAG_IS_BOT) != 0;
    let is_boost = (e.flags & FLAG_IS_BOOSTING) != 0;
    let color = (e.flags >> COLOR_SHIFT) & COLOR_MASK;
    let id_meta: u16 = (e.id & 0x07ff)
        | (if is_bot { 1 << 11 } else { 0 })
        | (if is_boost { 1 << 12 } else { 0 })
        | ((color as u16) << 13);

    buf[offset..offset + 2].copy_from_slice(&id_meta.to_le_bytes());
    let xz = pack_xz_24bit(e.x, e.z);
    buf[offset + 2..offset + 5].copy_from_slice(&xz);
    buf[offset + 5] = quantize_yaw_u8(e.yaw);
    buf[offset + 6] = quantize_speed_i8(e.speed_mps) as u8;
    offset + FAR_RECORD_BYTES
}

pub fn read_far_record(buf: &[u8], offset: usize) -> Option<(FarEntity, usize)> {
    if buf.len() < offset + FAR_RECORD_BYTES {
        return None;
    }
    let id_meta = u16::from_le_bytes([buf[offset], buf[offset + 1]]);
    let id = id_meta & 0x07ff;
    let is_bot = (id_meta & (1 << 11)) != 0;
    let is_boost = (id_meta & (1 << 12)) != 0;
    let color = ((id_meta >> 13) & 0x07) as u8;
    let flags = (if is_bot { FLAG_IS_BOT } else { 0 })
        | (if is_boost { FLAG_IS_BOOSTING } else { 0 })
        | (color << COLOR_SHIFT);

    let (x, z) = unpack_xz_24bit([buf[offset + 2], buf[offset + 3], buf[offset + 4]]);
    Some((
        FarEntity {
            id,
            x,
            z,
            yaw: dequantize_yaw_u8(buf[offset + 5]),
            speed_mps: dequantize_speed_i8(buf[offset + 6] as i8),
            flags,
        },
        offset + FAR_RECORD_BYTES,
    ))
}
