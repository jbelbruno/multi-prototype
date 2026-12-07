use crate::constants::{GRID_MAX_X, GRID_MAX_Z, GRID_MIN_X, GRID_MIN_Z, HASH_CELL_SIZE};

/// Spatial Hash Grid en lectura concurrente (`&self` es `Sync`), permitiendo que
/// `ComputeTaskPool` consulte los anillos Near y Mid en paralelo para cientos de humanos.
pub struct SpatialHashGrid {
    cols: usize,
    rows: usize,
    inv_cell: f32,
    cells: Vec<Vec<u16>>,
}

impl SpatialHashGrid {
    pub fn new() -> Self {
        let cols = ((GRID_MAX_X - GRID_MIN_X) / HASH_CELL_SIZE).ceil() as usize;
        let rows = ((GRID_MAX_Z - GRID_MIN_Z) / HASH_CELL_SIZE).ceil() as usize;
        let mut cells = Vec::with_capacity(cols * rows);
        for _ in 0..(cols * rows) {
            cells.push(Vec::with_capacity(32));
        }
        Self {
            cols,
            rows,
            inv_cell: 1.0 / HASH_CELL_SIZE,
            cells,
        }
    }

    pub fn clear(&mut self) {
        for bucket in &mut self.cells {
            bucket.clear();
        }
    }

    #[inline]
    fn cell_x(&self, x: f32) -> usize {
        let cx = ((x - GRID_MIN_X) * self.inv_cell).floor() as isize;
        cx.clamp(0, (self.cols - 1) as isize) as usize
    }

    #[inline]
    fn cell_z(&self, z: f32) -> usize {
        let cz = ((z - GRID_MIN_Z) * self.inv_cell).floor() as isize;
        cz.clamp(0, (self.rows - 1) as isize) as usize
    }

    pub fn insert(&mut self, id: u16, x: f32, z: f32) {
        let cx = self.cell_x(x);
        let cz = self.cell_z(z);
        self.cells[cz * self.cols + cx].push(id);
    }

    /// Llama a `f` con cada id de las celdas que tocan el cuadrado de lado `2 * r` centrado en
    /// (x, z); la distancia exacta la comprueba quien llama, con sus propias posiciones.
    pub fn for_each_near(&self, x: f32, z: f32, r: f32, mut f: impl FnMut(u16)) {
        let min_cx = self.cell_x(x - r);
        let max_cx = self.cell_x(x + r);
        let min_cz = self.cell_z(z - r);
        let max_cz = self.cell_z(z + r);
        for cz in min_cz..=max_cz {
            let row_off = cz * self.cols;
            for cx in min_cx..=max_cx {
                for &id in &self.cells[row_off + cx] {
                    f(id);
                }
            }
        }
    }

    /// Clasifica en una sola pasada espacial:
    /// - `near_out`: los camiones más cercanos dentro de `r1` (20 Hz), hasta `max_near` contando a
    ///   `self_id`, que va siempre en el índice 0.
    /// - `mid_out`: de lo que queda dentro de `r2` (incluido lo que no cupo en `near_out`), los
    ///   `max_mid` más cercanos cuyo `(id ^ server_tick) & 1 == 0` (10 Hz rotativo).
    ///
    /// Antes se llenaban con los primeros que aparecían al recorrer las celdas, así que con mucha
    /// densidad se descartaban camiones pegados al jugador. Lo que no entra aquí lo cubre el anillo
    /// lejano del servidor, que rota sobre todo lo no enviado en el tick.
    #[allow(clippy::too_many_arguments)]
    pub fn query_rings_1_and_2(
        &self,
        x: f32,
        z: f32,
        r1: f32,
        r2: f32,
        server_tick: u32,
        pos_x: &[f32],
        pos_z: &[f32],
        self_id: u16,
        max_near: usize,
        max_mid: usize,
        near_out: &mut Vec<u16>,
        mid_out: &mut Vec<u16>,
    ) {
        near_out.clear();
        mid_out.clear();
        if self_id > 0 {
            near_out.push(self_id);
        }

        let min_cx = self.cell_x(x - r2);
        let max_cx = self.cell_x(x + r2);
        let min_cz = self.cell_z(z - r2);
        let max_cz = self.cell_z(z + r2);
        let r1_sq = r1 * r1;
        let r2_sq = r2 * r2;
        let parity = (server_tick & 1) as u16;

        // Candidatos (distancia², id) dentro de r1 y dentro de (r1, r2].
        let mut near_cand: Vec<(f32, u16)> = Vec::with_capacity(max_near * 2);
        let mut mid_cand: Vec<(f32, u16)> = Vec::with_capacity(max_mid * 4);

        for cz in min_cz..=max_cz {
            let row_off = cz * self.cols;
            for cx in min_cx..=max_cx {
                for &id in &self.cells[row_off + cx] {
                    if id == self_id {
                        continue;
                    }
                    let idx = id as usize;
                    let dx = pos_x[idx] - x;
                    let dz = pos_z[idx] - z;
                    let d_sq = dx * dx + dz * dz;

                    if d_sq <= r1_sq {
                        near_cand.push((d_sq, id));
                    } else if d_sq <= r2_sq {
                        mid_cand.push((d_sq, id));
                    }
                }
            }
        }

        // Anillo 1: los más cercanos. Lo que no cabe compite por el anillo 2.
        let near_slots = max_near.saturating_sub(near_out.len());
        if near_cand.len() > near_slots {
            if near_slots > 0 {
                near_cand.select_nth_unstable_by(near_slots - 1, |a, b| a.0.total_cmp(&b.0));
            }
            mid_cand.extend_from_slice(&near_cand[near_slots..]);
            near_cand.truncate(near_slots);
        }
        near_out.extend(near_cand.iter().map(|&(_, id)| id));

        // Anillo 2: en cada tick, la mitad par o impar de los ids, y de ella los más cercanos.
        mid_cand.retain(|&(_, id)| ((id ^ parity) & 1) == 0);
        if mid_cand.len() > max_mid {
            if max_mid > 0 {
                mid_cand.select_nth_unstable_by(max_mid - 1, |a, b| a.0.total_cmp(&b.0));
            }
            mid_cand.truncate(max_mid);
        }
        mid_out.extend(mid_cand.iter().map(|&(_, id)| id));
    }
}
