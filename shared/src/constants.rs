pub const WT_PORT: u16 = 4433;   // UDP: WebTransport (HTTP/3 sobre QUIC: streams fiables + datagramas)
pub const WS_PORT: u16 = 8081;   // TCP: Fallback automático WebSocket binario
pub const CERT_PORT: u16 = 8082; // HTTP CORS: sirve el SHA-256 del cert autofirmado local

pub const TICK_RATE: u16 = 20;
pub const TICK_DT: f32 = 1.0 / (TICK_RATE as f32);

pub const DEFAULT_TOTAL_RACERS: u16 = 800;
pub const MAX_RENDER_TRUCKS: usize = 1536; // Capacidad del StorageBuffer GPU (1536 * 16B = 24 KB)
pub const MAX_ENTITIES: usize = 1536;      // IDs válidos: 1..1535 (caben holgadamente en 11 bits)

// Anillos del Area of Interest Multicapa (LOD de Red)
pub const DEFAULT_RING1_RADIUS: f32 = 45.0;  // Anillo 1 (20 Hz, 12 B): colisión inmediata y predicción
pub const DEFAULT_RING2_RADIUS: f32 = 130.0; // Anillo 2 (10 Hz,  8 B): referencia visual táctica
// Anillo 3 (> 130 m, 2–4 Hz rotativo, 7 B): horizonte completo del circuito

// Presupuesto máximo por datagrama QUIC (< 1200 B MTU mínimo de QUIC para evitar fragmentación IP)
pub const MAX_DATAGRAM_BYTES: usize = 1180;
pub const MAX_RING1_COUNT: usize = 40;
pub const MAX_RING2_COUNT: usize = 48;

// Redundancia de inputs del cliente para absorber pérdida de datagramas UDP
pub const INPUT_REDUNDANCY: usize = 4;

// Límites del Spatial Hash Grid y cuantización de 24 bits (Anillo 3)
pub const GRID_MIN_X: f32 = -190.0;
pub const GRID_MAX_X: f32 = 70.0;
pub const GRID_MIN_Z: f32 = -160.0;
pub const GRID_MAX_Z: f32 = 160.0;
pub const HASH_CELL_SIZE: f32 = 16.0;

// Geometría del circuito modular (30 celdas estilo Kenney Starter Kit Racing)
pub const TRACK_CELL_SIZE: f32 = 22.0;
pub const TRACK_HALF_CELL: f32 = TRACK_CELL_SIZE * 0.5;
pub const ROAD_HALF_WIDTH: f32 = 9.2;
pub const WALL_HALF_WIDTH: f32 = 9.75;

// Física del camión
pub const CAR_RADIUS: f32 = 0.85;
pub const MAX_SPEED: f32 = 24.0;
pub const MAX_BOOST_SPEED: f32 = 34.0;
pub const MAX_REVERSE_SPEED: f32 = -9.0;

// Cuantización binaria (1 cm)
pub const POS_SCALE: f32 = 100.0;

// Opcodes de red
// Streams fiables: MSG_WELCOME, MSG_CONFIG
// Datagramas no fiables: MSG_SNAPSHOT, MSG_INPUT
pub const MSG_WELCOME: u8 = 0x01;
pub const MSG_SNAPSHOT: u8 = 0x02;
pub const MSG_INPUT: u8 = 0x10;
pub const MSG_CONFIG: u8 = 0x11;

// Bitmask de botones
pub const BTN_BOOST: u8 = 1 << 0;
pub const BTN_RESET: u8 = 1 << 1;

// Bitmask de flags por entidad
pub const FLAG_IS_BOT: u8 = 1 << 0;
pub const FLAG_IS_BOOSTING: u8 = 1 << 1;
pub const FLAG_IS_DRIFTING: u8 = 1 << 2;
pub const COLOR_SHIFT: u8 = 3;
pub const COLOR_MASK: u8 = 0x07; // 3 bits -> 0..7 colores de escudería

// Tamaños exactos del protocolo multicapa
pub const SNAPSHOT_HEADER_BYTES: usize = 23;
pub const NEAR_RECORD_BYTES: usize = 12;
pub const MID_RECORD_BYTES: usize = 8;
pub const FAR_RECORD_BYTES: usize = 7;
