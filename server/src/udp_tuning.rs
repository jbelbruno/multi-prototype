//! Notas de afinación de kernel UDP (GSO / USO / `io_uring`) para despliegues de 1.000+ clientes.
//!
//! En despliegues reales sobre Linux bare-metal (Rivet / Hathora / VPS dedicado):
//! 1. `wtransport` opera sobre `quinn` + `quinn-udp`, que habilita automáticamente
//!    `sendmsg` con GSO (Generic Segmentation Offload) y `recvmmsg` con GRO cuando el kernel
//!    Linux (>= 5.10) y la NIC lo soportan, o `WSASendMsg` (USO) en Windows Server / Win 11.
//! 2. Antes de levantar el servidor en Linux con > 800 humanos reales, conviene ampliar los
//!    buffers UDP del kernel para evitar pérdidas por ráfaga en el tick de 20 Hz:
//!    ```bash
//!    sudo sysctl -w net.core.rmem_max=8388608
//!    sudo sysctl -w net.core.wmem_max=8388608
//!    ```
