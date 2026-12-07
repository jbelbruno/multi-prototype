# ==============================================================================
# Base común. Cliente y servidor se compilan en etapas separadas que BuildKit
# ejecuta en paralelo (el plan trial de Railway corta los builds a los 10 min).
# Versiones de crates fijadas por Cargo.lock (--locked): el mismo build que en local.
# ==============================================================================
FROM rust:bookworm AS base
WORKDIR /app

# ------------------------------------------------------------------------------
# Cliente Bevy 3D WASM + WebGPU -> /app/client/dist
# ------------------------------------------------------------------------------
FROM base AS client
RUN rustup target add wasm32-unknown-unknown
# trunk con versión fija. El binario avisa de que pide glibc 2.39 (bookworm trae 2.36), pero funciona.
ARG TRUNK_VERSION=v0.22.2
RUN curl -fsSL https://github.com/trunk-rs/trunk/releases/download/${TRUNK_VERSION}/trunk-x86_64-unknown-linux-gnu.tar.gz \
    | tar -xzf - -C /usr/local/bin
COPY . .
WORKDIR /app/client
RUN trunk build --release --locked

# ------------------------------------------------------------------------------
# Servidor headless sin WebTransport: Railway no admite UDP entrante y el cliente
# usa wss://<dominio>/ws. Sin LTO y con 16 codegen-units compila unas 3 veces más
# rápido; la simulación va sobrada (≈3 ms de los 50 ms de cada tick).
# ------------------------------------------------------------------------------
FROM base AS server
COPY . .
ENV CARGO_PROFILE_RELEASE_LTO=false \
    CARGO_PROFILE_RELEASE_CODEGEN_UNITS=16
RUN cargo build --release --locked -p server --no-default-features

# ==============================================================================
# Imagen de ejecución: sirve la web y /ws en un único puerto $PORT
# ==============================================================================
FROM debian:bookworm-slim

RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app
COPY --from=server /app/target/release/server /app/server
COPY --from=client /app/client/dist /app/client/dist

# Si al binario le falta una librería dinámica, que falle el build y no el arranque.
RUN if ldd /app/server | grep -q "not found"; then ldd /app/server; exit 1; fi

# Railway inyecta su propio PORT en ejecución; 8081 es el valor por defecto fuera de Railway.
ENV PORT=8081
ENV STATIC_DIR=/app/client/dist
EXPOSE 8081

CMD ["/app/server"]
