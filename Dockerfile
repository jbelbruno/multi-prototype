FROM rust:bookworm AS builder

WORKDIR /src

RUN apt-get update && apt-get install -y --no-install-recommends \
    unzip \
    python3 \
    pkg-config \
    libasound2-dev \
    libudev-dev \
    libx11-dev \
    libxcursor-dev \
    libxi-dev \
    libxrandr-dev \
    libwayland-dev \
    libxkbcommon-dev \
    curl \
    ca-certificates \
    && rm -rf /var/lib/apt/lists/*

RUN rustup target add wasm32-unknown-unknown

RUN curl -fsSL https://github.com/trunk-rs/trunk/releases/latest/download/trunk-x86_64-unknown-linux-gnu.tar.gz \
    | tar -xzf - -C /usr/local/bin

COPY . .

RUN mkdir -p /app && \
    if [ -f bevy-racing-1500-v6.zip ]; then \
      unzip -q bevy-racing-1500-v6.zip && cp -a bevy-racing-1500-v6/. /app/; \
    elif [ -f bevy-racing-1500-v5.zip ]; then \
      unzip -q bevy-racing-1500-v5.zip && cp -a bevy-racing-1500-v5/. /app/; \
    elif [ -f bevy-racing-1500-v4.zip ]; then \
      unzip -q bevy-racing-1500-v4.zip && cp -a bevy-racing-1500-v4/. /app/; \
    else \
      cp -a . /app/; \
    fi

# Parchea Cargo.toml, uuid (js), getrandom 0.2/0.3 (wasm_js) y Bevy 0.15 en client
RUN python3 -c 'import pathlib; \
pathlib.Path("/app/.cargo/config.toml").write_text("""[target.wasm32-unknown-unknown]\nrustflags = [\n    "-C", "target-feature=+simd128",\n    "--cfg", "getrandom_backend=\\"wasm_js\\"",\n]\n"""); \
pathlib.Path("/app/Cargo.toml").write_text("""[workspace]\nresolver = "2"\nmembers = ["shared", "server", "client"]\n\n[workspace.dependencies]\nbytes = "1"\ntokio = { version = "1", features = ["rt-multi-thread", "net", "sync", "time", "io-util", "macros"] }\ntokio-tungstenite = "0.26"\nfutures-util = "0.3"\nwtransport = { version = "0.5", features = ["self-signed"] }\n\n[profile.release]\nopt-level = 3\nlto = "thin"\ncodegen-units = 1\n"""); \
pathlib.Path("/app/server/Cargo.toml").write_text("""[package]\nname = "server"\nversion = "0.6.0"\nedition = "2021"\n\n[features]\ndefault = ["webtransport"]\nwebtransport = ["dep:wtransport"]\n\n[dependencies]\nshared = { path = "../shared" }\nbevy = "0.20"\navian3d = "0.8"\nbytes = { workspace = true }\ntokio = { workspace = true }\ntokio-tungstenite = { workspace = true }\nfutures-util = { workspace = true }\nwtransport = { workspace = true, optional = true }\n"""); \
pathlib.Path("/app/client/Cargo.toml").write_text("""[package]\nname = "client"\nversion = "0.6.0"\nedition = "2021"\n\n[dependencies]\nshared = { path = "../shared" }\nbevy = "0.15"\n\n[target.\x27cfg(target_arch = "wasm32")\x27.dependencies]\nbevy = { version = "0.15", features = ["webgpu", "webgl2"] }\nwasm-bindgen = "0.2"\njs-sys = "0.3"\nuuid = { version = "1", features = ["js"] }\ngetrandom_02 = { package = "getrandom", version = "0.2", features = ["js"] }\ngetrandom_03 = { package = "getrandom", version = "0.3", features = ["wasm_js"] }\n\n[target.\x27cfg(not(target_arch = "wasm32"))\x27.dependencies]\ntungstenite = "0.26"\n"""); \
fr = pathlib.Path("/app/client/src/fleet_render.rs"); \
fr.write_text(fr.read_text().replace("use bevy::camera::visibility::NoFrustumCulling;\nuse bevy::mesh::{Indices, PrimitiveTopology};\nuse bevy::prelude::*;\nuse bevy::reflect::TypePath;\nuse bevy::render::render_resource::AsBindGroup;\nuse bevy::render::storage::ShaderStorageBuffer;\nuse bevy::shader::ShaderRef;", "use bevy::asset::RenderAssetUsages;\nuse bevy::prelude::*;\nuse bevy::reflect::TypePath;\nuse bevy::render::mesh::{Indices, PrimitiveTopology};\nuse bevy::render::render_resource::{AsBindGroup, ShaderRef};\nuse bevy::render::storage::ShaderStorageBuffer;\nuse bevy::render::view::NoFrustumCulling;").replace("#[storage(0, read)]", "#[storage(0, read_only)]")); \
tm = pathlib.Path("/app/client/src/track_mesh.rs"); \
tm.write_text(tm.read_text().replace("use bevy::mesh::{Indices, PrimitiveTopology};\nuse bevy::prelude::*;", "use bevy::asset::RenderAssetUsages;\nuse bevy::prelude::*;\nuse bevy::render::mesh::{Indices, PrimitiveTopology};")); \
wg = pathlib.Path("/app/client/assets/shaders/truck_fleet.wgsl"); \
wg.write_text(wg.read_text().replace("@group(#{MATERIAL_BIND_GROUP}) @binding(0)", "@group(2) @binding(0)"))'

WORKDIR /app/client
RUN trunk build --release

WORKDIR /app
RUN cargo build --release -p server

FROM debian:bookworm-slim

RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    libasound2 \
    libudev1 \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app
COPY --from=builder /app/target/release/server /app/server
COPY --from=builder /app
/client/dist /app/client/dist

ENV PORT=8081
ENV STATIC_DIR=/app/client/dist
EXPOSE 8081

CMD ["/app/server"]