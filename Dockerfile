FROM rust:bookworm AS builder

WORKDIR /src

RUN apt-get update && apt-get install -y --no-install-recommends \
    unzip \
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

# Descomprime bevy-racing-1500-v4.zip hacia /app durante el build
RUN mkdir -p /app && \
    if [ -f bevy-racing-1500-v4.zip ]; then \
      unzip -q bevy-racing-1500-v4.zip && cp -a bevy-racing-1500-v4/. /app/; \
    else \
      cp -a . /app/; \
    fi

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
COPY --from=builder /app/client/dist /app/client/dist

ENV PORT=8081
ENV STATIC_DIR=/app/client/dist
EXPOSE 8081

CMD ["/app/server"]
