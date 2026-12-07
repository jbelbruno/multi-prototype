#!/usr/bin/env bash
set -euo pipefail

echo "📦 Compilando cliente WASM (Trunk) hacia client/dist..."
(cd client && trunk build --release)

echo "🚀 Iniciando servidor unificado Bevy 0.20 + Avian 0.8 en puerto 8081 (Web + /ws)..."
STATIC_DIR="client/dist" PORT=8081 cargo run --release -p server
