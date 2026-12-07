Write-Host "Compilando Cliente Bevy 0.20 (WASM SIMD128 + WebGPU StorageBuffer + WESL) en http://127.0.0.1:8080 ..." -ForegroundColor Yellow
Set-Location client
trunk serve --release
