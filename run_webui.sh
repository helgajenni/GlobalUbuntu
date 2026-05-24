#!/bin/bash
# ============================================================
#  run_webui.sh — Jalankan Web UI saja
#  Penggunaan: bash run_webui.sh
# ============================================================

WEBUI_DIR="/home/helga/Documents/web_ui"

echo ""
echo "╔══════════════════════════════╗"
echo "║        Web UI Launcher       ║"
echo "╚══════════════════════════════╝"
echo ""

cd "$WEBUI_DIR"

# Tunggu siap lalu buka browser
(
    for i in $(seq 1 15); do
        sleep 1
        if curl -s http://localhost:3000 > /dev/null 2>&1; then
            echo ""
            echo "[WebUI] Siap! Membuka browser → http://localhost:3000"
            xdg-open "http://localhost:3000" 2>/dev/null
            break
        fi
    done
) &

echo "[WebUI] Menjalankan Next.js di http://localhost:3000"
echo "[WebUI] Log di bawah ini:"
echo "────────────────────────────────"
npm start
