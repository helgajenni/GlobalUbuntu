#!/bin/bash
# ============================================================
#  run_sim.sh — Jalankan simulasi USV + Web UI + RViz
#  Penggunaan: bash run_sim.sh
#
#  Ctrl+C → hentikan semua proses sekaligus
# ============================================================

WORKSPACE="$(cd "$(dirname "$0")" && pwd)"
WEBUI_DIR="/home/helga/Documents/web_ui"
WEBUI_LOG="/tmp/webui.log"

echo ""
echo "╔══════════════════════════════════════╗"
echo "║     USV Simulation Launcher          ║"
echo "╚══════════════════════════════════════╝"
echo ""

# ── Cleanup saat Ctrl+C ─────────────────────────────────────
cleanup() {
    echo ""
    echo "[STOP] Menghentikan semua proses..."
    [ -n "$WEBUI_PID" ] && kill "$WEBUI_PID" 2>/dev/null
    echo "[STOP] Selesai."
    exit 0
}
trap cleanup INT TERM

# ── 1. Jalankan Web UI di background ────────────────────────
echo "[1/3] Menjalankan Web UI (port 3000)..."
cd "$WEBUI_DIR"
npm start > "$WEBUI_LOG" 2>&1 &
WEBUI_PID=$!
echo "      PID=$WEBUI_PID | Log: $WEBUI_LOG"

# ── 2. Tunggu Web UI siap lalu buka browser ─────────────────
echo "[2/3] Menunggu Web UI siap..."
for i in $(seq 1 10); do
    sleep 1
    if curl -s http://localhost:3000 > /dev/null 2>&1; then
        echo "      Web UI siap! Membuka browser..."
        xdg-open "http://localhost:3000" 2>/dev/null &
        break
    fi
    echo "      Menunggu... ($i/10)"
done

# ── 3. Jalankan ROS (errors tampil di sini) ─────────────────
echo ""
echo "[3/3] Menjalankan ROS + RViz..."
echo "      Error/log USV akan muncul di bawah ini:"
echo "────────────────────────────────────────────────"
echo ""

source "$WORKSPACE/devel/setup.bash"
cd "$WORKSPACE"
roslaunch lss_autonomy lss_webui_sim.launch

# Jika roslaunch selesai normal
cleanup
