#!/bin/bash
# ============================================================
#  sync_to_minipc.sh — Transfer file yang diubah ke mini PC
#  Penggunaan: bash sync_to_minipc.sh
#  Jalankan dari laptop, mini PC harus menyala & terhubung WiFi
# ============================================================

# ── Isi dulu sesuai mini PC kamu ────────────────────────────
MINIPC_USER="helga"                    # username di mini PC
MINIPC_IP=""                           # IP mini PC (cari di bawah)
MINIPC_WS="/home/helga/Documents/helgaROS/lss_helga/lss_hlga/lss_01_helga"
MINIPC_WEBUI="/home/helga/Documents/web_ui"
# ────────────────────────────────────────────────────────────

LOCAL_WS="$(cd "$(dirname "$0")" && pwd)"
LOCAL_WEBUI="/home/helga/Documents/web_ui"

# Cek IP sudah diisi
if [ -z "$MINIPC_IP" ]; then
    echo ""
    echo "❌  MINIPC_IP belum diisi!"
    echo ""
    echo "Cara cari IP mini PC:"
    echo "  1. Di mini PC, jalankan:  hostname -I"
    echo "     atau:                  ip a | grep 192.168"
    echo "  2. Isi MINIPC_IP di script ini lalu jalankan ulang"
    echo ""
    exit 1
fi

DEST="${MINIPC_USER}@${MINIPC_IP}"

echo ""
echo "╔══════════════════════════════════════════╗"
echo "║       Sync ke Mini PC: $MINIPC_IP"
echo "╚══════════════════════════════════════════╝"
echo ""

# ── Uji koneksi SSH dulu ────────────────────────────────────
echo "[1/3] Cek koneksi SSH ke $DEST ..."
if ! ssh -o ConnectTimeout=5 -o BatchMode=yes "$DEST" exit 2>/dev/null; then
    echo ""
    echo "⚠️  SSH belum bisa tanpa password."
    echo "    Setup SSH key sekali saja dengan:"
    echo "    ssh-keygen -t rsa -N '' -f ~/.ssh/id_rsa   (skip jika sudah ada)"
    echo "    ssh-copy-id ${DEST}"
    echo ""
    echo "    Atau jalankan rsync manual (akan diminta password tiap file):"
    echo "    Lanjut dengan password prompt..."
    echo ""
fi

# ── Transfer file ROS ───────────────────────────────────────
echo "[2/3] Transfer file ROS ke mini PC..."
echo ""

FILES_ROS=(
    "src/lss_autonomy/scripts/path_planning.py"
    "src/lss_autonomy/config/sim_params.yaml"
    "src/lss_autonomy/rviz/usv_sim.rviz"
)

for f in "${FILES_ROS[@]}"; do
    echo "  → $f"
    rsync -avz --progress \
        "${LOCAL_WS}/${f}" \
        "${DEST}:${MINIPC_WS}/${f}"
    echo ""
done

# ── Transfer file Web UI ────────────────────────────────────
echo "[3/3] Transfer file Web UI..."
echo ""
echo "  → src/app/page.tsx"
rsync -avz --progress \
    "${LOCAL_WEBUI}/src/app/page.tsx" \
    "${DEST}:${MINIPC_WEBUI}/src/app/page.tsx"

echo ""
echo "╔══════════════════════════════════════════╗"
echo "║  ✅  Semua file berhasil di-transfer!    ║"
echo "╚══════════════════════════════════════════╝"
echo ""
echo "Langkah selanjutnya di mini PC:"
echo "  1. Build ROS workspace:"
echo "       cd $MINIPC_WS && catkin_make"
echo "  2. Build Web UI (hanya jika page.tsx diubah):"
echo "       cd $MINIPC_WEBUI && npm run build"
echo ""
