#!/usr/bin/env bash
# =============================================================================
# swarm_env.sh — setup environment untuk menjalankan script swarm (leader-follower)
# =============================================================================
# PENTING: HARUS di-"source", BUKAN dieksekusi, agar export tersimpan di shell ini.
#   Benar :  source ~/swarm_env.sh
#   Salah :  ./swarm_env.sh   (export hilang setelah script selesai)
#
# Ulangi di TIAP terminal baru (mis. 1 untuk follower, 1 untuk master).
# =============================================================================

# Adapter WiFi laptop yang tersambung ke jaringan Pi (hotspot 10.42.0.x)
SWARM_IFACE="wlxbc307e232d6a"

export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"${SWARM_IFACE}\"/></Interfaces></General></Domain></CycloneDDS>"

# Muat workspace ROS2 (px4_msgs, dll)
if [ -f "$HOME/ros2_ws/install/setup.bash" ]; then
    source "$HOME/ros2_ws/install/setup.bash"
else
    echo "[swarm_env] PERINGATAN: ~/ros2_ws/install/setup.bash tidak ada — sesuaikan path workspace."
fi

# ---- Verifikasi ringkas ----
echo "[swarm_env] RMW=${RMW_IMPLEMENTATION}  ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
if ip link show "$SWARM_IFACE" >/dev/null 2>&1; then
    IP=$(ip -4 addr show "$SWARM_IFACE" 2>/dev/null | grep -oP 'inet \K[0-9.]+' | head -1)
    echo "[swarm_env] interface ${SWARM_IFACE}: OK (IP=${IP:-belum dapat IP})"
    case "$IP" in
        10.42.0.*) echo "[swarm_env] IP di subnet Pi (10.42.0.x) — benar." ;;
        "")        echo "[swarm_env] ⚠ interface aktif tapi belum dapat IP — cek koneksi ke hotspot Pi." ;;
        *)         echo "[swarm_env] ⚠ IP ($IP) BUKAN 10.42.0.x — mungkin adapter WiFi tertukar (dual-WiFi)." ;;
    esac
else
    echo "[swarm_env] ⚠ interface ${SWARM_IFACE} TIDAK ditemukan — cek adapter WiFi ke jaringan Pi."
fi
echo "[swarm_env] siap. Verifikasi topik:  ros2 topic list   (harus muncul /px4_2/ dan /px4_3/)"
