#!/bin/bash
# =============================================================================
# run_trajectory_trial_sim.sh
# =============================================================================
# Auto-record ROS2 bag + run trajectory script untuk Tahap B-Sim
# (Trajectory Tracking Comparison) di simulasi PX4 SITL.
#
# Usage:
#   ./run_trajectory_trial_sim.sh <trajectory> <Kp> <replikasi>
#
# Arguments:
#   trajectory : square | circle | lemniscate (atau eight)
#   Kp         : nilai MPC_XY_P (e.g. 0.95, 1.25)
#   replikasi  : nomor trial (1, 2, 3)
#
# Examples:
#   ./run_trajectory_trial_sim.sh square 0.95 1
#   ./run_trajectory_trial_sim.sh circle 1.25 2
#   ./run_trajectory_trial_sim.sh lemniscate 1.25 3
#
# Output:
#   ~/eksperimen/zn_sim_b1/<trajectory>_Kp_<Kp>_run<R>_<timestamp>/
#     ├── metadata.yaml
#     └── *.mcap
# =============================================================================

set -u

# === KONFIGURASI ===
EXPERIMENT_BASE="${HOME}/eksperimen/zn_sim_b1"
SCRIPT_DIR="${HOME}/scripts"

# Topic recording — SINGLE DRONE (Phase B)
TOPICS_SINGLE=(
    "/fmu/out/vehicle_local_position_v1"
    "/fmu/in/trajectory_setpoint"
    "/fmu/out/vehicle_status_v2"
    "/fmu/out/vehicle_attitude"
    "/fmu/out/vehicle_command_ack"
    "/drone/pose_3d"
    "/drone/trajectory_path"
    "/drone/target_path"
)

# Topic recording — MULTI-DRONE (3 instance px4_1, px4_2, px4_3)
TOPICS_MULTI=(
    "/px4_1/fmu/out/vehicle_local_position_v1"
    "/px4_1/fmu/in/trajectory_setpoint"
    "/px4_1/fmu/out/vehicle_status_v2"
    "/px4_1/fmu/out/vehicle_attitude"
    "/px4_1/fmu/out/vehicle_command_ack"
    "/px4_2/fmu/out/vehicle_local_position_v1"
    "/px4_2/fmu/in/trajectory_setpoint"
    "/px4_2/fmu/out/vehicle_status_v2"
    "/px4_2/fmu/out/vehicle_attitude"
    "/px4_3/fmu/out/vehicle_local_position_v1"
    "/px4_3/fmu/in/trajectory_setpoint"
    "/px4_3/fmu/out/vehicle_status_v2"
    "/px4_3/fmu/out/vehicle_attitude"
)

BAG_START_DELAY=3

# === MAPPING TRAJECTORY → SCRIPT ===
declare -A TRAJ_SCRIPTS=(
    ["square"]="square_trajectory.py"
    ["circle"]="circle_trajectory.py"
    ["lemniscate"]="eight_trajectory.py"
    ["eight"]="eight_trajectory.py"
    ["straight"]="offboard_straight_line_sim_v1.py"
    ["square_multi"]="square_trajector_multi.py"
    ["circle_multi"]="circle_trajectory_multi.py"
    ["lemniscate_multi"]="eight_trajectory_multi.py"
    ["eight_multi"]="eight_trajectory_multi.py"
)

# === FUNGSI ===
print_usage() {
    echo "Usage: $0 <trajectory> <Kp> <replikasi>"
    echo ""
    echo "Trajectory: square | circle | lemniscate (atau eight)"
    echo ""
    echo "Examples:"
    echo "  $0 square 0.95 1"
    echo "  $0 circle 1.25 2"
    echo "  $0 lemniscate 1.25 3"
    exit 1
}

cleanup() {
    if [[ -n "${BAG_PID:-}" ]] && kill -0 "$BAG_PID" 2>/dev/null; then
        echo ""
        echo "[wrapper] Stopping bag recording (PID $BAG_PID)..."
        kill -INT "$BAG_PID" 2>/dev/null
        for i in {1..10}; do
            if ! kill -0 "$BAG_PID" 2>/dev/null; then break; fi
            sleep 1
        done
        if kill -0 "$BAG_PID" 2>/dev/null; then
            echo "[wrapper] Bag tidak respons SIGINT, kirim SIGTERM..."
            kill -TERM "$BAG_PID" 2>/dev/null
            sleep 2
            if kill -0 "$BAG_PID" 2>/dev/null; then
                kill -KILL "$BAG_PID" 2>/dev/null
            fi
        fi
        wait "$BAG_PID" 2>/dev/null || true
        echo "[wrapper] Bag stopped."
    fi
}

trap cleanup EXIT INT TERM

# === VALIDASI ARGUMEN ===
if [[ $# -ne 3 ]]; then
    print_usage
fi

TRAJ=$1
KP=$2
REP=$3

if [[ -z "${TRAJ_SCRIPTS[$TRAJ]:-}" ]]; then
    echo "ERROR: trajectory '$TRAJ' tidak dikenal."
    echo "Pilihan: ${!TRAJ_SCRIPTS[*]}"
    exit 1
fi

if ! [[ "$KP" =~ ^[0-9]+\.?[0-9]*$ ]]; then
    echo "ERROR: Kp harus angka. Got: $KP"
    print_usage
fi

if ! [[ "$REP" =~ ^[0-9]+$ ]]; then
    echo "ERROR: replikasi harus integer. Got: $REP"
    print_usage
fi

# === DETECT MULTI-DRONE MODE ===
IS_MULTI=0
case "$TRAJ" in
    *_multi) IS_MULTI=1 ;;
esac

if [[ $IS_MULTI -eq 1 ]]; then
    USE_TOPICS=("${TOPICS_MULTI[@]}")
    EXPERIMENT_BASE="${HOME}/eksperimen/zn_sim_multi"
    MODE_TAG="MULTI-DRONE (3 instances px4_1/2/3)"
else
    USE_TOPICS=("${TOPICS_SINGLE[@]}")
    MODE_TAG="SINGLE DRONE"
fi

TRAJ_SCRIPT="${SCRIPT_DIR}/${TRAJ_SCRIPTS[$TRAJ]}"

if [[ ! -f "$TRAJ_SCRIPT" ]]; then
    echo "ERROR: Script tidak ditemukan: $TRAJ_SCRIPT"
    echo "  Edit SCRIPT_DIR di top file kalau path-nya beda."
    exit 1
fi

# === SETUP ===
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
TRIAL_NAME="${TRAJ}_Kp_${KP}_run${REP}_${TIMESTAMP}"
TRIAL_DIR="${EXPERIMENT_BASE}/${TRIAL_NAME}"
BAG_LOG_DIR="${EXPERIMENT_BASE}/_logs"

mkdir -p "${EXPERIMENT_BASE}" "${BAG_LOG_DIR}"

BAG_LOG="${BAG_LOG_DIR}/${TRIAL_NAME}.log"

echo "========================================================================"
echo "TRAJECTORY TRIAL — ${MODE_TAG}"
echo "========================================================================"
echo "  Trajectory    : $TRAJ"
echo "  Script        : ${TRAJ_SCRIPTS[$TRAJ]}"
echo "  MPC_XY_P      : $KP"
echo "  Replikasi     : $REP"
echo "  Trial name    : $TRIAL_NAME"
echo "  Bag location  : $TRIAL_DIR"
echo "  Topics        : ${#USE_TOPICS[@]} topics"
echo "========================================================================"

# === KONFIRMASI ===
echo ""
if [[ $IS_MULTI -eq 1 ]]; then
    echo "PASTIKAN setup MULTI-DRONE sudah ready:"
    echo "  [ ] 3 instance PX4 SITL running (px4_1, px4_2, px4_3)?"
    echo "  [ ] MPC_XY_P di SEMUA 3 instance sudah di-set ke $KP?"
    echo "  [ ] simple_swarm.py sudah running di terminal lain?"
    echo "  [ ] MicroXRCEAgent sudah running?"
else
    echo "PASTIKAN MPC_XY_P sudah di-set ke $KP di PX4 shell:"
    echo "  param set MPC_XY_P $KP"
    echo "  param save"
fi
echo ""
read -r -p "Sudah siap? Tekan Enter untuk lanjut, Ctrl+C untuk batal: "

# === MULAI BAG RECORDING ===
echo ""
echo "[wrapper] Starting ROS2 bag record..."
echo "[wrapper] Bag log: $BAG_LOG"
ros2 bag record -o "$TRIAL_DIR" --topics "${USE_TOPICS[@]}" \
    > "$BAG_LOG" 2>&1 &
BAG_PID=$!

echo "[wrapper] Bag PID: $BAG_PID. Waiting ${BAG_START_DELAY}s..."
sleep $BAG_START_DELAY

if ! kill -0 "$BAG_PID" 2>/dev/null; then
    echo "ERROR: Bag recorder gagal start. Cek log: $BAG_LOG"
    tail -20 "$BAG_LOG"
    exit 1
fi

# === RUN TRAJECTORY SCRIPT ===
echo ""
echo "========================================================================"
echo "  >>> Trajectory script: ${TRAJ_SCRIPTS[$TRAJ]} <<<"
echo "========================================================================"
python3 "$TRAJ_SCRIPT"
EXIT_CODE=$?

# === STOP BAG ===
echo ""
echo "[wrapper] Trajectory selesai (exit $EXIT_CODE). Menunggu 1s flush..."
sleep 1

# === RINGKASAN ===
echo ""
echo "========================================================================"
echo "TRIAL COMPLETE"
echo "========================================================================"
echo "  Trial folder  : $TRIAL_DIR"
if [[ -d "$TRIAL_DIR" ]]; then
    ls -lh "$TRIAL_DIR/" | sed 's/^/    /'
fi
echo ""
echo "Quick check:"
echo "  python3 ~/scripts/trajectory_response_analyzer.py $TRIAL_DIR --single"
echo "========================================================================"

exit 0
