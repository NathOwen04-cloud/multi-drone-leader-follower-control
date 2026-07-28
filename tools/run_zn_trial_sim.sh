#!/bin/bash
# =============================================================================
# run_zn_trial_sim.sh
# =============================================================================
# Auto-record ROS2 bag + run step input script untuk satu trial ZN
# identification di simulasi PX4 SITL.
#
# Usage:
#   ./run_zn_trial_sim.sh <Kp_value> <stage_number>
#
# Examples:
#   ./run_zn_trial_sim.sh 0.50 1
#   ./run_zn_trial_sim.sh 0.95 2
#   ./run_zn_trial_sim.sh 1.50 3
#
# Output:
#   ~/eksperimen/zn_sim_a1/trial_<NN>_stage<N>_Kp_<Kp>_<timestamp>/
#     ├── metadata.yaml
#     └── trial_..._0.mcap
#
# Prerequisites:
#   1. PX4 SITL + Gazebo Harmonic running (f450_modified)
#   2. MicroXRCEAgent running
#   3. MPC_XY_P sudah di-set ke nilai yang diinginkan (manual via PX4 shell)
# =============================================================================

set -u  # treat unset variables as errors

# === KONFIGURASI ===
EXPERIMENT_BASE="${HOME}/eksperimen/zn_sim_a1"
STEP_SCRIPT="${HOME}/scripts/offboard_step_input_sim_v1.py"
BAG_START_DELAY=3          # seconds tunggu setelah start bag (recorder discovery)

# Topic yang direkam (minimal set untuk analisis ZN)
TOPICS=(
    "/fmu/out/vehicle_local_position_v1"
    "/fmu/in/trajectory_setpoint"
    "/fmu/out/vehicle_status_v2"
    "/fmu/out/vehicle_attitude"
    "/fmu/out/vehicle_command_ack"
)

# === FUNGSI ===
print_usage() {
    echo "Usage: $0 <Kp_value> <stage_number>"
    echo ""
    echo "Examples:"
    echo "  $0 0.50 1     # Trial stage 1 dengan Kp = 0.50"
    echo "  $0 0.95 2     # Trial stage 2 dengan Kp = 0.95"
    echo ""
    echo "Edit EXPERIMENT_BASE/STEP_SCRIPT di top file kalau path-nya beda."
    exit 1
}

cleanup() {
    if [[ -n "${BAG_PID:-}" ]] && kill -0 "$BAG_PID" 2>/dev/null; then
        echo ""
        echo "[wrapper] Stopping bag recording (PID $BAG_PID)..."
        kill -INT "$BAG_PID" 2>/dev/null

        # Wait up to 10s for graceful shutdown
        for i in {1..10}; do
            if ! kill -0 "$BAG_PID" 2>/dev/null; then
                break
            fi
            sleep 1
        done

        # Escalate kalau bag belum exit
        if kill -0 "$BAG_PID" 2>/dev/null; then
            echo "[wrapper] Bag tidak respons SIGINT setelah 10s, kirim SIGTERM..."
            kill -TERM "$BAG_PID" 2>/dev/null
            sleep 2
            if kill -0 "$BAG_PID" 2>/dev/null; then
                echo "[wrapper] Forcing SIGKILL..."
                kill -KILL "$BAG_PID" 2>/dev/null
            fi
        fi
        wait "$BAG_PID" 2>/dev/null || true
        echo "[wrapper] Bag stopped."
    fi
}

trap cleanup EXIT INT TERM

# === VALIDASI ARGUMEN ===
if [[ $# -ne 2 ]]; then
    print_usage
fi

KP=$1
STAGE=$2

if ! [[ "$KP" =~ ^[0-9]+\.?[0-9]*$ ]]; then
    echo "ERROR: Kp harus angka (e.g. 0.95, 1.50). Got: $KP"
    print_usage
fi

if ! [[ "$STAGE" =~ ^[0-9]+$ ]]; then
    echo "ERROR: stage harus integer (e.g. 1, 2, 3). Got: $STAGE"
    print_usage
fi

if [[ ! -f "$STEP_SCRIPT" ]]; then
    echo "ERROR: Step script tidak ditemukan: $STEP_SCRIPT"
    echo "  Edit STEP_SCRIPT di top file kalau path-nya beda."
    exit 1
fi

# === SETUP ===
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
STAGE_PADDED=$(printf "%02d" "$STAGE")
TRIAL_NAME="trial_${STAGE_PADDED}_stage${STAGE}_Kp_${KP}_${TIMESTAMP}"
TRIAL_DIR="${EXPERIMENT_BASE}/${TRIAL_NAME}"

mkdir -p "${EXPERIMENT_BASE}"

echo "========================================================================"
echo "ZN TRIAL — Step Input SIM"
echo "========================================================================"
echo "  Stage         : $STAGE"
echo "  MPC_XY_P      : $KP"
echo "  Trial name    : $TRIAL_NAME"
echo "  Bag location  : $TRIAL_DIR"
echo "  Topics        : ${#TOPICS[@]} topics"
echo "========================================================================"

# === KONFIRMASI ===
echo ""
echo "PASTIKAN MPC_XY_P sudah di-set ke $KP di PX4 shell:"
echo "  param set MPC_XY_P $KP"
echo "  param save"
echo "  param show MPC_XY_P"
echo ""
read -r -p "Sudah di-set? Tekan Enter untuk lanjut, Ctrl+C untuk batal: "

# === MULAI BAG RECORDING ===
BAG_LOG="${TRIAL_DIR}.bag.log"
echo ""
echo "[wrapper] Starting ROS2 bag record..."
echo "[wrapper] Bag log (jika debug perlu): $BAG_LOG"
ros2 bag record -o "$TRIAL_DIR" --topics "${TOPICS[@]}" \
    > "$BAG_LOG" 2>&1 &
BAG_PID=$!

echo "[wrapper] Bag PID: $BAG_PID. Waiting ${BAG_START_DELAY}s untuk recorder ready..."
sleep $BAG_START_DELAY

# Verify bag running
if ! kill -0 "$BAG_PID" 2>/dev/null; then
    echo "ERROR: Bag recorder gagal start. Cek log: $BAG_LOG"
    tail -20 "$BAG_LOG"
    exit 1
fi

# === RUN STEP INPUT SCRIPT ===
echo ""
echo "========================================================================"
echo "  >>> Step input script akan run. Ketik 'yes step input sim' di prompt <<<"
echo "========================================================================"
echo ""
python3 "$STEP_SCRIPT"
EXIT_CODE=$?

# === STOP BAG ===
echo ""
echo "[wrapper] Step input selesai (exit code $EXIT_CODE)."
echo "[wrapper] Menunggu 1s untuk flush messages..."
sleep 1
# cleanup() via trap akan kill bag PID

# === RINGKASAN ===
echo ""
echo "========================================================================"
echo "TRIAL COMPLETE"
echo "========================================================================"
echo "  Trial folder  : $TRIAL_DIR"
echo "  Files:"
if [[ -d "$TRIAL_DIR" ]]; then
    ls -lh "$TRIAL_DIR/" | sed 's/^/    /'
else
    echo "    (WARNING: folder tidak ditemukan)"
fi
echo ""
echo "Next steps:"
echo "  - Run trial berikutnya dengan Kp lain"
echo "  - Setelah ≥3 trial: jalankan analyzer:"
echo "      python3 step_response_analyzer.py $EXPERIMENT_BASE"
echo "========================================================================"

exit 0
