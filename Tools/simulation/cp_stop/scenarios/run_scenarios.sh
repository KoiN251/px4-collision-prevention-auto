#!/usr/bin/env bash
# Run collision-stop SITL missions headless, one fresh SITL per mission, and write one HTML report each.
#
#   Tools/simulation/cp_stop/scenarios/run_scenarios.sh                 # default set below
#   Tools/simulation/cp_stop/scenarios/run_scenarios.sh M1:5:2 M3:5:5   # MISSION:ALT:SPEED
#
# Needs: make px4_sitl_default built, Tools/simulation/cp_stop/install.sh run once, pymavlink, pyulog.
# Reports: Tools/simulation/cp_stop/report/out/<date>/<mission>_alt<A>_v<S>.html

set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
HERE="${ROOT}/Tools/simulation/cp_stop"
LOG_DIR="${ROOT}/build/px4_sitl_default/rootfs/log"
OUT_DIR="${HERE}/report/out/$(date +%Y-%m-%d)"
WORK="${TMPDIR:-/tmp}/cp_scenarios"
mkdir -p "${OUT_DIR}" "${WORK}"

SPECS=("$@")
if [ ${#SPECS[@]} -eq 0 ]; then
	SPECS=(M1:5:2 M2:10:2 M3:5:2 M3:5:5 M4:5:2 M5:5:2 M6:5:2 M7:5:2 M8:5:2)
fi

stop_sim() {
	pkill -INT -x px4 2>/dev/null
	sleep 4
	pkill -f "[g]z sim" 2>/dev/null
	sleep 2
	pkill -9 -f "[g]z sim" 2>/dev/null
	pkill -9 -x px4 2>/dev/null
	true
}

for spec in "${SPECS[@]}"; do
	IFS=: read -r MISSION ALT SPEED <<<"${spec}"
	NAME="${MISSION}_alt${ALT}_v${SPEED}"
	echo "=== ${NAME}"
	stop_sim
	before=$(ls -t "${LOG_DIR}"/*/*.ulg 2>/dev/null | head -1)

	# pxh needs an open stdin, otherwise it spins on EOF
	(cd "${ROOT}" && tail -f /dev/null | HEADLESS=1 make px4_sitl gz_x500_lidar_2d_360_cp_obstacle_course) >"${WORK}/${NAME}_px4.log" 2>&1 &
	for _ in $(seq 1 90); do
		sleep 2
		grep -q "Startup script returned" "${WORK}/${NAME}_px4.log" && break
	done
	sleep 8

	python3 "${HERE}/scenarios/run_scenario.py" "${MISSION}" --alt "${ALT}" --speed "${SPEED}" | tee "${WORK}/${NAME}_mission.log"
	sleep 2
	stop_sim

	log=$(ls -t "${LOG_DIR}"/*/*.ulg 2>/dev/null | head -1)
	if [ -z "${log}" ] || [ "${log}" == "${before}" ]; then
		echo "  no new ULog for ${NAME}"
		continue
	fi
	python3 "${HERE}/report/cp_flight_report.py" "${log}" -o "${OUT_DIR}/${NAME}.html" \
		--title "CP test ${MISSION} - alt ${ALT} m - cruise ${SPEED} m/s ($(basename "${log}"))" | head -2
done
echo "Reports in ${OUT_DIR}"
