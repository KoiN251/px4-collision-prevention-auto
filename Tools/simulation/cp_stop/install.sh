#!/usr/bin/env bash
# Link the collision-stop Gazebo models and worlds into the PX4-gazebo-models
# submodule (Tools/simulation/gz), where PX4 looks for them.
# The files themselves stay here so they are tracked by this repo, not the submodule.
#
# Run once after cloning / updating submodules, then re-run cmake (or `make clean`)
# so the new world gets its make target:
#   Tools/simulation/cp_stop/install.sh
#   make px4_sitl gz_x500_lidar_2d_360
#   make px4_sitl gz_x500_lidar_2d_360_cp_obstacle_course

set -euo pipefail

SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GZ_DIR="$(cd "${SRC_DIR}/../gz" && pwd)"

if [ ! -d "${GZ_DIR}/models" ] || [ ! -d "${GZ_DIR}/worlds" ]; then
	echo "Tools/simulation/gz submodule missing; run: git submodule update --init Tools/simulation/gz" >&2
	exit 1
fi

link() {
	local src="$1" dst="$2"
	if [ -L "${dst}" ]; then
		ln -sfn "${src}" "${dst}"
	elif [ -e "${dst}" ]; then
		echo "skip: ${dst} exists and is not a symlink" >&2
		return
	else
		ln -s "${src}" "${dst}"
	fi
	echo "linked ${dst#${GZ_DIR}/} -> ${src}"
}

for m in "${SRC_DIR}"/models/*/; do
	m="${m%/}"
	link "${m}" "${GZ_DIR}/models/$(basename "${m}")"
done

for w in "${SRC_DIR}"/worlds/*.sdf; do
	link "${w}" "${GZ_DIR}/worlds/$(basename "${w}")"
done
