#!/usr/bin/env bash
# Usage: bash APPLY_PATCH.sh /absolute/path/to/your/ros_workspace
set -euo pipefail
if [ "$#" -ne 1 ]; then
  echo 'Usage: bash APPLY_PATCH.sh /absolute/path/to/your/ros_workspace' >&2
  exit 2
fi
patch_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
workspace_root="$(cd -- "$1" && pwd)"
package_root="${workspace_root}/src/f1tenth_control"
if [ ! -f "${package_root}/package.xml" ]; then
  echo 'Expected <workspace>/src/f1tenth_control/package.xml; no changes made.' >&2
  exit 2
fi
backup_root="${workspace_root}/car2_fusion_backup_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p -- "${backup_root}"
patch_files=(
  f1tenth_control/fusion_inputs.py
  f1tenth_control/disparity_extender.py
  config/car2_ekf.yaml
  config/f1_slam.yaml
  launch/car2_fusion_mapping.launch.py
  setup.py
  package.xml
  test/test_car2_fusion.py
)
for relative_path in "${patch_files[@]}"; do
  if [ -f "${package_root}/${relative_path}" ]; then
    mkdir -p -- "${backup_root}/$(dirname -- "${relative_path}")"
    cp -p -- "${package_root}/${relative_path}" "${backup_root}/${relative_path}"
  fi
  mkdir -p -- "${package_root}/$(dirname -- "${relative_path}")"
  cp -- "${patch_root}/src/f1tenth_control/${relative_path}" "${package_root}/${relative_path}"
done
echo "Updated 8 fusion/controller/build files. Backup: ${backup_root}"
echo 'Next: build f1tenth_control, source install/setup.bash, then follow CAR2_START_HERE.md.'
