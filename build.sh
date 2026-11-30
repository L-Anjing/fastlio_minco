#!/usr/bin/env bash
set -eo pipefail
# ROS setup scripts read optional, unset variables. Disable nounset here too
# so colcon's environment-loading subprocesses do not inherit it via SHELLOPTS.
set +u

WORKSPACE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if [[ "${ROS_VERSION:-}" != "2" ]]; then
  echo "Please source this machine's ROS 2 environment before running build.sh." >&2
  exit 1
fi

if ! command -v colcon >/dev/null 2>&1; then
  echo "colcon not found; install colcon and load the ROS 2 environment." >&2
  exit 1
fi

cd "${WORKSPACE_DIR}"

echo "Building workspace in Release mode..."
colcon build --symlink-install "$@" --cmake-args -DCMAKE_BUILD_TYPE=Release

# Package-level CMake installs do not generate the workspace setup scripts.
for setup_file in setup.bash local_setup.bash _local_setup_util_sh.py; do
  if [[ ! -f "install/${setup_file}" ]]; then
    echo "Build incomplete: install/${setup_file} is missing. Re-run build.sh to finish the colcon build." >&2
    exit 1
  fi
done

# Source in a subshell because ROS setup files may reference unset variables.
if ! (set +u; source install/setup.bash); then
  echo "Failed to load install/setup.bash; the workspace environment is incomplete." >&2
  exit 1
fi

echo
echo "Build complete. From the workspace directory, run:"
echo "  source install/setup.bash"
