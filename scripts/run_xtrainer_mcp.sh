#!/usr/bin/env bash
# Portable launcher for xtrainer_mcp (stdio MCP server & --call/--batch CLI).
# Protects FD 1 (stdout) during environment setup so MCP JSON-RPC frames are never polluted.

set -euo pipefail

# Save original stdout on FD 3 and route all setup messages to stderr (FD 2).
exec 3>&1
exec 1>&2

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
VENDOR_DIR="${REPO_ROOT}/xtrainer_mcp/.vendor"
SYS_PYTHON="/usr/bin/python3"

# Isolate from Conda environments whose Python ABI conflicts with ROS 2 Jazzy rclpy.
unset PYTHONPATH CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_PYTHON_EXE
export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
export RCUTILS_LOGGING_USE_STDOUT=0

if [ ! -f "/opt/ros/jazzy/setup.bash" ]; then
    echo "[xtrainer_mcp] ERROR: /opt/ros/jazzy/setup.bash not found" >&2
    exit 1
fi

if [ ! -f "${REPO_ROOT}/install/setup.bash" ]; then
    echo "[xtrainer_mcp] ERROR: ${REPO_ROOT}/install/setup.bash not found. Run ./colcon_build.sh first." >&2
    exit 1
fi

# Auto-install Python MCP SDK into xtrainer_mcp/.vendor if missing.
if ! PYTHONPATH="${VENDOR_DIR}" "${SYS_PYTHON}" -c "import mcp" 2>/dev/null; then
    echo "[xtrainer_mcp] Installing Python 'mcp' SDK into ${VENDOR_DIR} ..." >&2
    mkdir -p "${VENDOR_DIR}"
    "${SYS_PYTHON}" -m pip install \
        --target "${VENDOR_DIR}" \
        --break-system-packages \
        --quiet \
        'mcp>=1.2,<3'
fi

# ROS 2 setup scripts may reference unset variables under `set -u`.
set +u
source /opt/ros/jazzy/setup.bash
source "${REPO_ROOT}/install/setup.bash"
set -u

# Restore clean stdout for MCP stdio JSON-RPC (or CLI JSON output).
exec 1>&3 3>&-
exec ros2 run xtrainer_mcp xtrainer_mcp "$@"
