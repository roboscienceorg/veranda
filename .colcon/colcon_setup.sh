#!/bin/bash
# Colcon workspace setup - makes extensions discoverable without installation

# Get the directory where this script is located
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
WORKSPACE_DIR="$(dirname "$SCRIPT_DIR")"

# Add the extension to PYTHONPATH so colcon can discover it
export PYTHONPATH="${WORKSPACE_DIR}/.colcon_extension:${PYTHONPATH}"

# Alternatively, you could use COLCON_EXTENSION_PATH if colcon supports it
# export COLCON_EXTENSION_PATH="${WORKSPACE_DIR}/.colcon_extension:${COLCON_EXTENSION_PATH}"
