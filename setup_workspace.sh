#!/bin/bash
# Setup script for Veranda workspace

set -e

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"

echo "=== Veranda Workspace Setup ==="
echo ""

# Make colcon extension discoverable by adding to PYTHONPATH
echo "Configuring colcon extension for merged compile_commands.json..."
if [ -d "$SCRIPT_DIR/.colcon_extension" ]; then
    # Add to .bashrc or current shell
    export PYTHONPATH="$SCRIPT_DIR/.colcon_extension:${PYTHONPATH}"
    echo "✓ Extension added to PYTHONPATH"
    echo ""
    echo "To make this permanent, add to your shell profile (~/.bashrc or ~/.zshrc):"
    echo "  export PYTHONPATH=\"$SCRIPT_DIR/.colcon_extension:\${PYTHONPATH}\""
else
    echo "⚠ Warning: .colcon_extension directory not found"
fi

echo ""
echo "=== Setup Complete ==="
echo ""
echo "The workspace is now configured to:"
echo "  • Automatically generate compile_commands.json for each package"
echo "  • Merge all compile_commands.json into workspace root after build"
echo ""
echo "To build the workspace (with extension active in current shell):"
echo "  source $SCRIPT_DIR/.colcon/colcon_setup.sh  # Make extension discoverable"
echo "  colcon build"
echo ""
echo "The merged compile_commands.json will be at:"
echo "  $SCRIPT_DIR/compile_commands.json"
echo ""
