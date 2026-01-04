#!/bin/bash
# Setup script for Veranda workspace

set -e

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"

echo "=== Veranda Workspace Setup ==="
echo ""

# Install the colcon extension for merging compile_commands.json
echo "Installing colcon extension for merged compile_commands.json..."
if [ -d "$SCRIPT_DIR/.colcon_extension" ]; then
    pip install --user -e "$SCRIPT_DIR/.colcon_extension/"
    echo "✓ Colcon extension installed"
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
echo "To build the workspace:"
echo "  colcon build"
echo ""
echo "The merged compile_commands.json will be at:"
echo "  $SCRIPT_DIR/compile_commands.json"
echo ""
