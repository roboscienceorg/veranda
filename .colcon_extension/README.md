# Colcon Merge Compile Commands Extension

This colcon extension automatically merges all `compile_commands.json` files from individual packages into a single consolidated file at the workspace root after each build.

## Features

- **Automatic**: Runs automatically after every `colcon build`
- **Zero configuration**: Works out of the box once installed
- **IDE friendly**: Creates a single `compile_commands.json` at workspace root for tools like clangd, VS Code, CLion, etc.
- **Non-intrusive**: Doesn't modify package build files

## Installation

The extension does not require installation - it's automatically discovered by colcon when you set `PYTHONPATH`:

**Quick setup (one-time):**
```bash
# From the workspace root
source .colcon/colcon_setup.sh
```

**Manual setup:**
```bash
# Add to your shell (from workspace root)
export PYTHONPATH="$(pwd)/.colcon_extension:${PYTHONPATH}"
```

**Permanent setup (optional):**
Add to your `~/.bashrc` or `~/.zshrc`:
```bash
export PYTHONPATH="/path/to/veranda/.colcon_extension:${PYTHONPATH}"
```

## Usage

### Basic Usage

Once installed, simply build your workspace as normal:

```bash
colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

After the build completes, you'll see:

```
✓ Merged compile_commands.json written to: /path/to/workspace/compile_commands.json
  Total compilation units: 247
```

The consolidated `compile_commands.json` will be at your workspace root and will include all compilation units from all packages.

### Configurable Output Location

You can customize where the merged `compile_commands.json` is written using the `COLCON_COMPILE_COMMANDS_OUTPUT` environment variable:

**Workspace root (default):**
```bash
colcon build
# Creates: compile_commands.json at workspace root
```

**Build directory:**
```bash
export COLCON_COMPILE_COMMANDS_OUTPUT=build
colcon build
# Creates: build/compile_commands.json
```

**Custom relative path:**
```bash
export COLCON_COMPILE_COMMANDS_OUTPUT=.vscode/compile_commands.json
colcon build
# Creates: .vscode/compile_commands.json (relative to workspace root)
```

**Absolute path:**
```bash
export COLCON_COMPILE_COMMANDS_OUTPUT=/tmp/compile_commands.json
colcon build
# Creates: /tmp/compile_commands.json
```

## How It Works

1. The extension registers as a colcon event handler
2. During build, it monitors job completion events
3. After each package builds, it collects that package's `compile_commands.json`
4. When all jobs complete, it merges all files into one
5. The merged file is written to the workspace root

## IDE Configuration

### VS Code

Add to your `.vscode/settings.json`:

```json
{
  "C_Cpp.default.compileCommands": "${workspaceFolder}/compile_commands.json"
}
```

### CLion

CLion will automatically discover `compile_commands.json` at the project root.

### Neovim/Vim with clangd

clangd will automatically find `compile_commands.json` in the workspace root.

## Uninstalling

Simply remove the `PYTHONPATH` export from your shell profile if you added it. No packages to uninstall!

## Development

The extension uses the colcon event handler API to hook into the build process. See `event_handler.py` for implementation details.

## License

Apache License 2.0 (matches the main project)
