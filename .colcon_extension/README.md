# Colcon Merge Compile Commands Extension

This colcon extension automatically merges all `compile_commands.json` files from individual packages into a single consolidated file at the workspace root after each build.

## Features

- **Automatic**: Runs automatically after every `colcon build`
- **Zero configuration**: Works out of the box once installed
- **IDE friendly**: Creates a single `compile_commands.json` at workspace root for tools like clangd, VS Code, CLion, etc.
- **Non-intrusive**: Doesn't modify package build files

## Installation

The extension is automatically installed when you run the project setup:

```bash
# From the workspace root
pip install -e .colcon_extension/
```

Or if you're using a virtual environment or ROS workspace:

```bash
# Activate your environment first, then:
pip install --user -e .colcon_extension/
```

## Usage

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

```bash
pip uninstall colcon-merge-compile-commands
```

## Development

The extension uses the colcon event handler API to hook into the build process. See `event_handler.py` for implementation details.

## License

Apache License 2.0 (matches the main project)
