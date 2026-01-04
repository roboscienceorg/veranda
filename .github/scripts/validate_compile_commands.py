#!/usr/bin/env python3
"""Validate merged compile_commands.json file.

This script validates that:
1. The compile_commands.json file exists
2. It contains valid JSON
3. It includes compilation units from multiple packages
4. It includes entries from expected core packages
"""

import json
import sys
from pathlib import Path
from collections import defaultdict


def validate_compile_commands(compile_commands_path, min_packages=3, required_packages=None):
    """Validate the merged compile_commands.json file.

    Args:
        compile_commands_path: Path to compile_commands.json
        min_packages: Minimum number of packages that should be represented
        required_packages: List of package names that must have entries

    Returns:
        Tuple of (success: bool, message: str)
    """
    if required_packages is None:
        required_packages = []

    # Check file exists
    compile_commands_file = Path(compile_commands_path)
    if not compile_commands_file.exists():
        return False, f"❌ File not found: {compile_commands_path}"

    # Load and validate JSON
    try:
        with open(compile_commands_file, 'r') as f:
            commands = json.load(f)
    except json.JSONDecodeError as e:
        return False, f"❌ Invalid JSON: {e}"
    except IOError as e:
        return False, f"❌ Could not read file: {e}"

    # Check it's a list
    if not isinstance(commands, list):
        return False, f"❌ Expected JSON array, got {type(commands).__name__}"

    # Check it's not empty
    if not commands:
        return False, "❌ compile_commands.json is empty"

    # Count packages by analyzing build directories
    package_counts = defaultdict(int)
    for entry in commands:
        if 'directory' not in entry:
            continue

        directory = Path(entry['directory'])
        # Extract package name from build path (e.g., build/pkg_name)
        try:
            # Assuming structure: .../build/package_name/...
            parts = directory.parts
            build_idx = next(i for i, p in enumerate(parts) if p == 'build')
            if build_idx + 1 < len(parts):
                package_name = parts[build_idx + 1]
                package_counts[package_name] += 1
        except (StopIteration, IndexError):
            continue

    # Validate minimum number of packages
    num_packages = len(package_counts)
    if num_packages < min_packages:
        return False, (
            f"❌ Expected at least {min_packages} packages, found {num_packages}\n"
            f"   Packages found: {sorted(package_counts.keys())}"
        )

    # Validate required packages
    missing_packages = []
    for pkg in required_packages:
        if pkg not in package_counts:
            missing_packages.append(pkg)

    if missing_packages:
        return False, (
            f"❌ Missing required packages: {missing_packages}\n"
            f"   Found packages: {sorted(package_counts.keys())}"
        )

    # Success!
    result_lines = [
        f"✓ Validation successful!",
        f"  Total compilation units: {len(commands)}",
        f"  Packages represented: {num_packages}",
        f"",
        f"  Package breakdown:"
    ]

    for pkg, count in sorted(package_counts.items(), key=lambda x: x[1], reverse=True):
        result_lines.append(f"    - {pkg}: {count} units")

    return True, "\n".join(result_lines)


def main():
    """Main entry point for validation script."""
    import argparse

    parser = argparse.ArgumentParser(
        description='Validate merged compile_commands.json file'
    )
    parser.add_argument(
        'compile_commands',
        nargs='?',
        default='compile_commands.json',
        help='Path to compile_commands.json (default: compile_commands.json in current dir)'
    )
    parser.add_argument(
        '--min-packages',
        type=int,
        default=3,
        help='Minimum number of packages expected (default: 3)'
    )
    parser.add_argument(
        '--require-package',
        action='append',
        dest='required_packages',
        help='Package name that must be present (can be specified multiple times)'
    )

    args = parser.parse_args()

    success, message = validate_compile_commands(
        args.compile_commands,
        min_packages=args.min_packages,
        required_packages=args.required_packages or []
    )

    print(message)
    sys.exit(0 if success else 1)


if __name__ == '__main__':
    main()
