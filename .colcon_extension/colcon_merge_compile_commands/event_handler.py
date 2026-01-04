"""Event handler to merge compile_commands.json after build completion."""

import json
import os
from pathlib import Path

from colcon_core.event.job import JobEnded
from colcon_core.event_handler import EventHandlerExtensionPoint
from colcon_core.plugin_system import satisfies_version


class MergeCompileCommandsEventHandler(EventHandlerExtensionPoint):
    """Merge all compile_commands.json files into workspace root."""

    def __init__(self):
        super().__init__()
        satisfies_version(EventHandlerExtensionPoint.EXTENSION_POINT_VERSION, '^1.0')
        self._build_base = None
        self._merge_base = None
        self._jobs_ended = 0
        self._total_jobs = 0
        self._compile_commands = []

    def __call__(self, event):
        """Handle events during the build process."""
        data = event[0]

        # Track when jobs end
        if isinstance(data, JobEnded):
            self._jobs_ended += 1

            # Try to collect compile_commands.json from this package
            if hasattr(data, 'job'):
                job = data.job
                if hasattr(job, 'context') and hasattr(job.context, 'pkg'):
                    pkg = job.context.pkg
                    build_dir = Path(job.context.args.build_base) / pkg.name
                    compile_commands_file = build_dir / 'compile_commands.json'

                    if compile_commands_file.exists():
                        try:
                            with open(compile_commands_file, 'r') as f:
                                commands = json.load(f)
                                self._compile_commands.extend(commands)
                        except (json.JSONDecodeError, IOError) as e:
                            print(f"Warning: Could not read {compile_commands_file}: {e}")

            # After all jobs are done, merge the results
            if self._total_jobs > 0 and self._jobs_ended >= self._total_jobs:
                self._merge_compile_commands()

    def set_context(self, *, context):
        """Store build context information."""
        if hasattr(context.args, 'build_base'):
            self._build_base = Path(context.args.build_base)
            self._merge_base = self._build_base.parent

        # Count total jobs to know when we're done
        if hasattr(context, 'jobs'):
            self._total_jobs = len(context.jobs)

    def _get_output_location(self):
        """Determine output location for merged compile_commands.json.

        Priority:
        1. COLCON_COMPILE_COMMANDS_OUTPUT environment variable
        2. build/ directory (if output path is 'build')
        3. Workspace root (default)
        """
        env_output = os.getenv('COLCON_COMPILE_COMMANDS_OUTPUT', '').strip()

        if env_output:
            # If it's an absolute path, use it directly
            output_path = Path(env_output)
            if output_path.is_absolute():
                return output_path

            # If it's 'build', use build directory
            if env_output == 'build':
                return self._build_base / 'compile_commands.json'

            # Otherwise treat as relative to workspace root
            return self._merge_base / env_output

        # Default to workspace root
        return self._merge_base / 'compile_commands.json'

    def _merge_compile_commands(self):
        """Write merged compile_commands.json to configured location."""
        if not self._compile_commands:
            return

        if not self._merge_base:
            print("Warning: Could not determine workspace root for compile_commands.json")
            return

        output_file = self._get_output_location()

        # Ensure parent directory exists
        output_file.parent.mkdir(parents=True, exist_ok=True)

        try:
            # Sort by file for consistency
            self._compile_commands.sort(key=lambda x: x.get('file', ''))

            with open(output_file, 'w') as f:
                json.dump(self._compile_commands, f, indent=2)

            print(f"\n✓ Merged compile_commands.json written to: {output_file}")
            print(f"  Total compilation units: {len(self._compile_commands)}")

        except IOError as e:
            print(f"Warning: Could not write merged compile_commands.json: {e}")
