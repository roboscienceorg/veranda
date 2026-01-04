"""Setup for colcon-merge-compile-commands extension."""

from setuptools import setup, find_packages

setup(
    name='colcon-merge-compile-commands',
    version='1.0.0',
    packages=find_packages(where='.'),
    install_requires=[
        'colcon-core',
    ],
    entry_points={
        'colcon_core.event_handler': [
            'merge_compile_commands = colcon_merge_compile_commands.event_handler:MergeCompileCommandsEventHandler',
        ],
    },
    author='Veranda Development Team',
    author_email='',
    description='Colcon extension to merge compile_commands.json files from all packages',
    license='Apache License 2.0',
    python_requires='>=3.6',
    classifiers=[
        'Development Status :: 4 - Beta',
        'Intended Audience :: Developers',
        'License :: OSI Approved :: Apache Software License',
        'Programming Language :: Python :: 3',
        'Topic :: Software Development :: Build Tools',
    ],
    zip_safe=False,
)
