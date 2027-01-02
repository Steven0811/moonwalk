#!/bin/sh
# run a tool with Isaac Lab's Python, conda removed from the environment: ./run.sh tools/<x>.py args
cd "$(dirname "$0")" && exec env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_SHLVL -u VIRTUAL_ENV ~/Desktop/IsaacLab/isaaclab.sh -p "$@"
