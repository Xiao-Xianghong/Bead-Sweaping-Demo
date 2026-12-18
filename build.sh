#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
isaac_dir="${ISAAC_SIM_PATH:-../isaacsim/_build/linux-x86_64/release}"
if [[ ! -x "$isaac_dir/python.sh" ]]; then
    echo "Set ISAAC_SIM_PATH to the Isaac Sim directory containing python.sh" >&2
    exit 1
fi
./download_assets.sh
export CUDA_DEVICE_ORDER=PCI_BUS_ID
if [[ -z "${ISAAC_SIM_PATH:-}" ]]; then
    export CUDA_VISIBLE_DEVICES="${CUDA_VISIBLE_DEVICES:-6}"
else
    export CUDA_VISIBLE_DEVICES="${CUDA_VISIBLE_DEVICES:-0}"
fi
exec "$isaac_dir/python.sh" scripts/build.py "$@" --/renderer/multiGpu/enabled=false \
    --/renderer/multiGpu/autoEnable=false --/renderer/multiGpu/activeCudaGpus=0,
