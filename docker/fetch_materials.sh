#!/usr/bin/env bash
# Download the OCRTOC MuJoCo materials (scenes, object models, targets) into <dir>.
# Same Google Drive file as tools/setup_env_mujoco.sh; runs gdown in a throw-away
# python container so nothing has to be installed on the host.
# Usage: bash docker/fetch_materials.sh <dir>   -> <dir>/ocrtoc_materials_mujoco/
set -euo pipefail
DEST=${1:?usage: fetch_materials.sh <dir>}
mkdir -p "$DEST"
DEST=$(cd "$DEST" && pwd)
if [ -d "$DEST/ocrtoc_materials_mujoco/scenes" ]; then
    echo "materials already present in $DEST/ocrtoc_materials_mujoco"
    exit 0
fi
FILE_ID=1gHRQP4H34DsoKCXlOLB-c7AiAu27JNqm
docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp -e NVIDIA_VISIBLE_DEVICES=void \
    -v "$DEST":/dl -w /dl python:3.10-slim sh -c \
    "pip install -q --no-cache-dir gdown && python -m gdown 'https://drive.google.com/uc?id=$FILE_ID' -O /dl/ocrtoc_materials_mujoco.zip && python -m zipfile -e /dl/ocrtoc_materials_mujoco.zip /dl && rm /dl/ocrtoc_materials_mujoco.zip"
ls "$DEST/ocrtoc_materials_mujoco"
