#!/usr/bin/env bash
# Training-only packages (2023 versions), kept inside this folder. Not needed to run the robot software.
set -e
cd "$(dirname "$0")/.."
PYTHONNOUSERSITE=1 python3 -m pip install --no-cache-dir --target .train_libs --extra-index-url https://download.pytorch.org/whl/cu121 \
  torch==2.1.2 torchvision==0.16.2 ultralytics==8.0.196 numpy==1.26.4 onnx==1.15.0 huggingface_hub==0.19.4
