#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")"

echo "Building ros2-thermal image (ROS 2 Jazzy + PyTorch/CUDA + stress-ng)..."

docker compose build

echo "Starting container..."

docker compose up -d

echo "Container status:"
docker compose ps

echo
echo "Enter the container with:"
echo "docker exec -it ros2-thermal bash"
