#!/usr/bin/env bash
set -Eeuo pipefail

# Run rcal_ardupilot and ensure SIGTERM propagates properly
# When podman/kubernetes sends SIGTERM to the container, we forward it to the binary
./rcal_ardupilot &
PID=$!

# Forward SIGTERM and SIGINT to the binary
trap 'kill -TERM $PID' TERM INT
trap 'kill -INT $PID' INT

# Wait for the binary to exit
wait $PID