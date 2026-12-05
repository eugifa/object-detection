#!/bin/sh
set -eu

CDPATH= cd -- "$(dirname -- "$0")"
if [ ! -f data/stations/metadata.yaml ]; then
    echo "Place your ROS 2 bag in data/stations/ (including metadata.yaml) before running the replay." >&2
    exit 1
fi

docker-compose up --build --exit-code-from demo demo

viewer="$PWD/artifacts/station-replay.html"
printf 'Replay saved to %s\n' "$viewer"
case "$(uname -s)" in
    Darwin) open "$viewer" ;;
    Linux)
        if [ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ] && command -v xdg-open >/dev/null 2>&1; then
            xdg-open "$viewer"
        fi
        ;;
esac
