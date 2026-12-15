#!/usr/bin/env bash
WS="$(cd "$(dirname "$0")/.." && pwd)"; [ -f "$WS/run/marvis.pid" ] || { echo "not running"; exit 0; }
P="$(cat "$WS/run/marvis.pid")"; kill -INT -- -"$P" 2>/dev/null; for _ in $(seq 1 25); do kill -0 "$P" 2>/dev/null || break; sleep 1; done
kill -KILL -- -"$P" 2>/dev/null; rm -f "$WS/run/marvis.pid"; echo stopped
