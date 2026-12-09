#!/bin/sh
set -eu
ROOT=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
BIN="$ROOT/dist/dialtone-robot-$(uname -s | tr '[:upper:]' '[:lower:]')-$(uname -m | sed 's/x86_64/amd64/;s/aarch64/arm64/')"
if [ -x "$BIN" ]; then
  exec "$BIN" "$@"
fi
cd "$ROOT"
exec go run . "$@"
