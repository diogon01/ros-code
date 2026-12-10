#!/usr/bin/env bash
# Baixa o ArduCopter SITL estático oficial e confere o SHA-256 (cap. 18).
#   bash scripts/get_sitl.sh [destino]      (padrão: ~/ardupilot_sitl)
# Mesma versão e mesmo hash do porte do TCC (setup-ros2-user.sh, ramo ros2-lyrical).
# Binário Linux x86-64. O download só vira executável no caminho final depois
# que o hash confere; um arquivo já presente é conferido de novo a cada execução.
set -euo pipefail
DEST="${1:-$HOME/ardupilot_sitl}"
V=4.4.4
SHA=7908cdf671a0558576120680661010250a6e19dac79f8f3ff05201691aea7fff
URL="https://firmware.ardupilot.org/Copter/stable-$V/SITL_x86_64_linux_gnu/arducopter"
B="$DEST/$V/arducopter"
mkdir -p "$(dirname "$B")"
if [ ! -e "$B" ]; then
  TMP=$(mktemp "$(dirname "$B")/.arducopter.XXXXXX")
  trap 'rm -f "$TMP"' EXIT
  curl -fsSL -o "$TMP" "$URL"
  echo "$SHA  $TMP" | sha256sum -c --quiet - || { echo "hash não confere: $URL" >&2; exit 1; }
  chmod 0755 "$TMP"
  mv "$TMP" "$B"
fi
echo "$SHA  $B" | sha256sum -c -
echo "SITL_BIN=$B"
