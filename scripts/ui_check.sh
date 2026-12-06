#!/usr/bin/env bash
# Browser checks of 🎮 Play in a real (headless) Chromium: the world map, the learning games, a race, the layout
# at three screen sizes, and page errors. Starts its OWN server on a spare port with the game saves in a scratch
# folder (DRONELAB_SAVE_DIR), so your app, your best times and your coins are never touched.
#
#   scripts/ui_check.sh            all checks (~3 min); screenshots in external/ui-check/shots/
#   scripts/ui_check.sh soak [M]   fly round the open world for M minutes (default 15): frame rate + server memory
#
# Needs: frontend/node_modules (playwright is a devDependency) and Chromium in external/playwright-browsers
# (PLAYWRIGHT_BROWSERS_PATH=external/playwright-browsers npx --prefix frontend playwright install chromium).
# UI_CHECK_PORT (default 5179) must be free.
set -euo pipefail
cd "$(dirname "$0")/.."
ROOT=$PWD
MODE=${1:-check}
PORT=${UI_CHECK_PORT:-5179}
WORK=$ROOT/external/ui-check
export PLAYWRIGHT_BROWSERS_PATH=$ROOT/external/playwright-browsers
export NODE_PATH=$ROOT/frontend/node_modules

[ -x .venv/bin/python ] || { echo "Missing .venv (see README Setup)."; exit 1; }
[ -d frontend/node_modules/playwright ] || { echo "Missing playwright: (cd frontend && npm install)"; exit 1; }
[ -d "$PLAYWRIGHT_BROWSERS_PATH" ] || { echo "Missing Chromium in external/playwright-browsers (see the top of this file)."; exit 1; }
if ss -ltnH "sport = :$PORT" 2>/dev/null | grep -q .; then echo "Port $PORT is busy: set UI_CHECK_PORT to a free one."; exit 1; fi
if ! command -v node >/dev/null 2>&1; then export NVM_DIR="${NVM_DIR:-$HOME/.nvm}"; [ -s "$NVM_DIR/nvm.sh" ] && . "$NVM_DIR/nvm.sh" >/dev/null; fi

mkdir -p "$WORK/shots" "$WORK/fonts"
rm -rf "$WORK/saves"; mkdir -p "$WORK/saves"
# Emoji in screenshots: WSL can borrow Windows' emoji font (read-only link). Without it, emoji are boxes: harmless.
if [ -f /mnt/c/Windows/Fonts/seguiemj.ttf ]; then
  ln -sf /mnt/c/Windows/Fonts/seguiemj.ttf "$WORK/fonts/seguiemj.ttf"
  cat > "$WORK/fonts.conf" <<CONF
<?xml version="1.0"?>
<!DOCTYPE fontconfig SYSTEM "fonts.dtd">
<fontconfig>
  <include ignore_missing="yes">/etc/fonts/fonts.conf</include>
  <dir>$WORK/fonts</dir>
  <cachedir>$WORK/fontcache</cachedir>
  <alias><family>sans-serif</family><prefer><family>DejaVu Sans</family><family>Segoe UI Emoji</family></prefer></alias>
  <alias><family>system-ui</family><prefer><family>DejaVu Sans</family><family>Segoe UI Emoji</family></prefer></alias>
</fontconfig>
CONF
  export FONTCONFIG_FILE=$WORK/fonts.conf
fi

echo "Building the frontend..."
npm --prefix frontend run build --silent >/dev/null

DRONELAB_FRONTEND_DIST=$ROOT/frontend/dist DRONELAB_SAVE_DIR=$WORK/saves \
  setsid .venv/bin/uvicorn backend.api:app --host 127.0.0.1 --port "$PORT" --log-level warning > "$WORK/server.log" 2>&1 &
SERVER=$!
trap 'kill -TERM -- "-$SERVER" 2>/dev/null || true' EXIT
for _ in $(seq 1 60); do curl -fs "http://127.0.0.1:$PORT/api/health" >/dev/null 2>&1 && break; sleep 0.5; done

export UI_URL=http://127.0.0.1:$PORT/ UI_SHOTS=$WORK/shots UI_SERVER_PID=$SERVER
if [ "$MODE" = soak ]; then
  node scripts/ui_check/soak.cjs "${2:-15}"
else
  node scripts/ui_check/play.cjs
fi
