#!/usr/bin/env bash
# Cross-platform launcher for Linux & Windows 11 (Git Bash / MSYS2 / WSL)
# Sets up an isolated Python venv, installs requirements.txt cleanly, and
# starts the ISDC-2027 Single/Dual ESP32 LoRa Monitor & Tester.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APP_SCRIPT="$SCRIPT_DIR/dual_esp32_monitor.py"
REQ_FILE="$SCRIPT_DIR/requirements.txt"

UNAME_S="$(uname -s 2>/dev/null || echo Linux)"
case "$UNAME_S" in
  MINGW*|MSYS*|CYGWIN*)
    IS_WINDOWS=1
    VENV_DIR="$SCRIPT_DIR/.venv_win"
    ;;
  *)
    IS_WINDOWS=0
    VENV_DIR="$SCRIPT_DIR/.venv"
    ;;
esac

REINSTALL=0
PASS_ARGS=()
for arg in "$@"; do
  if [ "$arg" = "--reinstall" ]; then
    REINSTALL=1
  else
    PASS_ARGS+=("$arg")
  fi
done

find_python() {
  if [ "$IS_WINDOWS" = "1" ]; then
    for cand in python py python3; do
      if command -v "$cand" >/dev/null 2>&1; then
        if [ "$cand" = "py" ]; then
          echo "py -3"
        else
          echo "$cand"
        fi
        return 0
      fi
    done
  else
    for cand in python3 python; do
      if command -v "$cand" >/dev/null 2>&1; then
        echo "$cand"
        return 0
      fi
    done
  fi
  return 1
}

PY_CMD="$(find_python || true)"
if [ -z "$PY_CMD" ]; then
  echo "[ERROR] Python 3 not found. Install Python 3.10+ (with tcl/tk for GUI)."
  exit 1
fi

if [ "$IS_WINDOWS" = "1" ]; then
  VENV_PY="$VENV_DIR/Scripts/python.exe"
else
  VENV_PY="$VENV_DIR/bin/python"
fi

if [ ! -x "$VENV_PY" ] && [ ! -f "$VENV_PY" ]; then
  echo "[SETUP] Creating Python virtual environment in $VENV_DIR ..."
  if [ "$IS_WINDOWS" = "1" ]; then
    $PY_CMD -m venv "$VENV_DIR"
  else
    $PY_CMD -m venv --system-site-packages "$VENV_DIR"
  fi
fi

if [ "$REINSTALL" = "1" ] || ! "$VENV_PY" -c "import serial" >/dev/null 2>&1; then
  echo "[SETUP] Installing pyserial..."
  "$VENV_PY" -m pip install --prefer-binary "pyserial>=3.5"
fi
if [ "$REINSTALL" = "1" ] || ( ! "$VENV_PY" -c "import esptool" >/dev/null 2>&1 && ! command -v arduino-cli >/dev/null 2>&1 ); then
  echo "[SETUP] Installing esptool wheel for standalone ESP32 flashing..."
  "$VENV_PY" -m pip install --only-binary :all: "esptool>=4.7" >/dev/null 2>&1 || true
fi

if ! command -v arduino-cli >/dev/null 2>&1; then
  echo "[NOTE] 'arduino-cli' not found in PATH — Serial monitor/verify/chat still work; install arduino-cli to use Flash buttons."
fi

exec "$VENV_PY" "$APP_SCRIPT" "${PASS_ARGS[@]}"
