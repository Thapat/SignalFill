#!/bin/bash
# Starts SignalFill. It uses its own Python environment, so nothing else on the Mac changes.
cd "$(dirname "$0")" || exit 1
ENV="$HOME/.signalfill"
TK='import sys, tkinter; sys.exit(tkinter.TkVersion < 8.6)'
if ! "$ENV/bin/python" -c "$TK" 2>/dev/null; then
  if ! python3 -c "$TK" 2>/dev/null; then
    echo "Install Python 3 from python.org first, then start this file again."; exit 1
  fi
  python3 -m venv --clear "$ENV" || exit 1
fi
if ! "$ENV/bin/python" -c "import serial, pynput" 2>/dev/null; then
  echo "Installing two small packages. This happens only once."
  "$ENV/bin/python" -m pip install --quiet --disable-pip-version-check pyserial pynput || exit 1
fi
exec "$ENV/bin/python" signalfill.py
