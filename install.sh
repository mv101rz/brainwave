#!/bin/bash
# Runs ON THE PI (deploy.ps1 calls it): checks the code, uploads the sketch to the Arduino
# and makes everything start by itself when the Pi gets power.
set -e
cd "$(dirname "$0")"
OLD=~/brainwave-ball-sorter/pi

echo "== checking libraries and the trained model"
python3 -c "import serial, ball_sorter as b; b.load_models(); assert b._net is not None, 'trained model not loaded'; print('OK')"
command -v v4l2-ctl >/dev/null || echo "WARNING: v4l2-ctl is missing (sudo apt install v4l-utils) - camera exposure stays automatic"

# keep the belt area that was set on the live page
if [ ! -f roi.json ] && [ -f "$OLD/roi.json" ]; then cp "$OLD/roi.json" . && echo "belt area copied from the old folder"; fi

echo "== stopping the old program"
sudo systemctl stop ball_sorter 2>/dev/null || true

echo "== Arduino"
if ls /dev/ttyACM* /dev/ttyUSB* >/dev/null 2>&1; then
  python3 flash_uno.py ../arduino/ball_sorter.hex ../arduino/before_restart_configure.hex \
    || echo "WARNING: the Arduino was NOT updated - upload ball_sorter.ino with the Arduino IDE"
else
  echo "WARNING: no Arduino on USB - upload ball_sorter.ino with the Arduino IDE"
fi

echo "== automatic start"
[ -f /etc/systemd/system/ball_sorter.service ] && [ ! -f ~/ball_sorter.service.old ] && cp /etc/systemd/system/ball_sorter.service ~/ball_sorter.service.old
sudo cp ball_sorter.service /etc/systemd/system/ball_sorter.service
sudo systemctl daemon-reload
sudo systemctl enable ball_sorter
sudo systemctl restart ball_sorter
sync
sleep 20
echo "== log"
journalctl -u ball_sorter --no-pager -o cat -n 25
