#!/usr/bin/env bash
# Keyboard control for the HD-1910 servo (talks to the board firmware over USB serial)
#
# Usage: ./servo.sh [serial port]        default /dev/ttyACM0
# Requires: the board is flashed with this project's firmware (src/main.cpp)
#
#   Left / Right   step counter-clockwise / clockwise
#   Up / Down      increase / decrease step size (1/5/15/45 deg)
#   number+Enter   go to angle (0-360)
#   other keys     sent to the firmware as-is (c center, t torque, m status, ? help...)
#   q              quit
#
# Note: never open this port at 1200 baud — that reboots the board into BOOTSEL mode.

set -u
PORT="${1:-/dev/ttyACM0}"

if [[ ! -e "$PORT" ]]; then
  echo "$PORT not found. Is the board connected? On WSL run in PowerShell first: usbipd attach --wsl --busid <BUSID>" >&2
  exit 1
fi
if [[ ! -r "$PORT" || ! -w "$PORT" ]]; then
  echo "No read/write permission on $PORT (your user must be in the dialout group)" >&2
  exit 1
fi

# Put the port in raw mode; -hupcl keeps DTR asserted on exit.
# min 1 time 0: block until data arrives — with min 0 (left over from other tools) cat exits immediately.
stty -F "$PORT" 115200 raw -echo -hupcl min 1 time 0 || exit 1

exec 3<>"$PORT"
cat <&3 &          # print firmware output in the background
READER=$!
OLD_STTY=$(stty -g)

cleanup() {
  kill "$READER" 2>/dev/null
  wait "$READER" 2>/dev/null
  exec 3>&-
  stty "$OLD_STTY" 2>/dev/null
  echo
  echo "Bye"
}
trap cleanup EXIT
trap 'exit 0' INT TERM

send() { printf '%s' "$1" >&3; }

stty -echo -icanon
echo "Connected to $PORT. Left/Right to move, Up/Down to change step size, q to quit"
send '?'   # ask the firmware to print help and current state

while IFS= read -rsn1 key; do
  case "$key" in
    q) break ;;
    $'\e')  # arrow keys: ESC [ A/B/C/D
      IFS= read -rsn2 -t 0.05 rest || rest=""
      case "$rest" in
        '[A') send '+' ;;
        '[B') send '-' ;;
        '[C') send 'd' ;;
        '[D') send 'a' ;;
      esac
      ;;
    '') send $'\r' ;;   # Enter
    *) send "$key" ;;
  esac
done
