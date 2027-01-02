#!/bin/sh
# after the refit on the real v21 runs: the delivered 8 s controller on the refitted robots, with different feedback shares of the rear foot
cd "$(dirname "$0")"
while pgrep -f "tools/fit_stages.py --epoch v21" > /dev/null; do sleep 5; done
./run.sh tools/opt_gait.py --strict --T 8 --eval --wback=1,0.5,0,-0.5,-1 --robots 64 --cycles 3 --seed 3000 --push 0.02 --imu comp --fits runs/fit/v21_roll --init runs/opt/c1_T8/best.json --out runs/opt/wback_T8 > runs/opt/wback_T8.log 2>&1
