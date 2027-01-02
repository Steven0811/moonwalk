#!/bin/sh
# after chain5: 8 s controller tuned on the robots refitted to the real v21 runs, w_back free; then the hard validation of the gate
cd "$(dirname "$0")"
while pgrep -f "sh ./chain5.sh" > /dev/null; do sleep 5; done
n=d1_T8
./run.sh tools/opt_gait.py --T 8 --cands 64 --robots 16 --gens 10 --strict --imu comp --jit 1.5 --push 0.03 --seed 7 --sd 0.5 --fits runs/fit/v21_roll --init runs/opt/c1_T8/best_w0.json --out runs/opt/$n > runs/opt/$n.log 2>&1
./run.sh tools/opt_gait.py --T 8 --eval --robots 64 --cycles 3 --seed 4000 --jit 2 --push 0.04 --imu comp --fits runs/fit/v21_roll --init runs/opt/$n/best.json --out runs/opt/$n/hard > runs/opt/$n.hard.log 2>&1
