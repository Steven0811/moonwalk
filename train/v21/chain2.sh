#!/bin/sh
# after chain1: the same controllers on a harder family (jitter x2, pelvis kicks up to 0.04 m/s), 3 cycles, 64 robots
cd "$(dirname "$0")"
while pgrep -f "sh ./chain1.sh" > /dev/null; do sleep 20; done
for T in 6 4; do
  n=c1_T$T; [ -f runs/opt/$n/best.json ] || continue
  ./run.sh tools/opt_gait.py --T $T --eval --robots 64 --cycles 3 --seed 2000 --jit 2 --push 0.04 --imu comp --init runs/opt/$n/best.json --out runs/opt/$n/hard_comp > runs/opt/$n.hard_comp.log 2>&1
done
