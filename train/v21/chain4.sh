#!/bin/sh
# after chain3: 6 s then 4 s again with the strict cost and LeanFilter; each: CEM, then the hard validation
cd "$(dirname "$0")"
while pgrep -f "sh ./chain[123].sh" > /dev/null; do sleep 20; done
for T in 6 4; do
  n=c3_T$T
  ./run.sh tools/opt_gait.py --T $T --cands 64 --robots 16 --gens 10 --strict --imu comp --jit 1.5 --push 0.03 --seed 5 --sd 0.4 --init runs/opt/c1_T$T/best.json --out runs/opt/$n > runs/opt/$n.log 2>&1
  ./run.sh tools/opt_gait.py --T $T --eval --robots 64 --cycles 3 --seed 2000 --jit 2 --push 0.04 --imu comp --init runs/opt/$n/best.json --out runs/opt/$n/hard_comp > runs/opt/$n.hard_comp.log 2>&1
done
