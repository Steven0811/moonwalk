#!/bin/sh
# after chain2: (a) does a toe pad moved 3 mm forward (L) explain the 3 R slide gap? (b) 8 s controller again, strict cost, LeanFilter
cd "$(dirname "$0")"
while pgrep -f "sh ./chain[12].sh" > /dev/null; do sleep 20; done
n=c3_T8
./run.sh tools/opt_gait.py --T 8 --cands 64 --robots 16 --gens 10 --strict --imu comp --jit 1.5 --push 0.03 --seed 5 --sd 0.4 --init runs/opt/c1_T8/best.json --out runs/opt/$n > runs/opt/$n.log 2>&1
./run.sh tools/opt_gait.py --T 8 --eval --robots 64 --cycles 3 --seed 2000 --jit 2 --push 0.04 --imu comp --init runs/opt/$n/best.json --out runs/opt/$n/hard_comp > runs/opt/$n.hard_comp.log 2>&1
MOONWALK_PAD=L3_0_R0_0 ./run.sh tools/fit_stages.py --steps "2 R up,2 L up,3 L slide,3 R slide" --sets 36 --gens 5 --t-max 28 --init runs/fit/up_L3/best.json --out runs/fit/all_L3 > runs/fit/all_L3.log 2>&1
