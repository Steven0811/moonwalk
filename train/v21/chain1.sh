#!/bin/sh
# 8 s -> 6 s -> 4 s per stage; each: CEM, then 3 cycles on 64 fresh robots (--seed 1000)
cd "$(dirname "$0")"; prev=""
for T in 8 6 4; do
  n=c1_T$T; g=10; [ $T = 8 ] && g=12
  ./run.sh tools/opt_gait.py --T $T --cands 64 --robots 16 --gens $g ${prev:+--init $prev --sd 0.4} --out runs/opt/$n > runs/opt/$n.log 2>&1
  prev=runs/opt/$n/best.json
  ./run.sh tools/opt_gait.py --T $T --eval --robots 64 --cycles 3 --seed 1000 --init $prev --out runs/opt/$n/eval3 > runs/opt/$n.eval.log 2>&1
done
