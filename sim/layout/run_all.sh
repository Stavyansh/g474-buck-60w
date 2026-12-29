#!/bin/sh
# Every layout analysis of the board in ../../hardware, results in results/. About 2 minutes, 16 threads. Needs KiCad's Python (pcbnew),
# shapely, numpy, scipy, gcc and ngspice.
set -e
cd "$(dirname "$0")"; mkdir -p work results; export OMP_NUM_THREADS=1
B=$(ls ../../hardware/*.kicad_pcb); case $B in *mini*) S=12.6,19.4,37.6,44.1,60;; *) S=21.5,32.5,46.5,57.5,60;; esac
gcc -O3 -march=native -ffast-math -shared -fPIC cg.c -o work/cg.so
P="python3 -W ignore"; q() { grep -v "Debug\|assert" || true; }
$P wave.py > results/edges.txt 2>work/wave.err & 
for s in sw body vb; do $P field.py $B $s 0.5 results/field_$s.json 2>work/$s.err | q > work/$s.log & done
OMP_NUM_THREADS=3 $P ground.py $B 1.5 results/ground.json 2>work/ground.err | q > results/ground.txt &
$P copper.py $B 2>work/copper.err | q > results/copper.txt &
$P signals.py $B 2>work/signals.err | q > results/signals.txt &
wait
for a in 10 25; do AIR=$a $P heat.py $B 2>work/h$a.err | q > results/heat-$a.txt & AIR=$a $P heat.py $B $S 2>work/hs$a.err | q > results/heat-$a-heatsink.txt & done
$P noise.py results/noise.csv > results/noise.txt; wait
for f in results/*.txt results/*.json results/*.csv; do [ -s $f ] || { echo "EMPTY: $f, see work/"; exit 1; }; done; echo done
