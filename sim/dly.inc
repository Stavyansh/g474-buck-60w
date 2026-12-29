* One matched delay line
.subckt dly in out params: td=5u
E1 1 0 in 0 2
R1 1 2 50
T1 2 0 out 0 Z0=50 TD={td}
R2 out 0 50
.ends
