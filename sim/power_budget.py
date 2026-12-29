# First-pass hand-calc losses. Datasheet maxima where given; hot Rds factor and edge time are estimates.
from math import sqrt
F=250e3; L=4.7e-6; RSH=5e-3
RDS=4.4e-3*1.5      # SiR186LDP max @10V, x1.5 for hot junction + 8 V drive (estimate)
TSW=30e-9           # each edge, weak ~0.7 A driver (estimate)
CSN=3.0e-9          # snubber capacitor
LFR=15.2e-3         # input filter inductor resistance, max
QOSS,QG,TD,VF=28.3e-9,31.5e-9,100e-9,0.8
def pt(vi,vo,io,dcr):
    po=vo*io; d=vo/vi; dI=vo*(1-d)/(L*F); irms2=io*io+dI*dI/12
    hs=irms2*d*RDS+0.5*vi*io*2*TSW*F
    ls=irms2*(1-d)*RDS+VF*io*2*TD*F
    ind=irms2*dcr; sh=irms2*RSH
    oth=QOSS*vi*F+2*QG*8*F+0.5+CSN*vi*vi*F+(po/vi/0.92)**2*LFR   # Coss, gate, housekeeping, snubber, input filter
    p=hs+ls+ind+sh+oth
    icin=sqrt(d*((1-d)*io*io+dI*dI/12))
    return d,dI,io+dI/2,icin,hs,ls,ind,sh,oth,p,100*po/(po+p),po/vi/(po/(po+p))
for nm,dcr in (('Bourns SRP1265A-4R7M, 8.4 mohm max',8.4e-3),):
    print(nm); print(' Vin  Vo   Io |  D    dI   Ipk  Icin |  HS   LS   IND  SHNT oth | Ptot  eff%  Iin')
    for vi in (18,24,28):
        for vo,io in ((3.3,10),(5,10),(6,10),(12,5)):
            r=pt(vi,vo,io,dcr); print(f'{vi:4} {vo:4} {io:4} | {r[0]:.2f} {r[1]:5.2f} {r[2]:5.2f} {r[3]:5.2f} | '+' '.join(f'{x:4.2f}' for x in r[4:9])+f' | {r[9]:4.2f} {r[10]:5.1f} {r[11]:5.2f}')
# worst-case ripple with L -20% tol and -15% saturation
Lw=L*.8*.85; print('dI worst 28->12, L low:',round(12*(1-12/28)/(Lw*F),2),'A; Ipk 5V/10A L low:',round(10+5*(1-5/28)/(Lw*F)/2,2))
print('min on-time 3.3/28:',round(3.3/28/F*1e9),'ns')
# current sense: 20 V/V, 5 mohm, 0.5 V offset (3.3 V x 100/660), from 0.1 V above ground up to the 2.9 V ADC reference
G=20*RSH; V0=3.3*100/660
print('sense mV/A at ADC:',G*1e3,' range',round((0.1-V0)/G,1),'to',round((2.9-V0)/G,1),'A; 16 A trip at',round(V0+16*G,2),'V')
