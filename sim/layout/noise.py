# noise.py [OUT.csv] : noise spectra on the cables from the field and ground results of this board and the simulated switching edges.
# Below 30 MHz: into two 50 ohm / 50 uH measuring networks on the input wires. Above: current common to all wires, 150 ohm per cable.
import json,pickle,sys,os,numpy as np
H_=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,H_+'/..'); import design as d
W=pickle.load(open(H_+'/work/wave.pkl','rb')); N=16000; F0=250e3; j2=2j*np.pi
CAP={s:{k.split('/')[-1]:v*1e-12 for k,v in json.load(open(f'{H_}/results/field_{s}.json')).items()} for s in('sw','body','vb')}
GND=json.load(open(H_+'/results/ground.json'))
par=lambda *z:1/sum(1/x for x in z)
def run(c,m,op,body=.5,lead=True,cap_out=100e-12,lf=8e-12):
    w=W[op]; n=np.arange(1,2001); f=n*F0; s=j2*f
    V=2*np.fft.rfft(w['sw'])[n]/N; I=2*np.fft.rfft(w['i'])[n]/N; VL=V   # peak value of each harmonic
    vi=op[0]
    # --- between the two input wires: ripple left after the ceramics and the input filter, into two 50 ohm / 50 uH measuring networks
    Ls=par(s*50e-6+5,50); esl=1.2e-9
    zc=d.RC1/4+1/(s*d.cer(vi,4))+s*esl/4; zf=par(s*d.LF+d.RF,d.RDF,1/(s*lf)); zv=par(d.RC1+1/(s*d.cer(vi,1))+s*esl,d.RBULK+1/(s*d.CBULK)+s*8e-9); zo=2*Ls+s*15e-9
    H=m['hot loop, MOSFET leads 0.6 mm up' if lead else 'hot loop']; O=m['output loop']
    IL=V/(s*4.7e-6)+V*s*1/( (2*np.pi*17e6)**2*4.7e-6)   # inductor ripple plus its own winding capacitance (17 MHz self resonance, Bourns datasheet)
    vb=-I*par(zc,zf+par(zv,zo)); emf=s*(H['dm_in']*1e-9*I+O['dm_in']*1e-9*IL)
    icap=s*(V*(c['sw']['VIN_RAW']+body*c['body']['VIN_RAW'])+0)
    vdm=abs(vb*par(zv,zo)/(zf+par(zv,zo))*2*Ls/zo)+abs(emf*2*Ls/(zo+zv))+abs(icap*par(zo,zv+s*15e-9))
    # --- all wires together against the surroundings: field from the switch node and inductor, and the voltage across the ground layer
    ie=s*V*(c['sw']['EARTH']+body*c['body']['EARTH']); vm=s*(H['cm']*1e-9*I+O['cm']*1e-9*IL)
    Zi=Ls/2; Zo=1/(s*cap_out); Zo=np.where(f>30e6,150,Zo); Zi=np.where(f>30e6,150,Zi)
    icm=abs(ie*Zo/(Zi+Zo))+abs(vm/(Zi+Zo)); vcm=icm*abs(Ls)/2
    q=lambda x:20*np.log10(np.maximum(abs(x),1e-12)/np.sqrt(2)/1e-6)
    return f,q(vdm/2+vcm),q(vdm/2),q(vcm),q(icm),q(ie),q(vm)
lim=lambda f:np.where(f<.5e6,56-10*np.log10(f/.15e6)/np.log10(.5/.15),np.where(f<5e6,46,50))
if __name__=='__main__':
    rows=[]
    for op in W:
        f,tot,dm,cm,ic,ie,vm=run(CAP,GND,op); k=f<30e6; mg=(tot-lim(f))[k]; a=int(np.argmax(mg)); r=(f>=30e6)&(f<=75e6); E=1.257e-6*10**(ic/20)*1e-6*f/10
        print(f'{op[0]} V to {op[1]} V, {op[2]} A: input cable {tot[a]:.0f} dBuV at {f[a]/1e6:.2f} MHz, {mg[a]:+.0f} dB to the CISPR 32 class B average limit; cable current at 30 MHz {10**(ic[119]/20):.1f} uA; field at 10 m, 30-75 MHz, up to {20*np.log10(E[r].max()/1e-6):.0f} dBuV/m')
        rows+=[(op[0],op[1],op[2],f[i]/1e6,round(tot[i],1),round(dm[i],1),round(cm[i],1),round(ic[i],1)) for i in range(len(f)) if f[i]<=300e6]
    if len(sys.argv)>1:
        with open(sys.argv[1],'w') as o:
            o.write('vin_V,vout_V,iout_A,freq_MHz,input_cable_dBuV,between_wires_dBuV,common_dBuV,cable_current_dBuA\n'); [o.write(','.join(map(str,r))+'\n') for r in rows]
