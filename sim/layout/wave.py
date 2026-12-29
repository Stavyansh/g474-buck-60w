# one settled switching period of the real MOSFET model: switch-node voltage and current drawn from the bridge capacitors
import sys,os,pickle; H=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,H+'/..'); import run_sims as r, design as d, numpy as np
from concurrent.futures import ProcessPoolExecutor
def go(a):
    vi,vo,io=a; ton=d.duty(vi,vo,io)*d.TS; t=(r.HERE/'bridge_spikes.cir').read_text()
    t=t.replace('tran 0.2n 4.9u 0 0.2n uic','tran 0.25n 9u 4.5u 0.25n uic').replace('v(d2,s2) v(d1,s1) v(g2,s2)-0.85*i(Vm2) i(LL)','v(sw) i(LL) i(L1) v(c)')
    x=r.spice('bridge_spikes.cir',vi,vo,iout=io,files={'bridge_spikes.cir':t},LLOOP=.57e-9,RGH=d.RGH,RSN=d.RSN,CSN=d.CSN,TON=ton,VDRV=8.0,RUP=4.5,RDN=1.5,IUP=.75,IDN=1.3)
    tt=np.arange(16000)*.25e-9+4.8e-6; f=lambda k:np.interp(tt,x[0],x[k]); sw,il=f(1),f(3); return a,dict(sw=sw,i=il,iL=f(5),ton=ton)
if __name__=='__main__':
    with ProcessPoolExecutor(3) as p: o=dict(p.map(go,[(28,5,10),(24,5,10),(28,12,5)]))
    pickle.dump(o,open(H+'/work/wave.pkl','wb'))
    for a,w in o.items(): print(a,'sw max %.1f min %.1f V, bridge current max %.1f min %.1f A, ends match sw %.2f i %.2f, max dV/dt %.0f V/ns, dI/dt %.2f A/ns'%(w['sw'].max(),w['sw'].min(),w['i'].max(),w['i'].min(),w['sw'][-1]-w['sw'][0],w['i'][-1]-w['i'][0],abs(np.diff(w['sw'])).max()/.25,abs(np.diff(w['i'])).max()/.25))
