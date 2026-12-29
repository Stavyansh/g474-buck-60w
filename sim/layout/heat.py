# AIR=10 heat.py BOARD [x0,y0,x1,y1,h] : temperature rise of the main parts and the current at which the 95 C trip acts.
# 4-layer copper and FR4 heat grid; AIR = W/m2K per side (10 still air, 25 fan); optional heatsink box on the back in mm
from board import *
import os
import sys,os,numpy as np, scipy.sparse as sp, scipy.sparse.linalg as sl, shapely
bb=b.GetBoardEdgesBoundingBox(); H=0.25; nx,ny=round(bb.GetWidth()/1e6/H),round(bb.GetHeight()/1e6/H); X,Y=np.meshgrid((np.arange(nx)+.5)*H,(np.arange(ny)+.5)*H)
N=nx*ny; ids=np.arange(4*N).reshape(4,ny,nx); L=list(LAY)
netg={}
R=[];C=[];V=[]
def link(p,q,g):
    g=np.broadcast_to(g,p.shape); R.extend([p,q,p,q]);C.extend([p,q,q,p]);V.extend([g,g,-g,-g])
k_cu=390*35e-6
lab=[]
for li,l in enumerate(L):
    lm=np.zeros((ny,nx),int)
    for ni,net in enumerate(sorted(set(i[2] for i in items if i[3]==l)),1):
        g=unary_union([i[4] for i in items if i[2]==net and i[3]==l]); shapely.prepare(g); lm[shapely.contains_xy(g,X,Y)]=ni
    if os.environ.get('LAYERS')=='2' and li in(1,2): lm=lm*0   # 2-layer board: no inner copper
    lab.append(lm)
    a=ids[li]; kd=0.8*(1.51e-3/4)
    for p,q,lp,lq in((a[:,:-1],a[:,1:],lm[:,:-1],lm[:,1:]),(a[:-1],a[1:],lm[:-1],lm[1:])):
        link(p.ravel(),q.ravel(),np.where((lp>0)&(lp==lq),k_cu,0).ravel()+kd)
A=(H*1e-3)**2
for a,b_,d in((0,1,.12e-3),(1,2,1.165e-3),(2,3,.12e-3)): link(ids[a].ravel(),ids[b_].ravel(),0.35*A/d)
for t in b.GetTracks():
    if t.Type()==pcbnew.PCB_VIA_T:
        x,y=T(t.GetPosition().x,100),T(t.GetPosition().y,60); i,j=int(x/H),int(y/H); ac=math.pi*.35e-3*20e-6
        for a,b_,d in((0,1,.155e-3),(1,2,1.2e-3),(2,3,.155e-3)): link(ids[a,j:j+1,i],ids[b_,j:j+1,i],390*ac/d)
for h in (float(os.environ.get('AIR','10')),):
    M=sp.coo_matrix((np.concatenate(V),(np.concatenate(R),np.concatenate(C))),shape=(4*N,4*N)).tocsr()
    d=np.zeros(4*N); d[ids[0].ravel()]=h*A; hb=np.full((ny,nx),float(h)); 
    if len(sys.argv)>2: HS=[float(q) for q in sys.argv[2].split(',')]; hb[(X>HS[0])&(X<HS[2])&(Y>HS[1])&(Y<HS[3])]=HS[4]
    d[ids[3].ravel()]=(hb*A).ravel(); M=M+sp.diags(d)
    lu=sl.splu(M.tocsc(),permc_spec='MMD_AT_PLUS_A',options=dict(SymmetricMode=True)); un={}
    G=dict(HS=['Q1.5'],LS=['Q2.5'],IND=['L2.1','L2.2'],SH=['R11.1','R11.2'],SN=['R7.1','R7.2'],LDO=['U4.2'],REG=['U3.2'],DRV=['U1.11'])
    cl={}
    def cells(n):
        ly=0 if any(i[0]=='pad' and i[1]==n and i[3]=='F.Cu' for i in items) else 3
        g=unary_union([i[4] for i in items if i[0]=='pad' and i[1]==n and i[3]==L[ly]]); return ids[ly][shapely.contains_xy(g,X,Y)]
    for k,ns in G.items():
        q=np.zeros(4*N)
        for n in ns: c=cells(n); q[c]+=1/len(ns)/len(c)
        un[k]=lu.solve(q)
    def at(v,r):
        f=b.FindFootprintByReference(r); p=f.GetPosition(); return v[ids[3 if f.IsFlipped() else 0][min(ny-1,int((pcbnew.ToMM(p.y)-60)/H)),min(nx-1,int((pcbnew.ToMM(p.x)-100)/H))]]
    import io,contextlib
    with contextlib.redirect_stdout(io.StringIO()): sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))+'/..'); import power_budget as pb
    out=[]
    for vi,vo in((18,5),(24,5),(28,5),(18,12),(24,12),(28,12)):
        amps=[x/4 for x in range(4,41)]; T1=[];row={}
        for io_ in amps:
            hs,ls,ind,sh=pb.pt(vi,vo,io_,8.4e-3)[4:8]; w=dict(HS=hs,LS=ls,IND=ind,SH=sh,SN=.58*(vi/28)**2,LDO=.3,REG=.15,DRV=.1)
            v=sum(un[k]*x for k,x in w.items()); T1.append(at(v,'TH1'))
            if io_ in(5,10): row[io_]=dict(loss=round(sum(w.values()),1),Q1=round(v[cells('Q1.5')].mean()),Q2=round(v[cells('Q2.5')].mean()),TH1=round(T1[-1]),L2=round(at(v,'L2')),cap=round(max(at(v,c) for c in('C1','C14','C15','C16','C17'))),MCU=round(at(v,'U6')))
        lim=[float(np.interp(95-ta,T1,amps)) for ta in(25,30,40,50)]
        print(f'  {vi}->{vo}: amps to the 95 C trip at 25/30/40/50 C room',[round(min(x,60/vo,10),1) for x in lim],row if vo==5 else row.get(5))
    print('  board mean rise per W of Q1 loss',round(float(un['HS'].mean()),1),'| Q1 pad rise per W',round(float(un['HS'][cells('Q1.5')].mean()),1))
