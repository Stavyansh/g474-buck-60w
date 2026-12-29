# copper.py BOARD : resistance of each 10 A path from the real copper and vias at 20 C, and the loss at 80 C
from board import *
import numpy as np, scipy.sparse as sp, scipy.sparse.linalg as sl, shapely
bb=b.GetBoardEdgesBoundingBox(); H=.125; nx,ny=round(bb.GetWidth()/1e6/H),round(bb.GetHeight()/1e6/H); X,Y=np.meshgrid((np.arange(nx)+.5)*H,(np.arange(ny)+.5)*H)
L=list(LAY); RHO=1.72e-8; GS=35e-6/RHO; zl=[0,.155e-3,1.355e-3,1.51e-3]
def solve(net,src,dst):
    full=[i for i in items if i[2]==net]; ids=-np.ones((4,ny,nx),int); n=0
    for k,l in enumerate(L):
        gs=[i[4] for i in full if i[3]==l]
        if not gs: continue
        g=unary_union(gs); shapely.prepare(g); m=shapely.contains_xy(g,X,Y); ids[k][m]=np.arange(n,n+m.sum()); n+=m.sum()
    lab=np.zeros(n,int)
    for t,ns in((1,src),(2,dst)):
        for i in full:
            if i[0]=='pad' and i[1] in ns: k=L.index(i[3]); a=ids[k][shapely.contains_xy(i[4],X,Y)]; lab[a[a>=0]]=t
    R=[];C=[];V=[]
    def link(p,q,g):
        k=(p>=0)&(q>=0); p,q=p[k],q[k]; R.extend([p,q,p,q]);C.extend([p,q,q,p]);v=np.full(p.shape,float(g));V.extend([v,v,-v,-v])
    for k in range(4): a=ids[k]; link(a[:,:-1].ravel(),a[:,1:].ravel(),GS); link(a[:-1].ravel(),a[1:].ravel(),GS)
    vs=[]
    def barrel(x,y,d):
        i,j=int(x/H),int(y/H); c=[(k,ids[k][j,i]) for k in range(4)]   # annulus cell beside the wall
        if any(q<0 for _,q in c): 
            for di,dj in((1,0),(-1,0),(0,1),(0,-1),(2,0),(-2,0),(0,2),(0,-2)):
                c=[(k,ids[k][min(ny-1,j+dj),min(nx-1,i+di)]) if q<0 else (k,q) for k,q in c]
        c=[(k,q) for k,q in c if q>=0]
        for (k1,p),(k2,q) in zip(c,c[1:]):
            g=math.pi*d*1e-3*20e-6/RHO/(zl[k2]-zl[k1]); link(np.array([p]),np.array([q]),g); vs.append((p,q,g,round(x,1),round(y,1)))
    for i in full:
        if i[0]=='via' and i[3]=='F.Cu': barrel(*i[1],.35)
        if i[0]=='pad' and i[3]=='F.Cu' and i[5].GetDrillSizeX()>0: p=i[5].GetPosition(); barrel(T(p.x,100)+0,T(p.y,60),i[5].GetDrillSizeX()/1e6)
    M=sp.coo_matrix((np.concatenate(V),(np.concatenate(R),np.concatenate(C))),shape=(n,n)).tocsr()
    nc,cc=sp.csgraph.connected_components(M,directed=False); ok=np.isin(cc,np.unique(cc[lab==1])); fr=ok&(lab==0); v=np.zeros(n); v[lab==1]=1
    A=M[fr][:,fr]; v[fr]=sl.splu(A.tocsc()).solve(-(M[fr]@v)); I=(M@v)[lab==1].sum()
    vi=sorted(((abs(v[p]-v[q])*g/I,x,y) for p,q,g,x,y in vs),reverse=True)[:2]
    return 1/I,vi
P=lambda r,*n:[f'{r}.{k}' for k in n]
paths=[('J1 to fuse','/Power stage/VIN_RAW',P('J1',1),P('F1',1),'in'),('fuse to L1','/Controller/VIN',P('F1',2),P('L1',1),'in'),('L1 to Q1','/Power stage/VBRIDGE',P('L1',2),P('Q1',5),'in'),('Q1 to L2','/Power stage/SW',P('Q1',1,2,3),P('L2',1),'hs'),('Q2 to L2','/Power stage/SW',P('Q2',5),P('L2',1),'ls'),('L2 to shunt','/Power stage/IL_P',P('L2',2),P('R11',1),'out'),('shunt to J2','/Power stage/VOUT',P('R11',2),P('J2',1),'out'),('ground J2 to Q2','GND',P('J2',2),P('Q2',1,2,3),'ls'),('ground J2 to input caps','GND',P('J2',2),P('C2',2)+P('C3',2)+P('C4',2)+P('C5',2),'hs'),('ground J1 to input caps','GND',P('J1',2),P('C2',2)+P('C3',2)+P('C4',2)+P('C5',2),'in')]
res={}
for nm,net,s,d,k in paths:
    r,vi=solve(net,s,d); res[nm]=(r*1e3,k); print(f'  {nm:26s} {r*1e3:6.3f} mohm   busiest vias carry {[f"{100*q[0]:.0f}% at {q[1]},{q[2]}" for q in vi]}')
for vi_,vo,io in((24,5,10),(28,5,10),(24,12,5),(18,12,5)):
    D=vo/vi_; w=dict(out=io*io,hs=io*io*D,ls=io*io*(1-D)); w['in']=(D*io)**2
    print(f'  {vi_}->{vo} V {io} A: copper loss {sum(r*w[k] for r,k in res.values())*1.24:.0f} mW at 80 C')
