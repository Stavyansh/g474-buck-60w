# field.py BOARD sw|body|vb STEP_MM OUT.json : stray capacitance from the switch node, the inductor body or the bridge supply
# to every net and to the surroundings. 3D electrostatic solve: real copper on 4 layers, large parts as blocks, 100 mm of cable, earth 0.4 m away
import sys,os,json,time; sys.argv,A=[sys.argv[0],sys.argv[1]],sys.argv
from board import *; import numpy as np, shapely
SRC,ST=A[2],float(A[3]); bb=b.GetBoardEdgesBoundingBox(); W,HH=bb.GetWidth()/1e6,bb.GetHeight()/1e6; W,HH=round(W),round(HH)
def grade(a,d,lim,r=1.45):
    o=[a]; s=d
    while abs(o[-1]-a)<lim: s*=r; o.append(o[-1]+(s if lim>0 else s))
    return o[1:]
ax=lambda n:np.array([-v for v in grade(1,ST,400)][::-1]+list(np.arange(-1,n+1+1e-6,ST))+[v for v in grade(n+1,ST,400)])
xs,ys=ax(W),ax(HH); up=[.25,.5,1,1.5,2,3,4,5,6,6.8,8,10,12]; T0=1.51
zs=np.array(sorted([-v for v in up+grade(12,2,400,1.6)]+[0,.12,.45,.95,1.39,T0]+[T0+v for v in up+grade(12,2,400,1.6)]))
nx,ny,nz=len(xs),len(ys),len(zs); X,Y=np.meshgrid(xs,ys); lab=np.zeros((nz,ny,nx),np.int32); names=['','EARTH']
def nid(n):
    if n not in names: names.append(n)
    return names.index(n)
lab[0]=lab[-1]=1; lab[:,0]=lab[:,-1]=1; lab[:,:,0]=lab[:,:,-1]=1
thin=[]; zi={'F.Cu':T0,'In1.Cu':1.39,'In2.Cu':.12,'B.Cu':0}
for l,z in zi.items():
    k=int(np.argmin(abs(zs-z)))
    for net in sorted({i[2] for i in items if i[3]==l and i[2]}):
        g=unary_union([i[4] for i in items if i[2]==net and i[3]==l]); shapely.prepare(g); m=shapely.contains_xy(g,X,Y); lab[k][m]=nid(net); tr=[i for i in items if i[2]==net and i[3]==l and i[0]=='trk']
        if tr: g=unary_union([i[4].buffer(max(0,(ST*1.01-i[5].GetWidth()/1e6)/2)) for i in tr]); shapely.prepare(g); thin.append((k,nid(net),shapely.contains_xy(g,X,Y)))
for k,n,m in thin: lab[k][m&(lab[k]==0)]=n
pn=lambda r,n:[q for q in b.FindFootprintByReference(r).Pads() if q.GetNumber()==str(n)][0]
xy=lambda q:(T(q.GetPosition().x,100),T(q.GetPosition().y,60))
def block(x0,y0,x1,y1,h0,h1,net,flip=False):
    z0,z1=(-h1,-h0) if flip else (T0+h0,T0+h1); m=(X>=x0)&(X<=x1)&(Y>=y0)&(Y<=y1)
    for k in np.nonzero((zs>=z0-1e-6)&(zs<=z1+1e-6))[0]: f=m&(lab[k]==0); lab[k][f]=nid(net)
def part(r,wx,wy,h,net,h0=.25):
    f=b.FindFootprintByReference(r); p=[xy(q) for q in f.Pads()]; cx,cy=[(min(v)+max(v))/2 for v in zip(*p)]; 
    a,c=(wx,wy) if abs(p[0][0]-p[-1][0])>abs(p[0][1]-p[-1][1]) else (wy,wx); block(cx-a/2,cy-c/2,cx+a/2,cy+c/2,h0,h,net,f.IsFlipped())
part('L2',13.5,12.5,6.2,'L2BODY'); part('C1',10,10,10.4,'GND',1)
for r in('C14','C15','C16','C17'): part(r,8,8,8.9,'GND',1)
part('L3',8,8,4,'+8V'); part('L1',5.4,5.2,2,'/Controller/VIN')
for j,dr in(('J1',(-1,0)),('J2',(1,0) if W>80 else (0,1))):
    for n in(1,2):
        q=pn(j,n); x,y=xy(q); a,c=(3,2) if dr[0] else (2,3); block(x-a,y-c,x+a,y+c,.25,8,q.GetNetname())
        x2,y2=x+dr[0]*100,y+dr[1]*100; block(min(x,x2)-(0 if dr[0] else .8),min(y,y2)-(.8 if dr[0] else 0),max(x,x2)+(0 if dr[0] else .8),max(y,y2)+(.8 if dr[0] else 0),4,6,q.GetNetname())
bx=(X[:-1,:-1]>=-1e-6)&(X[:-1,:-1]<W-1e-6)&(Y[:-1,:-1]>=-1e-6)&(Y[:-1,:-1]<HH-1e-6)
eps=np.ones((nz-1,ny-1,nx-1),np.float32)
for k in range(nz-1):
    if zs[k]>=-1e-6 and zs[k+1]<=T0+1e-6: eps[k][bx]=4.3
dx,dy,dz=[np.diff(v) for v in(xs,ys,zs)]; P=np.pad(eps,1)
E=lambda a,s0,s1,s2: a[s0,s1,s2]
wz=np.pad(dz,1)/2; wy=np.pad(dy,1)/2; wx=np.pad(dx,1)/2; lo,hi=slice(None,-1),slice(1,None)
c=P[:,:,1:-1]; Gx=sum(c[a,d]*wz[a][:,None,None]*wy[d][None,:,None] for a in(lo,hi) for d in(lo,hi))/dx
c=P[:,1:-1,:]; Gy=sum(c[a,:,d]*wz[a][:,None,None]*wx[d][None,None,:] for a in(lo,hi) for d in(lo,hi))/dy[None,:,None]
c=P[1:-1]; Gz=sum(c[:,a,d]*wy[a][None,:,None]*wx[d][None,None,:] for a in(lo,hi) for d in(lo,hi))/dz[:,None,None]
Dg=np.zeros((nz,ny,nx)); 
for G,sl_ in((Gx,(slice(None),slice(None))),(Gy,(slice(None),)),(Gz,())):
    ax_=len(sl_); i0=[slice(None)]*3; i1=[slice(None)]*3; i0[ax_]=lo; i1[ax_]=hi; Dg[tuple(i0)]+=G; Dg[tuple(i1)]+=G
def mv(v):
    o=Dg*v; o[:,:,1:]-=Gx*v[:,:,:-1]; o[:,:,:-1]-=Gx*v[:,:,1:]; o[:,1:]-=Gy*v[:,:-1]; o[:,:-1]-=Gy*v[:,1:]; o[1:]-=Gz*v[:-1]; o[:-1]-=Gz*v[1:]; return o
src={'sw':'/Power stage/SW','body':'L2BODY','vb':'/Power stage/VBRIDGE'}[SRC]; free=lab==0; v=np.where(lab==nid(src),1.0,0.0)
t0=time.time(); import ctypes as ct; C=ct.CDLL(os.path.join(os.path.dirname(os.path.abspath(__file__)),'work/cg.so')); dp=ct.POINTER(ct.c_double); g=lambda a:np.ascontiguousarray(a,float)
v=g(v); a_=[g(Gx),g(Gy),g(Gz),g(Dg)]; fr=np.ascontiguousarray(free,np.uint8)
it=C.cg(ct.c_long(nx),ct.c_long(ny),ct.c_long(nz),*[q.ctypes.data_as(dp) for q in a_],fr.ctypes.data_as(ct.POINTER(ct.c_ubyte)),v.ctypes.data_as(dp),ct.c_double(2e-5),4000)
Q=np.bincount(lab.ravel(),weights=mv(v).ravel())*8.854e-3   # pF (mm grid)
o={n:-float(Q[i]) for i,n in enumerate(names) if i and i<len(Q)}; json.dump(o,open(A[4],'w'))
print(A[4],f'{nx}x{ny}x{nz}, {it} steps, {time.time()-t0:.0f} s; charge sum/total {sum(Q[1:])/max(Q):.1e}',{k.split('/')[-1]:round(x,4) for k,x in sorted(o.items(),key=lambda t:-abs(t[1]))[:9]})
