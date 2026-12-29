# ground.py BOARD GRID_MM OUT.json : currents in the ground layer (its real outline) under the switching loop and the output loop,
# and the voltage they induce between the cable grounds and in each cable pair. Partial-inductance model
import sys,json; from board import *; import numpy as np, shapely, scipy.linalg as la, scipy.sparse as sp
h=float(sys.argv[2]); mini=b.GetBoardEdgesBoundingBox().GetWidth()/1e6<80; K0=1e-7*1e-3*1e9   # nH, mm
g=unary_union([i[4] for i in items if i[2]=='GND' and i[3]=='In1.Cu']); W,H=(62,46) if mini else (90,58)
nx,ny=int(W/h),int(H/h); X,Y=np.meshgrid((np.arange(nx)+.5)*h,(np.arange(ny)+.5)*h); shapely.prepare(g); c=.2*h
on=sum(shapely.contains_xy(g,X+a,Y+d).astype(int) for a in(-c,0,c) for d in(-c,0,c))>=5
from scipy.ndimage import label
lb,_=label(on); on=lb==np.argmax(np.bincount(lb.ravel())[1:])+1
idx=-np.ones((ny,nx),int); idx[on]=np.arange(on.sum()); N=on.sum()
def F(x,y,z):
    R=np.sqrt(x*x+y*y+z*z); e=1e-12; return x*np.arcsinh(y/np.sqrt(x*x+z*z+e))+y*np.arcsinh(x/np.sqrt(y*y+z*z+e))-z*np.arctan2(x*y,z*R+e)
def rect(px,py,pz,x0,y0,x1,y1,z): # integral of dS/r over a rectangle
    dz=np.abs(pz-z); return F(x1-px,y1-py,dz)-F(x0-px,y1-py,dz)-F(x1-px,y0-py,dz)+F(x0-px,y0-py,dz)
s=(np.arange(4)+.5)/4-.5; sx,sy=[q.ravel()*h for q in np.meshgrid(s,s)]
DI,DJ=np.meshgrid(np.arange(nx+1),np.arange(ny+1)); tab=np.zeros(DI.shape)
for a,d in zip(sx,sy): tab+=rect(DI*h+a,DJ*h+d,0,-h/2,-h/2,h/2,h/2,0)/16
tab*=K0   # tile h x h carrying I: A = K0*(I/h)*integral, times length h -> K0*integral
br=[]
for ax in(0,1):
    a=idx[:,:-1] if ax==0 else idx[:-1]; d=idx[:,1:] if ax==0 else idx[1:]; k=(a>=0)&(d>=0); j,i=np.nonzero(k); br.append((a[k],d[k],(i+1)*h if ax==0 else (i+.5)*h,(j+.5)*h if ax==0 else (j+1)*h,i,j))
inv=[]; Yn=np.zeros((N,N)); AM=[]
for ax,(p,q,x,y,i,j) in enumerate(br):
    L=tab[abs(j[:,None]-j[None]),abs(i[:,None]-i[None])]; cf=la.cho_factor(L); r=np.arange(len(p)); A=sp.csr_matrix((np.r_[np.ones(len(p)),-np.ones(len(p))],(np.r_[r,r],np.r_[p,q])),shape=(len(p),N))
    Z=la.cho_solve(cf,A.toarray()); Yn+=A.T@Z; inv.append((cf,A,x,y))
def rects(px,py,pz,ax,S): # vector potential component ax (per amp) of the source strips; S=(x0,y0,x1,y1,z,axis,I/width)
    return K0*sum(rect(px,py,pz,*r_[:5])*r_[6] for r_ in S if r_[5]==ax) if any(r_[5]==ax for r_ in S) else np.zeros(np.shape(px))
def bil(x,y): # weights on the four cells around a point, so the current enters exactly where the source strip ends
    u,v=x/h-.5,y/h-.5; i,j=int(np.floor(u)),int(np.floor(v)); fu,fv=u-i,v-j; w=np.zeros(N)
    for a,d,k in((0,0,(1-fu)*(1-fv)),(1,0,fu*(1-fv)),(0,1,(1-fu)*fv),(1,1,fu*fv)):
        n=idx[min(j+d,ny-1),min(i+a,nx-1)] if k>1e-9 else 0
        if n<0: q=np.argmin((X[on]-x)**2+(Y[on]-y)**2); print('   note: point',round(x,1),round(y,1),'touches a gap'); w[:]=0; w[q]=1; return w
        w[n]+=k
    return w
def spread(x0,x1,y): return sum(bil(v,y) for v in np.linspace(x0,x1,11)[1::2])/5
def solve(S,inj): # inj: current entering the plane from above, per node
    rhs=inj.copy(); E=[]
    for ax,(cf,A,x,y) in enumerate(inv):
        e=np.mean([rects(x+a,y+d,0,ax,S) for a,d in zip(sx,sy)],0)*h; E.append(la.cho_solve(cf,e)); rhs+=A.T@E[-1]
    ph=np.zeros(N); ph[1:]=la.solve(Yn[1:,1:],rhs[1:],assume_a='pos'); I=[la.cho_solve(cf,A@ph)-E[ax] for ax,(cf,A,x,y) in enumerate(inv)]
    def At(px,py,pz,ax):
        cf,A,x,y=inv[ax]; px,py,pz=np.broadcast_arrays(*np.atleast_1d(px,py,pz)); o=rects(px,py,pz,ax,S)
        return o+np.array([K0*(rect(u,v,w,x-h/2,y-h/2,x+h/2,y+h/2,0)*I[ax]/h).sum() for u,v,w in zip(px.astype(float),py.astype(float),pz.astype(float))])
    return ph,At
def line(At,pts):
    t=0
    for (x0,y0,z0),(x1,y1,z1) in zip(pts,pts[1:]):
        for ax,d in((0,x1-x0),(1,y1-y0)):
            if abs(d)>1e-9:
                ln=math.dist((x0,y0),(x1,y1)); n=max(2,min(160,int(ln/.6))); u=(np.arange(n)+.5)/n
                if ln>150: u=u**3; w=np.diff(np.concatenate([[0],(u[1:]+u[:-1])/2,[1]]))   # finer close to the board
                else: w=np.full(n,1/n)
                t+=(At(x0+u*(x1-x0),y0+u*(y1-y0),z0+u*(z1-z0),ax)*w).sum()*d
    return t
z=.155; cx,yc,yg,q1,q2,sw,il,r2=(26.0,43.2,24.1,(33.0,37.6),(25.6,30.2),(30.2,29.7),41.3,51.5) if mini else (34.0,54.5,35.5,(44.3,48.9),(36.9,41.5),(39.1,41.0),50.2,59.5)
def hot(zf): # current runs from the capacitors (large y) to Q2 ground (small y)
    ys=[yc,q1[1],q1[0],q2[1],q2[0],yg]; zz=[z,zf,z,zf,z]; return [(cx-2.5,y1,cx+2.5,y0,k,1,-1/5) for y0,y1,k in zip(ys,ys[1:],zz)]
caps=[(45.3+4.5,16.5)] if mini else [(65.3,38.0)]
def out(): # switch node, inductor (3 mm up), shunt, then down into the plane near the output capacitors
    x0,y0=cx,sw[1]; return [(x0-2.5,yg,x0+2.5,y0,z,1,1/5),(x0,y0-2.5,sw[0],y0+2.5,z,0,1/5),(sw[0],y0-4,il,y0+4,3.0,0,1/8),(il,y0-3,r2,y0+3,z,0,1/6)]
J=dict(in_v=(6.0,30.4 if mini else 40.0),in_g=(6.0,35.5 if mini else 45.1),out_v=(46.9,40.0) if mini else (84.1,45.0),out_g=(52.0,40.0) if mini else (84.1,39.9)); od=(0,1) if mini else (1,0); F1=(7.8,10.6,25.6) if mini else (7.8,10.6,34.9); L1=(6.5,24.0,-1.39) if mini else (13.4,39.5,z)
res={}
for nm,S,a,bk in(('hot loop',hot(z),(cx,yg),(cx,yc)),('hot loop, MOSFET leads 0.6 mm up',hot(.6),(cx,yg),(cx,yc)),('output loop',out(),(r2,sw[1],1),(cx,yg))):
    inj=(spread(a[0]-2.5,a[0]+2.5,a[1]) if len(a)==2 else sum(bil(a[0],a[1]+v) for v in(-2,-1,0,1,2))/5)-spread(bk[0]-2.5,bk[0]+2.5,bk[1]); a=a[:2]; ph,At=solve(S,inj); f=lambda p:bil(*p)@ph
    self_=line(At,[(cx,yc,z*.999),(cx,yg,z*.999)]) if nm.startswith('hot') else line(At,[(cx,yg,z),(cx,sw[1],z),(*sw,z),(*sw,3.0),(il,sw[1],3.0),(il,sw[1],z),(r2,sw[1],z)]); Lloop=self_+(f(a)-f(bk)) if 0 else self_-(-(f(a)-f(bk)))
    far=1000.; cab=lambda t,d:[(*J[t],z),(*J[t],5.0),(J[t][0]+d[0]*far,J[t][1]+d[1]*far,5.0)]
    ci=line(At,cab('in_g',(-1,0))); co=line(At,cab('out_g',od)); cm=(f(J['in_g'])-f(J['out_g']))+co-ci if 0 else (co-ci)-(-(f(J['out_g'])-f(J['in_g'])))*-1
    vin=line(At,[(*L1,),(L1[0],L1[1],z),(F1[1],F1[2],z),(F1[0],F1[2],z),(*J['in_v'],z)]+cab('in_v',(-1,0))[1:])-ci; dmi=vin-(f(L1[:2])-f(J['in_g']))
    vo=line(At,[(r2,sw[1],z)]+cab('out_v',od))-co; dmo=vo-(f((r2,sw[1]))-f(J['out_g']))
    res[nm]=dict(loop=Lloop,cm=cm,plane=f(J['in_g'])-f(J['out_g']),cab_in=ci,cab_out=co,dm_in=dmi,dm_out=dmo); print(f'  {nm:34s} loop {Lloop:6.3f} nH; between the cable grounds {cm*1e3:8.2f} pH (plane {1e3*(f(J["in_g"])-f(J["out_g"])):.2f}, along in/out cable {ci*1e3:.2f}/{co*1e3:.2f}); into input pair {dmi*1e3:7.2f} pH; into output pair {dmo*1e3:7.2f} pH')
json.dump(res,open(sys.argv[3],'w'))
