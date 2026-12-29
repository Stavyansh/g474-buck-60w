#include <math.h>
#include <stdlib.h>
/* Jacobi-preconditioned CG on a 7-point grid; f=1 free node. v holds the fixed potentials on entry, the solution on exit */
int cg(long nx,long ny,long nz,const double*Gx,const double*Gy,const double*Gz,const double*D,const unsigned char*f,double*v,double tol,int maxit){
 long N=nx*ny*nz,sy=nx,sz=nx*ny; double*r=calloc(N,8),*p=calloc(N,8),*q=calloc(N,8); 
 #define GX(i,j,k) Gx[(k)*ny*(nx-1)+(j)*(nx-1)+(i)]
 #define GY(i,j,k) Gy[(k)*(ny-1)*nx+(j)*nx+(i)]
 #define GZ(i,j,k) Gz[(k)*sz+(j)*nx+(i)]
 #define MV(o,x) D[n]*x[n]-GX(i,j,k)*x[n+1]-GX(i-1,j,k)*x[n-1]-GY(i,j,k)*x[n+sy]-GY(i,j-1,k)*x[n-sy]-GZ(i,j,k)*x[n+sz]-GZ(i,j,k-1)*x[n-sz]
 #define LOOP for(long k=1;k<nz-1;k++)for(long j=1;j<ny-1;j++)for(long i=1,n=k*sz+j*sy+1;i<nx-1;i++,n++)
 double rz=0,r0=0; LOOP if(f[n]){r[n]=-(MV(o,v)); p[n]=r[n]/D[n]; rz+=r[n]*p[n]; r0+=r[n]*r[n];}
 int it=0; for(;it<maxit;it++){ double pq=0; LOOP if(f[n]){q[n]=MV(o,p); pq+=p[n]*q[n];}
  double a=rz/pq,rn=0,rr=0; for(long n=0;n<N;n++) if(f[n]){v[n]+=a*p[n]; r[n]-=a*q[n]; rn+=r[n]*r[n]/D[n]; rr+=r[n]*r[n];}
  if(rr<tol*tol*r0) break; double b=rn/rz; rz=rn; for(long n=0;n<N;n++) if(f[n]) p[n]=r[n]/D[n]+b*p[n]; }
 free(r);free(p);free(q); return it;}
