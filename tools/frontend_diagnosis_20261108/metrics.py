"""Translation-only spectral diagnostics from the actual six pose columns."""
import numpy as np

def matrix(row):
 G=np.zeros((6,6))
 for i in range(6):
  for j in range(i,6):G[i,j]=G[j,i]=float(row['G%d%d'%(i,j)])
 return G

def spectrum(G,n,rtol=1e-8):
 T=G[:3,:3];B=G[:3,3:];A=G[3:,3:]
 av,U=np.linalg.eigh(A);cut=rtol*max(float(av[-1]),0.)
 inv=np.zeros(3);np.divide(1.,av,out=inv,where=av>cut)
 S=T-B@((U*inv)@U.T)@B.T;S=(S+S.T)/2
 sv,V=np.linalg.eigh(S);tv=np.linalg.eigvalsh(T)
 return {'T':tv,'S':sv,'u':V[:,0], 'rotation_rank':int((av>cut).sum()),'rtol':rtol,'normalized_T':tv/n,'normalized_S':sv/n,
         'min_eigen_gap_relative':float((sv[1]-sv[0])/max(abs(sv[-1]),1e-30)),
         'negative_S_exceeds_roundoff':bool(sv[0]<-1e-8*max(abs(tv[-1]),1.))}

def rotation(q):
 q=np.array(q,dtype=float);q=q/np.linalg.norm(q);x,y,z,w=q
 return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
