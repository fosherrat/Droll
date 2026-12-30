"""Per-zone optics of a VL53L5CX-like flash ToF sensor behind the shell.
T[8,8] two-way open fraction to a far wall; G[8,8] near-strut return / (rho), same units as wall 1/d^2 [1/m^2]; D near range [m]"""
import numpy as np,sys
from geom import *
from multiprocessing import Pool
R=140.
def illum(ax,el): # emitter: flat over 45 deg, soft edge, 1% skirt (ASSUMPTION)
    return np.exp(-(np.abs(ax)/25)**8-(np.abs(el)/25)**8)*.99+.01*((np.abs(ax)<60)&(np.abs(el)<60))
SUB=6;zc=(np.arange(8)-3.5)*5.625
sub=((np.arange(SUB)+.5)/SUB-.5)*5.625
az=(zc[:,None]+sub).ravel();el=az.copy()          # 48 x 48 rays
AZ,EL=np.meshgrid(np.radians(az),np.radians(el))  # [el,az]
DIR=np.stack([np.cos(EL)*np.cos(AZ),np.cos(EL)*np.sin(AZ),np.sin(EL)],-1).reshape(-1,3)
def one(S,Q,stand,base,rng,ap=.5):
    """sensor at radius R-stand looking along +x of body; Q rotates body->shell"""
    n=len(DIR);o=np.array([R-stand,0,0]);tx=o+[0,base/2,0];rx=o-[0,base/2,0]
    a=rng.uniform(0,2*np.pi,n);r=ap*np.sqrt(rng.uniform(0,1,n));j=np.stack([0*a,r*np.cos(a),r*np.sin(a)],1)
    a2=rng.uniform(0,2*np.pi,n);r2=ap*np.sqrt(rng.uniform(0,1,n));j2=np.stack([0*a,r2*np.cos(a2),r2*np.sin(a2)],1)
    q=lambda x:(x@Q.T).astype(np.float32)
    O=q(rx+j);D=q(DIR);h=S.run(O,D,output=True);hit=h['primID']>=0
    ht=S.run(q(tx+j2),D)>=0
    T=(~hit&~ht).astype(float)
    g=np.zeros(n);dd=np.zeros(n)
    k=np.where(hit)[0]
    if len(k):
        tf=h['tfar'][k];p=(rx+j)[k]+DIR[k]*tf[:,None];N=h['Ng'][k]@Q;N/=np.linalg.norm(N,axis=1)[:,None]
        N*=-np.sign((N*DIR[k]).sum(1))[:,None]
        L=(tx+j2)[k]-p;d=np.linalg.norm(L,axis=1);L/=d[:,None];c=np.clip((N*L).sum(1),0,1)
        st=p+N*.02;sh=S.run(q(st),q(L),dists=(d-.1).astype(np.float32))
        vis=sh<0
        u=-L;I=illum(np.degrees(np.arctan2(u[:,1],u[:,0])),np.degrees(np.arcsin(np.clip(u[:,2],-1,1))))
        g[k]=I*c*vis/(d/1000)**2;dd[k]=(d+tf)/2000
    z=lambda x:x.reshape(8,SUB,8,SUB).mean((1,3))
    G=z(g);return z(T),G,np.where(G>0,z(g*dd)/np.maximum(G,1e-9),0)
def rq(rng):
    q=rng.normal(size=4);w,x,y,z=q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
MESH=dict(cur=None,gen=dict(),thin=dict(w=1.0),big=dict(nu=8,w=1.6),bigthin=dict(nu=8,w=1.2),huge=dict(nu=6,w=1.2))
def job(a):
    name,stand,base,mode,P,seed=a;rng=np.random.default_rng(seed)
    if name.startswith('win'): # window sized so 45deg square FoV corners (32.5deg) + baseline clear
        rad=float(name[3:]) if len(name)>3 else stand*np.tan(np.radians(32.5))+4+2
        v,f=lattice(window=np.degrees(np.arcsin(rad/R)));mode='fixed'
    else: v,f=real() if name=='cur' else lattice(**MESH[name])
    S=scene(v,f);out=[]
    for i in range(P):
        if mode=='rand':Q=rq(rng)
        elif mode=='ring': # lock ring straight in front of the sensor, spun about its axis
            t=rng.uniform(0,2*np.pi);Q=np.array([[np.cos(t),-np.sin(t),0],[np.sin(t),np.cos(t),0],[0,0,1.]])
        else: # window, aligned to +-1 deg
            t,u=np.radians(rng.normal(0,1,2));Q=np.array([[np.cos(t),-np.sin(t),0],[np.sin(t),np.cos(t),0],[0,0,1.]])@np.array([[np.cos(u),0,-np.sin(u)],[0,1,0],[np.sin(u),0,np.cos(u)]])
        out.append(one(S,Q,stand,base,rng))
    return a,[np.array(x) for x in zip(*out)]
if __name__=='__main__':
    J=[(m,s,4.,'rand',400,1) for m in('cur','gen','thin','big','bigthin','huge') for s in(5,15,40)]
    J+=[('win',s,4.,'fixed',100,1) for s in(5,15,40)]+[('cur',s,4.,'ring',100,2) for s in(5,15,40)]
    J+=[('cur',s,2.,'rand',200,1) for s in(5,15,40)]+[(f'win{r}',40,4.,'fixed',60,1) for r in(12,16,20,24,28,32)]
    L={}
    with Pool(4) as p:
        for a,(T,G,D) in p.imap_unordered(job,J):
            k='_'.join(map(str,a[:4]));L[k+'/T']=T;L[k+'/G']=G;L[k+'/D']=D
    np.savez('lib.npz',**L)
    for a in J:
        k='_'.join(map(str,a[:4]));T,G,D=(L[k+'/'+x][:,2:6] for x in'TGD')
        print(f"{k:22s} T mean {T.mean():.2f} zones T>.98 {np.mean(T>.98):.2f} T<.1 {np.mean(T<.1):.2f} zero-near {np.mean(G==0):.2f} G median {np.median(G):.0f} mean {G.mean():.0f}  D {D[G>0].mean()*1000 if (G>0).any() else 0:.0f}mm")
