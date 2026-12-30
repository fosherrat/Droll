import numpy as np
from scipy.spatial import cKDTree
LIB=dict(np.load('lib.npz'))
# ---- sensor (counts model). K,B: assumptions tuned so a 17% target is seen 90% of the time at 2.0 m
K=940.;B=20.;SP=.15;RHO_S=.7
SC={'opt':dict(kap=1e-4,tau=1e-5,nsat=5e7),'nom':dict(kap=1e-3,tau=1e-4,nsat=5e6),'pes':dict(kap=1e-2,tau=1e-3,nsat=5e5)}
ZA=np.radians((np.arange(8)-3.5)*5.625);ZE=ZA[2:6]
def optic(key,idx):
    if key is None:
        s=(len(idx),8,8);return np.ones(s),np.zeros(s),np.zeros(s)
    return tuple(LIB[key+'/'+x][idx] for x in'TGD')
def measure(dw,rho,TGD,sc,rng,alg,sep=.6,rmin=.15,rhos=RHO_S):
    """dw [n,4,8] true wall range (inf ok), rho same. returns d [n,4,8] nan=invalid, kind 0 none 1 wall 2 mesh 3 merged"""
    T,G,D=TGD;G4=G[:,2:6]*rhos;leak=sc['kap']*G.mean((1,2))[:,None,None]*rhos
    Dm=(G*D).sum((1,2))/np.maximum(G.sum((1,2)),1e-9);D4=np.where(G4>leak,D[:,2:6],Dm[:,None,None])
    Nn=K*(G4+leak);Nw=K*rho*T[:,2:6]/dw**2*(dw<4.0)
    A=np.exp(-(Nn+Nw)/sc['nsat'])                    # dead-time / pile-up loss seen by later photons
    # keep wall signal loss only from the near peak
    A=np.exp(-Nn/sc['nsat']);Nw_=Nw*A
    tail=sc['tau']*Nn*np.exp(-np.maximum(dw-.6,0)/.5)
    p=lambda x:rng.poisson(np.minimum(x,1e8)).astype(float)
    cw=p(Nw_+B+tail)-B-tail*rng.normal(1,.2,dw.shape) # tail removed with 20% error
    cn=p(Nn+B)-B
    okw=cw>4*np.sqrt(np.maximum(cw,0)+B+tail);okn=cn>4*np.sqrt(np.maximum(cn,0)+B)
    nz=lambda N:rng.normal(0,1,dw.shape)*np.sqrt(.012**2+SP**2/np.maximum(N,1))
    rw=np.where(np.isfinite(dw),dw,0)+nz(cw)*np.sqrt(1+(B+tail)/np.maximum(cw,1));rn=D4+rng.normal(0,.008,dw.shape)
    mer=okw&okn&((dw-D4)<sep)&(cn>.03*cw)
    rm=(np.maximum(cn,0)*D4+np.maximum(cw,0)*np.where(np.isfinite(dw),dw,0))/np.maximum(cn+cw,1)+rng.normal(0,.015,dw.shape)
    d=np.full(dw.shape,np.nan);k=np.zeros(dw.shape,int)
    if alg in('paper','near'): # one target per zone, strongest
        s=okw&(~okn|(cw>=cn));d[s]=rw[s];k[s]=1
        s=okn&(~okw|(cn>cw));d[s]=np.maximum(rn[s],0);k[s]=2
    else:                      # up to 4 targets, strongest one beyond rmin
        d[okw]=rw[okw];k[okw]=1
    d[mer]=rm[mer];k[mer]=3
    if alg!='paper':
        s=d<rmin;d[s]=np.nan;k[s]=0
    return d,k
def column(d,k): # paper: median of valid centre 4 pixels
    with np.errstate(all='ignore'):
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter('ignore');m=np.nanmedian(d*np.cos(ZE)[None,:,None],1)
    g=((k==2)).sum(1)>=np.maximum((k>0).sum(1),1)/2
    return m,g&np.isfinite(m)
# ---- maze: outer 4x4 m, inner 2x2 m block (ASSUMPTION: paper gives only the shape we know)
def box(a):return [((-a,-a),(a,-a)),((a,-a),(a,a)),((a,a),(-a,a)),((-a,a),(-a,-a))]
W0=np.array(box(2.)+box(1.));W=W0
def maze(corr):
    global W,CC;W=np.array(box(1+corr)+box(1.));CC=1+corr/2
CC=1.5
def cast(o,a):
    d=np.stack([np.cos(a),np.sin(a)],-1);best=np.full(a.shape,np.inf)
    for p,q in W:
        e=q-p;den=d[...,0]*e[1]-d[...,1]*e[0];w=p-o
        with np.errstate(all='ignore'):
            t=(w[...,0]*e[1]-w[...,1]*e[0])/den;s=(w[...,0]*d[...,1]-w[...,1]*d[...,0])/den
        ok=(t>1e-6)&(s>=0)&(s<=1)&(np.abs(den)>1e-9);best=np.where(ok&(t<best),t,best)
    return best
def wd(P):
    r=np.full(len(P),np.inf)
    for p,q in W:
        e=q-p;t=np.clip((P-p)@e/(e@e),0,1);r=np.minimum(r,np.linalg.norm(P-p-t[:,None]*e,axis=1))
    return r
SA=np.radians([0,90,180,270])
HOV=.012;RB=.035
def frames(pose,yaws,rs,rho,opt,sc,rng,alg,bias=None,rngm=None,**kw):
    """opt(nframes)->TGD for nframes*4 sensors"""
    n=len(yaws);sa=(pose[2]+yaws[:,None]+SA);jit=np.cumsum(rng.normal(0,HOV,(n,2)),0);yaws_=yaws+np.cumsum(rng.normal(0,.004,n));sa=(pose[2]+yaws_[:,None]+SA);o=(pose[:2]+jit)[:,None]+rs*np.stack([np.cos(sa),np.sin(sa)],-1)
    a=sa[...,None]+ZA;sm=np.radians([-1.9,0,1.9])
    dh=np.mean([cast(o[:,:,None],a+s) for s in sm],0).reshape(-1,1,8)
    dw=np.repeat(dh,4,1)/np.cos(ZE)[None,:,None]
    d,k=measure(dw,rho,opt(n),sc,rngm or rng,alg,**kw);d=d+np.tile(bias,n)[:,None,None] if bias is not None else d;m,g=column(d,k)
    b=(yaws[:,None]+SA)[...,None]+ZA;ob=rs*np.stack([np.cos(b-ZA),np.sin(b-ZA)],-1)
    m=m.reshape(n,4,8);P=ob+m[...,None]*np.stack([np.cos(b),np.sin(b)],-1)
    ok=np.isfinite(m);return P[ok],g.reshape(n,4,8)[ok],d,k,dw,m-dh.reshape(n,4,8)
def R2(t):return np.array([[np.cos(t),-np.sin(t)],[np.sin(t),np.cos(t)]])
def ap(p,X):return X@R2(p[2]).T+p[:2]
def comp(a,b):q=R2(a[2])@b[:2]+a[:2];return np.array([*q,a[2]+b[2]])
def inv(a):q=-R2(a[2]).T@a[:2];return np.array([*q,-a[2]])
wr=lambda t:(t+np.pi)%(2*np.pi)-np.pi
def icp(A,Bp,x):
    if min(len(A),len(Bp))<20:return None
    T=cKDTree(A)
    for th in[1.]*5+[.5]*10+[.25]*15:
        Q=ap(x,Bp);d,i=T.query(Q);k=d<th
        if k.sum()<15:return None
        q,a=Q[k],A[i[k]];mq,ma=q.mean(0),a.mean(0);H=(q-mq).T@(a-ma);t=np.arctan2(H[0,1]-H[1,0],H[0,0]+H[1,1])
        x=comp(np.array([*(ma-R2(t)@mq),t]),x)
    return x
def optimise(X,ed):
    X=X.copy();n=len(X)
    for _ in range(8):
        H=np.eye(3*n)*1e-9;g=np.zeros(3*n);H[:3,:3]+=np.eye(3)*1e8
        for i,j,z,w,rob in ed:
            Ri=R2(X[i,2]);dt=X[j,:2]-X[i,:2];e=np.array([*(Ri.T@dt-z[:2]),wr(X[j,2]-X[i,2]-z[2])])
            J=np.zeros((3,3));J[:2,:2]=-Ri.T;J[2,2]=-1;c,s=np.cos(X[i,2]),np.sin(X[i,2]);J[:2,2]=np.array([[-s,c],[-c,-s]])@dt
            Jj=np.zeros((3,3));Jj[:2,:2]=Ri.T;Jj[2,2]=1
            W_=np.diag(w)
            if rob:c2=e@W_@e;W_=W_*(1/(1+c2/9))**2
            I,J_=slice(3*i,3*i+3),slice(3*j,3*j+3)
            H[I,I]+=J.T@W_@J;H[I,J_]+=J.T@W_@Jj;H[J_,I]+=Jj.T@W_@J;H[J_,J_]+=Jj.T@W_@Jj;g[I]+=J.T@W_@e;g[J_]+=Jj.T@W_@e
        dx=np.linalg.solve(H,-g).reshape(-1,3);X+=dx
        if np.abs(dx).max()<1e-6:break
    return X
ODO=dict(scale=.06,yawb=.0022,yawn=.012,tn=.03,sb=.010)
def run(key,stand,alg,scn='nom',mode='fly',rho=.8,seed=0,laps=3,**kw):
    rng=np.random.default_rng([seed,1]);ro=np.random.default_rng([seed,2]);rng2=np.random.default_rng([seed,3]);rs=(140-stand)/1000 if stand else .03;sc=SC[scn] if isinstance(scn,str) else scn
    nP=LIB[key+'/T'].shape[0] if key else 1
    fix=ro.integers(0,nP,4)
    opt=(lambda n:optic(key,np.tile(fix,n))) if mode=='fly' else (lambda n:optic(key,ro.integers(0,nP,4*n)))
    c=[(-1.5,-1.5),(0,-1.5),(1.5,-1.5),(1.5,0),(1.5,1.5),(0,1.5),(-1.5,1.5),(-1.5,0)]
    N=8*laps+1;tr=np.array([[*c[i%8],0.] for i in range(N)]);tr[:,:2]*=CC/1.5;tr[:,:2]+=rng.normal(0,.05,(N,2));tr[:,2]=rng.normal(0,.03,N)
    # odometry with drift
    sx=rng.normal(0,ODO['scale'],2);yb=rng.normal(0,ODO['yawb'])*4;vb=rng.normal(0,ODO['sb'],2);od=[tr[0]]
    for i in range(1,N):
        z=comp(inv(tr[i-1]),tr[i]);L=np.linalg.norm(z[:2]);z[:2]=z[:2]*(1+sx)+vb+rng.normal(0,ODO['tn'],2)*np.sqrt(L);z[2]+=yb+rng.normal(0,ODO['yawn']);od.append(comp(od[-1],z))
    od=np.array(od);bi=rng.normal(0,RB,4);S=[];gh=[];st=[];err=[]
    y=np.radians(np.arange(15)*3.)
    for i in range(N):
        yn=y
        P,g,d,k,dw,e=frames(tr[i],yn,rs,rho,opt,sc,rng,alg,bias=bi,rngm=rng2,**kw);S.append(P);gh.append(g)
        inr=np.isfinite(dw)&(dw<4);st.append([np.sum(k>0)/k.size,np.sum(k==2)/max((k>0).sum(),1),np.sum(k==3)/max((k>0).sum(),1),np.isfinite(e).mean()]);err.append(e[np.isfinite(e)])
    ed=[(i-1,i,comp(inv(od[i-1]),od[i]),np.array([1/.03**2,1/.03**2,1/.015**2]),0) for i in range(1,N)]
    fail=[];ie=[]
    for j in range(8,N):
        i=j%8;z=comp(inv(tr[i]),tr[j])
        x0=comp(inv(od[i]),od[j])
        x=icp(S[i],S[j],x0)
        if x is None:fail.append(1);continue
        de=np.linalg.norm(x[:2]-z[:2]);da=abs(np.degrees(wr(x[2]-z[2])));fail.append(int(de>.15 or da>5));ie.append(de)
        ed.append((i,j,x,np.array([1/.03**2,1/.03**2,1/.02**2]),1))
    X=optimise(od,ed);rms=lambda a:float(np.sqrt(np.mean(a**2))) if len(a) else np.nan
    M=lambda X:np.vstack([ap(X[i],S[i]) for i in range(N)])
    m0,m1,mt=M(od),M(X),M(tr);err=np.concatenate(err);gg=np.concatenate(gh)
    # coverage: fraction of wall length within 10 cm of a mapped point
    w=np.vstack([p+(q-p)*t for p,q in W for t in np.linspace(0,1,41)[:,None]])
    cov=float(np.mean(cKDTree(m1).query(w)[0]<.15)) if len(m1) else 0.
    r=dict(valid=np.mean([s[3] for s in st]),mesh=float(gg.mean()) if len(gg) else np.nan,zmerge=np.mean([s[2] for s in st]),err=float(np.median(np.abs(err))) if len(err) else np.nan,bias=float(np.mean(err)) if len(err) else np.nan,far=float(np.mean(np.abs(err)>.15)) if len(err) else np.nan,
      icpfail=np.mean(fail),icperr=np.median(ie) if ie else np.nan,pose0=rms(np.linalg.norm((od-tr)[:,:2],axis=1)),pose1=rms(np.linalg.norm((X-tr)[:,:2],axis=1)),map0=rms(wd(m0)) if len(m0) else np.nan,map1=rms(wd(m1)) if len(m1) else np.nan,mapT=rms(wd(mt)) if len(mt) else np.nan,cov=cov,ghostfix=0.)
    r['_']=(S,gh,tr,od,X);return r
def avg(R):return {k:float(np.nanmean([r[k] for r in R])) for k in R[0] if k!='_'}
if __name__=='__main__':
    import time;t=time.time()
    a=avg([run(None,None,'paper',seed=s) for s in range(40)]);print({k:round(v,3) for k,v in a.items()},time.time()-t)
