"""Bigger floor plan: ordinary room, narrow corridor, large hall, dark-walled passage. Same sensor/SLAM model as slam.py."""
import numpy as np,slam as m,json,sys
from multiprocessing import Pool
def poly(P,rho=.8,close=True):
    n=len(P);return [(P[i],P[(i+1)%n],rho) for i in range(n if close else n-1)]
D=.17
S=[((0,0),(10.5,0),.8),((10.5,0),(10.5,7.6),.8),((10.5,7.6),(5.4,7.6),.8),((5.4,7.6),(2.2,7.6),D),((2.2,7.6),(0,7.6),.8),((0,7.6),(0,0),.8)]
S+=[((2.2,.9),(5.4,.9),.8),((5.4,.9),(5.4,4.2),.8),((5.4,4.2),(2.2,4.2),D),((2.2,4.2),(2.2,.9),.8)]   # centre block
S+=poly([(0,2.9),(.9,2.9),(.9,3.1),(0,3.1)],close=False)                                                       # partition in the room
S+=poly([(7.3,2.6),(8.1,2.6),(8.1,3.3),(7.3,3.3)])                                                             # box in the hall
S+=poly([(9.0+.25*np.cos(t),6.0+.25*np.sin(t)) for t in np.arange(8)*np.pi/4])                                 # pillar
S+=poly([(10.5,1.2),(9.8,1.2),(9.8,2.0),(10.5,2.0)],close=False)                                               # cabinet
P0=np.array([s[0] for s in S],float);P1=np.array([s[1] for s in S],float);RH=np.array([s[2] for s in S])
SEC=['보통 방','좁은 복도','넓은 홀','어두운 방']
WP=[(1.1,.9,0),(2.6,.45,1),(3.6,.45,1),(4.6,.45,1),(5.9,.9,2),(7.4,1.4,2),(8.9,2.4,2),(8.9,4.0,2),(7.9,5.1,2),(6.4,5.8,2),(5.0,5.9,3),(3.8,5.9,3),(2.6,5.9,3),(1.2,5.9,0),(1.3,4.6,0),(1.55,3.4,0),(1.3,2.1,0)]
def cast(o,a):
    d=np.stack([np.cos(a),np.sin(a)],-1);best=np.full(a.shape,np.inf);r=np.full(a.shape,.8)
    for p,q,h in zip(P0,P1,RH):
        e=q-p;den=d[...,0]*e[1]-d[...,1]*e[0];w=p-o
        with np.errstate(all='ignore'):
            t=(w[...,0]*e[1]-w[...,1]*e[0])/den;s=(w[...,0]*d[...,1]-w[...,1]*d[...,0])/den
        k=(np.abs(den)>1e-9)&(t>1e-6)&(s>=0)&(s<=1)&(t<best);best=np.where(k,t,best);r=np.where(k,h,r)
    return best,r
def wd(X):
    r=np.full(len(X),np.inf)
    for p,q in zip(P0,P1):
        e=q-p;t=np.clip((X-p)@e/(e@e),0,1);r=np.minimum(r,np.linalg.norm(X-p-t[:,None]*e,axis=1))
    return r
K40='cur_40_4.0_rand';RS=.1
MODES=dict(none=(None,'paper'),asis=(K40,'paper'),fix=(K40,'multi'))
def sim(mode,seed,scn='nom',laps=2):
    key,alg=MODES[mode];g=np.random.default_rng([seed,1]);ro=np.random.default_rng([seed,2]);ph=np.random.default_rng([seed,3])
    n0=len(WP);N=n0*laps+1;tr=np.array([[*WP[i%n0][:2],0.] for i in range(N)]);tr[:,:2]+=g.normal(0,.04,(N,2));tr[:,2]=g.normal(0,.03,N)
    O=m.ODO;sx=g.normal(0,O['scale'],2);yb=g.normal(0,O['yawb'])*4;vb=g.normal(0,O['sb'],2);od=[tr[0]]
    for i in range(1,N):
        z=m.comp(m.inv(tr[i-1]),tr[i]);L=np.linalg.norm(z[:2]);z[:2]=z[:2]*(1+sx)+vb+g.normal(0,O['tn'],2)*np.sqrt(L);z[2]+=yb+g.normal(0,O['yawn']);od.append(m.comp(od[-1],z))
    od=np.array(od);bi=g.normal(0,m.RB,4);fix=ro.integers(0,400,4);sc=m.SC[scn];y=np.radians(np.arange(15)*3.)
    scans=[]
    for i in range(N):
        jit=np.cumsum(g.normal(0,m.HOV,(15,2)),0);yw=y+np.cumsum(g.normal(0,.004,15));sa=tr[i,2]+yw[:,None]+m.SA
        o=(tr[i,:2]+jit)[:,None]+RS*np.stack([np.cos(sa),np.sin(sa)],-1);a=sa[...,None]+m.ZA
        c=[cast(o[:,:,None],a+s) for s in np.radians([-1.9,0,1.9])];dh=np.mean([x[0] for x in c],0).reshape(-1,1,8);rh=np.repeat(c[1][1].reshape(-1,1,8),4,1)
        dw=np.repeat(dh,4,1)/np.cos(m.ZE)[None,:,None]
        d,k=m.measure(dw,rh,m.optic(key,np.tile(fix,15)),sc,ph,alg);d=d+np.tile(bi,15)[:,None,None];r,_=m.column(d,k)
        r=r.reshape(15,4,8);dh=dh.reshape(15,4,8);b=(y[:,None]+m.SA)[...,None]+m.ZA;ob=RS*np.stack([np.cos(b-m.ZA),np.sin(b-m.ZA)],-1)
        X=ob+r[...,None]*np.stack([np.cos(b),np.sin(b)],-1);rngok=dh<4;ok=np.isfinite(r);good=ok&(np.abs(r-dh)<.15)
        miss=(~ok)&rngok;Y=ob+dh[...,None]*np.stack([np.cos(b),np.sin(b)],-1);scans.append(dict(M=Y[miss],mf=np.nonzero(miss)[0],P=X[ok],good=good[ok],fr=np.nonzero(ok)[0],acc=good[rngok].mean(),wrong=(ok&~good)[rngok].mean(),o=o,yaw=sa[:,0]))
    ed=[(i-1,i,m.comp(m.inv(od[i-1]),od[i]),np.array([1/.03**2,1/.03**2,1/.015**2]),0) for i in range(1,N)]
    hist=[];icp=[];X=od.copy()
    for j in range(N):
        if j>=n0:
            i=j%n0;z=m.comp(m.inv(tr[i]),tr[j]);x=m.icp(scans[i]['P'],scans[j]['P'],m.comp(m.inv(X[i]),X[j]) if j<len(X) else None)
            if x is None:icp.append(0)
            else:
                icp.append(int(np.linalg.norm(x[:2]-z[:2])<=.15 and abs(np.degrees(m.wr(x[2]-z[2])))<=5));ed.append((i,j,x,np.array([1/.03**2,1/.03**2,1/.02**2]),1))
            X=m.optimise(od,[e for e in ed])
        hist.append(X.copy())
    M=lambda X:float(np.sqrt(np.mean(wd(np.vstack([m.ap(X[i],scans[i]['P']) for i in range(N)]))**2)))
    ps=lambda X:float(np.sqrt(np.mean(((X-tr)[:,:2]**2).sum(1))))
    sec=np.array([WP[i%n0][2] for i in range(N)]);acc=np.array([s['acc'] for s in scans]);wr=np.array([s['wrong'] for s in scans])
    return dict(tr=tr,od=od,hist=hist,scans=scans,icp=icp,map0=M(od),map1=M(X),pose0=ps(od),pose1=ps(X),acc=[acc[sec==q].mean() for q in range(4)],wrong=[wr[sec==q].mean() for q in range(4)],icpsec=[np.mean([v for v,j in zip(icp,range(n0,N)) if sec[j]==q]) for q in range(4)])
def f(a):
    r=sim(*a);return a,{k:r[k] for k in('map0','map1','pose0','pose1','acc','wrong','icpsec')}
if __name__=='__main__':
    n=int(sys.argv[1]);J=[(q,s) for q in MODES for s in range(n)]+[('fix',s,'pes') for s in range(n)]
    with Pool(4) as p:R=p.map(f,J)
    out={}
    for t in('none','asis','fix','fix_pes'):
        q=[r for a,r in R if '_'.join([a[0],*a[2:]])==t];out[t]={k:np.mean([r[k] for r in q],0).tolist() for k in q[0]};out[t]['maps']=[r['map1'] for r in q];out[t]['maps0']=[r['map0'] for r in q]
        print(t,{k:np.round(v,2).tolist() for k,v in out[t].items() if k[:4]!='maps'})
    A=np.array([[out[t][k][s] for t in('asis','fix')for k in('maps0','maps')] for s in range(n)]);md=np.median(A,0);print('median',md.round(2),'typical seeds',np.argsort(np.abs(A-md).sum(1))[:5],A[np.argsort(np.abs(A-md).sum(1))[:5]].round(2).tolist())
    json.dump(out,open('rooms.json','w'))
