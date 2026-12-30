"""Can a small network beat the hand-made filter? Trains on random rooms + random mesh orientations."""
import numpy as np,os,json,sys,time,slam as m,rooms as R
from optics import job
K,B,SP=m.K,m.B,m.SP;EL=np.radians((np.arange(8)-3.5)*5.625);CE=np.cos(EL)
def lib():
    if not os.path.exists('lib2.npz'):
        from multiprocessing import Pool
        with Pool(4) as p:o=p.map(job,[('cur',40,4.,'rand',500,100+i) for i in range(4)]+[('cur',40,4.,'rand',500,900)])
        np.savez('lib2.npz',**{k+'tr':np.concatenate([x[1][i] for x in o[:4]]) for i,k in enumerate('TGD')},**{k+'te':o[4][1][i] for i,k in enumerate('TGD')})
    z=np.load('lib2.npz');return {s:tuple(z[k+s] for k in'TGD') for s in('tr','te')}
def params(n,kind,rng):
    f=lambda v:np.full(n,float(v));lu=lambda a,b:np.exp(rng.uniform(np.log(a),np.log(b),n))
    if kind=='nom':p=dict(kap=f(1e-3),tau=f(1e-4),nsat=f(5e6),rhos=f(.7),sep=f(.6),pw=f(1))
    if kind=='pes':p=dict(kap=f(1e-2),tau=f(1e-3),nsat=f(5e5),rhos=f(.7),sep=f(.6),pw=f(1))
    if kind=='rand':p=dict(kap=lu(1e-4,1e-2),tau=lu(1e-5,1e-3),nsat=lu(5e5,5e7),rhos=rng.uniform(.4,.9,n),sep=rng.uniform(.45,.75,n),pw=rng.uniform(.6,1.2,n))
    if kind=='ood':p=dict(kap=f(2e-2),tau=f(1e-3),nsat=f(5e5),rhos=f(.95),sep=f(.9),pw=f(.4))   # outside the training range
    return {k:v[:,None,None] for k,v in p.items()}
def sense(dh,rh,ht,TGD,P,rng):
    """dh,rh [n,8] -> two targets per zone: d1,s1 (near/merged) d2,s2 (wall) ; what the real sensor can report"""
    T,G,D=TGD;n=len(dh);fl=np.where(EL<0,ht[:,None],2.4-ht[:,None])/np.tan(np.abs(EL))      # floor / ceiling
    hz=np.minimum(dh[:,None,:],fl[:,:,None]);isf=fl[:,:,None]<dh[:,None,:]
    dw=hz/CE[None,:,None];rho=np.where(isf,.4*np.sin(np.abs(EL))[None,:,None],np.repeat(rh[:,None,:],8,1))
    G4=G*P['rhos'];leak=P['kap']*G.mean((1,2))[:,None,None]*P['rhos'];Dm=(G*D).sum((1,2))/np.maximum(G.sum((1,2)),1e-9);D4=np.where(G4>leak,D,Dm[:,None,None])
    Nn=K*(G4+leak);Nw=K*rho*T/dw**2*(dw<4)*np.exp(-Nn/P['nsat']);tail=P['tau']*Nn*np.exp(-np.maximum(dw-.6,0)/.5)
    p=lambda x:rng.poisson(np.minimum(x,1e8)).astype(float);N=lambda:rng.normal(0,1,dw.shape)
    cw=p(Nw+B+tail)-B-tail*(1+.2*N());cn=p(Nn+B)-B
    okw=cw>4*np.sqrt(np.maximum(cw,0)+B+tail);okn=cn>4*np.sqrt(np.maximum(cn,0)+B);c1=np.maximum(cw,1)
    rw=dw+N()*np.sqrt(.012**2+SP**2/c1*(1+(B+tail)/c1));rn=np.maximum(D4+.008*N(),0)
    mer=okw&okn&(dw-D4<P['sep'])&(cn>.03*cw);wn=np.maximum(cn,1e-3)**P['pw'];ww=np.maximum(cw,1e-3)**P['pw']
    rm=(wn*D4+ww*dw)/(wn+ww)+.015*N();Z=np.zeros(dw.shape)
    d1=np.where(mer,rm,np.where(okn,rn,Z));s1=np.where(mer,cn+cw,np.where(okn,cn,Z));k2=okw&~mer
    return np.stack([d1,s1,np.where(k2,rw,Z),np.where(k2,cw,Z)],-1)
def hand(o,rows=slice(2,6),rmin=.15,nmin=1,far=9.):
    d1,d2=o[...,0],o[...,2];d=np.where(d2>0,d2,np.where(d1>rmin,d1,np.nan))*CE[None,:,None]
    d=np.where((d<rmin),np.nan,d).copy();out=np.abs(EL)>np.radians(10);d[:,out]=np.where(d[:,out]>far,np.nan,d[:,out]);d=d[:,rows]
    import warnings
    with warnings.catch_warnings():
        warnings.simplefilter('ignore');r=np.nanmedian(d,1)
    return np.where(np.isfinite(d).sum(1)>=nmin,r,np.nan)
def paper(o): # strongest single target
    d=np.where(o[...,3]>o[...,1],o[...,2],o[...,0]);d=np.where(d>0,d,np.nan)*CE[None,:,None];return np.nanmedian(np.where(np.isfinite(d),d,np.nan)[:,2:6],1)
def feats(o): # column + 2 neighbours each side
    d1,s1,d2,s2=np.moveaxis(o,-1,0);f=np.stack([np.minimum(d1,.3)/.3,d1/2,np.log1p(np.maximum(s1,0))/10,d2/2,np.log1p(np.maximum(s2,0))/7,d2>0],-1)
    f=np.pad(f,((0,0),(0,0),(2,2),(0,0)));n=len(o)
    return np.stack([f[:,:,c:c+5].reshape(n,-1) for c in range(8)],1).astype(np.float32)   # [n,8,240]
def scenes(ns,per,rng):
    """random rectangular rooms with boxes; returns dh,rh"""
    A=[];Bh=[]
    for _ in range(ns):
        w,h=np.exp(rng.uniform(np.log(.8),np.log(7),2));S=R.poly([(0,0),(w,0),(w,h),(0,h)]);S=[(a,b,rng.choice([.8,.5,.17,rng.uniform(.1,.9)])) for a,b,_ in S]
        for _ in range(rng.integers(0,4)):
            a=np.sort(rng.uniform(0,w,2));b=np.sort(rng.uniform(0,h,2))
            if a[1]-a[0]<w*.6:S+=R.poly([(a[0],b[0]),(a[1],b[0]),(a[1],b[1]),(a[0],b[1])],rng.uniform(.1,.9))
        R.P0,R.P1,R.RH=np.array([s[0] for s in S],float),np.array([s[1] for s in S],float),np.array([s[2] for s in S])
        o=np.stack([rng.uniform(.1,w-.1,per),rng.uniform(.1,h-.1,per)],-1);t=rng.uniform(0,2*np.pi,per);a=t[:,None]+m.ZA
        c=[R.cast(o[:,None],a+s) for s in np.radians([-1.9,0,1.9])];d=np.mean([x[0] for x in c],0);k=np.isfinite(d).all(1)&(d.min(1)>.2);A.append(d[k]);Bh.append(c[1][1][k])
    return np.concatenate(A),np.concatenate(Bh)
def data(ns,per,kind,L,rng):
    s0=(R.P0,R.P1,R.RH);dh,rh=scenes(ns,per,rng);R.P0,R.P1,R.RH=s0;n=len(dh);i=rng.integers(0,len(L[0]),n)
    o=sense(dh,rh,rng.uniform(.5,1.6,n),tuple(x[i] for x in L),params(n,kind,rng),rng);return o,dh
def train(kind,L,seed=0,steps=9000):
    import jax,jax.numpy as jnp
    rng=np.random.default_rng(seed);o,dh=data(3000,40,kind,L,rng);X=feats(o).reshape(-1,240);Y=np.minimum(dh,4.5).reshape(-1).astype(np.float32)
    sz=[240,128,64,2];W=[(jnp.array(rng.normal(0,np.sqrt(2/a),(a,b)),jnp.float32),jnp.zeros(b)) for a,b in zip(sz,sz[1:])]
    def net(W,x):
        for w,b in W[:-1]:x=jax.nn.relu(x@w+b)
        return x@W[-1][0]+W[-1][1]
    def loss(W,x,y):o=net(W,x);s=jnp.clip(o[:,1],-4.5,2);return jnp.mean(jnp.abs(o[:,0]+1.5-y)*jnp.exp(-s)+s)
    @jax.jit
    def step(W,M,V,x,y,t):
        l,g=jax.value_and_grad(loss)(W,x,y);lr=2e-3*.5*(1+jnp.cos(jnp.pi*t/steps));tm=jax.tree_util.tree_map
        M=tm(lambda a,b:.9*a+.1*b,M,g);V=tm(lambda a,b:.999*a+.001*b*b,V,g);return tm(lambda w,a,b:w-lr*(a/(1-.9**(t+1)))/(jnp.sqrt(b/(1-.999**(t+1)))+1e-8),W,M,V),M,V,l
    Mo=jax.tree_util.tree_map(jnp.zeros_like,W);V=Mo
    for t in range(steps):
        i=rng.integers(0,len(X),1024);W,Mo,V,l=step(W,Mo,V,X[i],Y[i],t)
    print(kind,'train cols',len(X),'loss',float(l),flush=True);return [(np.array(a),np.array(b)) for a,b in W]
def apply(W,o,th):
    x=feats(o)
    for w,b in W[:-1]:x=np.maximum(x@w+b,0)
    x=x@W[-1][0]+W[-1][1];r=x[...,0]+1.5;return np.where((x[...,1]<th)&(r<4),r,np.nan)
def score(r,dh):
    k=dh<4;ok=np.isfinite(r);g=ok&(np.abs(r-dh)<.15);return g[k].mean(),(ok&~g).sum()/max(ok.sum(),1),[g[k&(dh>=a)&(dh<b)].mean() for a,b in((.2,.6),(.6,2),(2,3),(3,4))]
if __name__=='__main__':
    t=time.time();L=lib();rng=np.random.default_rng(77);va={k:data(500,40,k,L['tr'],rng) for k in('nom','rand')}
    # hand tuning on validation data (training orientations)
    best=None
    for rows in(slice(2,6),slice(1,7),slice(0,8)):
        for rmin in(.15,.2,.3,.4):
            for nm in(1,2):
                for far in(1.2,1.8,9.):
                    q=[score(hand(o,rows,rmin,nm,far),d) for o,d in va.values()];g=np.mean([x[0]-2*max(x[1]-.02,0) for x in q])
                    if best is None or g>best[0]:best=(g,dict(rows=[rows.start,rows.stop],rmin=rmin,nmin=nm,far=far))
    print('hand tuned',best);W={}
    for k in('nom','rand'):
        w=train(k,L['tr']);o,d=va[k];lim=.015;ths=np.linspace(-4,1,101);s=[score(apply(w,o,h),d)[1] for h in ths];th=float(max([h for h,e in zip(ths,s) if e<=lim],default=-4));W[k]=(w,th);print(k,'threshold',th)
    np.savez('nets.npz',**{f'{k}_{i}_{j}':W[k][0][i][j] for k in W for i in range(3) for j in range(2)},**{k+'_th':W[k][1] for k in W});json.dump(best[1],open('hand.json','w'))
    T=np.random.default_rng(5);h=best[1]
    for k in('nom','pes','rand','ood'):
        o,d=data(600,40,k,L['te'],T)
        for n,r in(('filter',hand(o)),('tuned',hand(o,slice(*h['rows']),h['rmin'],h['nmin'],h['far'])),('net-nom',apply(*[W['nom'][0],o,W['nom'][1]])),('net-rand',apply(W['rand'][0],o,W['rand'][1]))):
            a,b,c=score(r,d);print(f'{k:5s}{n:9s} correct {a:.3f} wrong {b:.3f} by dist <.6 {c[0]:.2f} .6-2 {c[1]:.2f} 2-3 {c[2]:.2f} 3-4 {c[3]:.2f}')
    print(time.time()-t)
