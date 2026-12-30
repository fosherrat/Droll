"""Full flights with the learned column reader, in the video room and a second unseen room; plus SLAM tuning (scan-to-previous-scan edges)."""
import numpy as np,json,sys,slam as m,rooms as R,learn as Lr
from multiprocessing import Pool
z=np.load('nets.npz');NET={k:([(z[f'{k}_{i}_0'],z[f'{k}_{i}_1']) for i in range(3)],float(z[k+'_th'])) for k in('nom','rand')};HT=json.load(open('hand.json'));LB=Lr.lib()['te']
ONE=(np.ones((1,8,8)),np.zeros((1,8,8)),np.zeros((1,8,8)))
READ=dict(none=Lr.hand,paper=Lr.paper,filter=Lr.hand,tuned=lambda o:Lr.hand(o,slice(*HT['rows']),HT['rmin'],HT['nmin'],HT['far']),net=lambda o:Lr.apply(*[NET['rand'][0],o,NET['rand'][1]]),netnom=lambda o:Lr.apply(*[NET['nom'][0],o,NET['nom'][1]]))
def setroom(n):
    if n==1:return R1
    D=.17;S=R.poly([(0,0),(8,0),(8,7),(0,7)]);S[1]=(S[1][0],S[1][1],D)     # right wall dark
    S+=R.poly([(.95,.95),(4,.95),(4,2.6),(.95,2.6)])+R.poly([(2.2,3.6),(3.0,3.6),(3.0,5.6),(2.2,5.6)],.5)+R.poly([(5.6,2.6),(6.3,2.6),(6.3,3.4),(5.6,3.4)],D)+R.poly([(4.6,5.9),(5.4,5.9),(5.4,7.0)],.8,False)
    WP=[(.48,.48,1),(1.5,.47,1),(2.6,.47,1),(3.7,.47,1),(4.9,.9,0),(6.3,1.2,3),(7.1,2.2,3),(7.2,3.6,3),(6.8,4.9,3),(5.6,5.0,2),(4.3,4.7,2),(3.7,3.4,2),(2.4,3.1,0),(1.2,3.3,0),(.5,2.4,1),(.47,1.4,1)]
    return np.array([s[0] for s in S],float),np.array([s[1] for s in S],float),np.array([s[2] for s in S]),WP
R1=(R.P0,R.P1,R.RH,R.WP)
def sim(room,mode,seed,kind='nom',slams=(None,)):
    R.P0,R.P1,R.RH,WP=setroom(room);g=np.random.default_rng([seed,1]);ro=np.random.default_rng([seed,2]);ph=np.random.default_rng([seed,3]);n0=len(WP);N=2*n0+1
    tr=np.array([[*WP[i%n0][:2],0.] for i in range(N)]);tr[:,:2]+=g.normal(0,.03,(N,2));tr[:,2]=g.normal(0,.03,N);O=m.ODO;sx=g.normal(0,O['scale'],2);yb=g.normal(0,O['yawb'])*4;vb=g.normal(0,O['sb'],2);od=[tr[0]]
    for i in range(1,N):
        q=m.comp(m.inv(tr[i-1]),tr[i]);D=np.linalg.norm(q[:2]);q[:2]=q[:2]*(1+sx)+vb+g.normal(0,O['tn'],2)*np.sqrt(D);q[2]+=yb+g.normal(0,O['yawn']);od.append(m.comp(od[-1],q))
    od=np.array(od);bi=g.normal(0,m.RB,4);ix=np.tile(ro.integers(0,500,4),15);y=np.radians(np.arange(15)*3.);par=Lr.params(1,kind,ro);S=[];ac=[];wr=[]
    for i in range(N):
        jit=np.cumsum(g.normal(0,.008,(15,2)),0);yw=y+np.cumsum(g.normal(0,.004,15));sa=tr[i,2]+yw[:,None]+m.SA;o=(tr[i,:2]+jit)[:,None]+R.RS*np.stack([np.cos(sa),np.sin(sa)],-1);a=(sa[...,None]+m.ZA).reshape(60,8);oo=np.repeat(o.reshape(60,1,2),8,1)
        c=[R.cast(oo,a+s) for s in np.radians([-1.9,0,1.9])];dh=np.maximum(np.mean([x[0] for x in c],0),.03)
        T=tuple(np.repeat(x,60,0) for x in ONE) if mode=='none' else tuple(x[ix] for x in LB)
        ob=Lr.sense(dh,c[1][1],np.full(60,1.),T,par,ph);d=READ[mode](ob).reshape(15,4,8)+bi[None,:,None];dh=dh.reshape(15,4,8)
        b=(y[:,None]+m.SA)[...,None]+m.ZA;X=R.RS*np.stack([np.cos(b-m.ZA),np.sin(b-m.ZA)],-1)+d[...,None]*np.stack([np.cos(b),np.sin(b)],-1);ok=np.isfinite(d);gd=ok&(np.abs(d-dh)<.15);k=dh<4
        S.append(X[ok]);ac.append(gd[k].mean());wr.append((ok&~gd).sum()/max(ok.sum(),1))
    sec=np.array([WP[i%n0][2] for i in range(N)]);res=dict(acc=[float(np.mean(np.array(ac)[sec==q])) for q in range(4)],all=float(np.mean(ac)),wrong=float(np.mean(wr)))
    M=lambda X:float(np.sqrt(np.mean(R.wd(np.vstack([m.ap(X[i],S[i]) for i in range(N)]))**2)));ps=lambda X:float(np.sqrt(np.mean(((X-tr)[:,:2]**2).sum(1))));res['map0']=M(od)
    I=lambda s,ts:np.array([1/s**2,1/s**2,1/ts**2])
    loops=[(j%n0,j,m.icp(S[j%n0],S[j],m.comp(m.inv(od[j%n0]),od[j]))) for j in range(n0,N)]
    for sl in slams:
        ed=[(i-1,i,m.comp(m.inv(od[i-1]),od[i]),I(.03,.015) if sl is None else I(sl['os'],sl['oy']),0) for i in range(1,N)]
        if sl is None:ed+=[(i,j,x,I(.03,.02),1) for i,j,x in loops if x is not None]
        else:
            for i in range(1,N):    # extra: match each scan with the previous one, starting from odometry
                x0=m.comp(m.inv(od[i-1]),od[i]);x=m.icp(S[i-1],S[i],x0)
                if x is not None and np.linalg.norm(x[:2]-x0[:2])<sl['gate'] and abs(m.wr(x[2]-x0[2]))<.12:ed.append((i-1,i,x,I(sl['cs'],sl['cy']),1))
            X=m.optimise(od,ed)     # then redo the revisits from this better guess
            for j in range(n0,N):
                x0=m.comp(m.inv(X[j%n0]),X[j]);x=m.icp(S[j%n0],S[j],x0)
                if x is not None and np.linalg.norm(x[:2]-x0[:2])<.8:ed.append((j%n0,j,x,I(.03,.02),1))
        X=m.optimise(od,ed);t='base' if sl is None else 'tuned';t=t if len(slams)<4 else json.dumps(sl);res['map_'+t]=M(X);res['pose_'+t]=ps(X)
    return res
def f(a):return a,sim(*a)
G=[dict(os=o,oy=.015,cs=c,cy=y,gate=g) for o in(.05,.1) for c in(.03,.06) for y in(.01,.02) for g in(.2,.4)]
if __name__=='__main__':
    with Pool(4) as p:
        r=p.map(f,[(1,'net',s,'nom',tuple([None]+G)) for s in range(100,120)])
        sc={k:np.mean([x[1][k] for x in r]) for k in r[0][1] if k.startswith('map_')};k=min((k for k in sc if k!='map_null'),key=sc.get);best=json.loads(k[4:]);print('slam tuned',best,round(sc[k],3),'vs base',round(sc['map_null'],3),flush=True)
        J=[(rm,md,s,kd,(None,best)) for rm in(1,2) for kd,ms in(('nom',('none','paper','filter','tuned','net')),('pes',('filter','tuned','net')),('ood',('filter','tuned','net'))) for md in ms for s in range(40 if kd=='nom' else 20)]
        r=p.map(f,J,chunksize=4)
    out={}
    for rm in(1,2):
        for kd in('nom','pes','ood'):
            for md in READ:
                q=[x for a,x in r if a[0]==rm and a[1]==md and a[3]==kd]
                if q:out[f'{rm}_{kd}_{md}']=v={k:np.mean([x[k] for x in q],0).tolist() for k in q[0]};v['sd']=float(np.std([x['map_base'] for x in q])/len(q)**.5);print(rm,kd,f'{md:7s}','sect',np.round(v['acc'],2),'all %.2f wrong %.3f | map %.2f -> base %.2f (se %.02f) tuned %.2f | pose %.2f %.2f'%(v['all'],v['wrong'],v['map0'],v['map_base'],v['sd'],v['map_tuned'],v['pose_base'],v['pose_tuned']))
    json.dump(dict(slam=best,res=out),open('learn_map.json','w'))
