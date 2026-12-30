"""single-scan sweep: perpendicular wall 0.3..4 m"""
import numpy as np,json,slam as m
from multiprocessing import Pool
WD=[.3,.5,.7,1,1.5,2,3,4]
def f(a):
    key,alg,scn,rho,kw=a;rng=np.random.default_rng(5);n=m.LIB[key+'/T'].shape[0] if key else 200;R=3 if key else 4
    o=[]
    for d in WD:
        idx=np.tile(np.arange(n),R);dw=np.broadcast_to(min(d,3.99)/np.cos(m.ZE)[:,None]/np.cos(m.ZA),(len(idx),4,8)).copy();dw=np.minimum(dw,3.999)
        x,k=m.measure(dw,rho,m.optic(key,idx),m.SC[scn],rng,alg,**kw);e=x-dw;ok=np.isfinite(x)
        good=ok&(np.abs(e)<.10)&(k!=2);c,g=m.column(x,k);t=min(d,3.99)/np.cos(m.ZA)
        o.append([d,good.mean(),(ok&(k==2)).mean(),(ok&~good&(k!=2)).mean(),(np.isfinite(c)&(np.abs(c-t)<.10)).mean(),float(np.nanmedian(np.abs(np.where(k==2,np.nan,e)))) if (k[ok]!=2).any() else None])
    return key,alg,scn,rho,str(kw),o
if __name__=='__main__':
    J=[]
    keys=[None]+[f'{x}_{s}_4.0_rand' for x in('cur','thin','big','bigthin','huge') for s in(5,15,40)]+[f'win_{s}_4.0_fixed' for s in(5,15,40)]+[f'cur_{s}_4.0_ring' for s in(5,15,40)]
    for k in keys:
        for rho in(.8,.17):
            for scn in('opt','nom','pes'):J+=[(k,a,scn,rho,{}) for a in('paper','multi')]
    with Pool(4) as p:r=p.map(f,J)
    json.dump(r,open('sweep.json','w'))
    for x in r:
        if x[2]=='nom':print(x[0],x[1],x[3],' '.join(f"{o[0]}:{o[1]:.2f}/{o[2]:.2f}/{o[3]:.2f}" for o in x[5]))
