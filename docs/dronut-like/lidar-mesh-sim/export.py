import json,numpy as np,slam as m
k='cur_40_4.0_rand';C=[('nomesh',None,40,'paper'),('asis',k,40,'paper'),('fix',k,40,'multi'),('win','win_40_4.0_fixed',40,'paper')]
R={}
for s in range(24):
    R[s]=[m.run(c[1],c[2],c[3],seed=s) for c in C]
t=np.array([[r['map1'] for r in R[s]] for s in R]);med=np.median(t,0);s=int(np.argmin(np.abs(t-med).sum(1)));print('seed',s,t[s],med,'p10-90',np.percentile(t,[10,90],0).round(3))
out={}
for c,r in zip(C,R[s]):
    S,gh,tr,od,X=r['_'];rng=np.random.default_rng(0);P=np.vstack([m.ap(X[i],S[i]) for i in range(len(S))]);P=P[rng.permutation(len(P))[:1800]]
    q=S[2];q=q[rng.permutation(len(q))[:300]]
    out[c[0]]=dict(map=np.round(P*100).astype(int).tolist(),scan=np.round(m.ap(tr[2],q)*100).astype(int).tolist(),rm=round(r['map1']*100,1),pose=np.round(tr[2][:2]*100).astype(int).tolist())
json.dump(out,open('fig.json','w'),separators=(',',':'))
r=json.load(open('sweep.json'))
for x in r:
    if x[0] in(None,'cur_40_4.0_rand','cur_5_4.0_rand','cur_15_4.0_rand') and x[1]=='multi' and x[2]in('opt','pes'):print(x[0],x[2],x[3],[round(o[1],2) for o in x[5]],'false',[round(o[3],2) for o in x[5]])
z=m.LIB
for d in(5,15,40):
    T=z[f'cur_{d}_4.0_rand/T'][:,2:6];print(d,'open zones',(T>.98).mean().round(2),'Tmean',T.mean().round(2))
