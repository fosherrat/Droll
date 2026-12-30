import numpy as np;from geom import *
rng=np.random.default_rng(0)
v,f=real();S=scene(v,f)
d=rng.normal(size=(400000,3));d/=np.linalg.norm(d,axis=1)[:,None]
def op(S,d):return S.run(np.zeros_like(d,dtype=np.float32),d.astype(np.float32))<0
o=op(S,d);lat=np.degrees(np.arcsin(d[:,2]));zz=d[:,2]*141
print('real open total',o.mean(),'excluding |z|<12:',o[abs(zz)>12].mean())
for a in range(-14,14,2):k=(zz>=a)&(zz<a+2);print(a,round(o[k].mean(),2),end=' | ')
print()
for args in(dict(),dict(w=1.0),dict(nu=8),dict(nu=8,w=1.2),dict(nu=6,w=1.6),dict(nu=6,w=1.2)):
    v,f=lattice(**args);o=op(scene(v,f),d);print(args,'open',o[abs(zz)>12].mean().round(3),'total',o.mean().round(3))
