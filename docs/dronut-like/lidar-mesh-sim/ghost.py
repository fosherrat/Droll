import numpy as np,slam as m
for key,st in(('cur_40_4.0_rand',40),('cur_5_4.0_rand',5)):
    for mode in('fly','roll'):
        fr=[];sd=[];wsd=[]
        for s in range(60):
            rng=np.random.default_rng(s);n=m.LIB[key+'/T'].shape[0];fix=rng.integers(0,n,4);rs=(140-st)/1000
            opt=(lambda q:m.optic(key,np.tile(fix,q))) if mode=='fly' else (lambda q:m.optic(key,rng.integers(0,n,4*q)))
            i=s%8;c=[(-1.5,-1.5),(0,-1.5),(1.5,-1.5),(1.5,0),(1.5,1.5),(0,1.5),(-1.5,1.5),(-1.5,0)][i]
            P,g,d,k,dw,e=m.frames(np.array([*c,0.]),np.radians(np.arange(15)*3.),rs,.8,opt,m.SC['nom'],rng,'paper')
            q=((k==2)).reshape(15,-1);dd=np.where(k==2,d,np.nan).reshape(15,-1);f=q.mean(0);fr.append(f)
            z=f>.5
            if z.any():sd.append(np.nanstd(dd[:,z],0))
        f=np.concatenate(fr);sd=np.concatenate(sd) if sd else np.array([0]);t=f[f>0]
        print(key,mode,'pixels ever mesh %.2f | of those stuck in >=14/15 frames %.2f | mean frame share %.2f | range std %.1f mm'%((f>0).mean(),(t>=14/15).mean(),t.mean(),np.median(sd)*1000))
