import json,slam as m,sys
from multiprocessing import Pool
def f(a):
    n,key,st,alg,scn,mode,rho,corr,kw,s=a;m.maze(corr);r=m.run(key,st,alg,scn,mode,rho,s,**kw);r.pop('_');return n,r
def go(C,seeds,out):
    J=[(n,*C[n],s) for n in C for s in range(seeds)];R={}
    with Pool(int(sys.argv[2])) as p:
        for n,r in p.imap_unordered(f,J,chunksize=4):R.setdefault(n,[]).append(r)
    A={n:m.avg(R[n]) for n in C};json.dump(A,open(out,'w'))
    for n in C:
        a=A[n];print(f"{n:34s} valid {a['valid']:.2f} mesh {a['mesh']:.2f} far {a['far']:.2f} err {a['err']*100:5.1f}cm icpfail {a['icpfail']:.2f} pose {a['pose0']*100:.0f}->{a['pose1']*100:.0f} map {a['map0']*100:.0f}->{a['map1']*100:.0f} mapT {a['mapT']*100:.0f} cov {a['cov']:.2f}")
A={};k=lambda x,s,md='rand':f'{x}_{s}_4.0_{md}'
if sys.argv[1]=='a':
    A['nomesh_cf']=(None,None,'paper','nom','fly',.8,1.,{});A['nomesh_ourbody']=(None,40,'multi','nom','fly',.8,1.,{})
    for s in(5,15,40):
        A[f'cur{s}_paper']=(k('cur',s),s,'paper','nom','fly',.8,1.,{})
        for sc in('opt','nom','pes'):A[f'cur{s}_multi_{sc}']=(k('cur',s),s,'multi',sc,'fly',.8,1.,{})
        A[f'cur{s}_near']=(k('cur',s),s,'near','nom','fly',.8,1.,{})
if sys.argv[1]=='b':
    for x in('thin','big','bigthin','huge'):
        for s in(5,40):
            for sc in('nom','pes'):A[f'{x}{s}_multi_{sc}']=(k(x,s),s,'multi',sc,'fly',.8,1.,{})
    for s in(5,15,40):
        A[f'win{s}_paper']=(k('win',s,'fixed'),s,'paper','nom','fly',.8,1.,{});A[f'win{s}_multi_pes']=(k('win',s,'fixed'),s,'multi','pes','fly',.8,1.,{})
if sys.argv[1]=='c':
    for s in(5,40):
        for alg in('paper','multi'):
            for sc in(('nom',) if alg=='paper' else('nom','pes')):A[f'cur{s}_{alg}_{sc}_roll']=(k('cur',s),s,alg,sc,'roll',.8,1.,{})
        A[f'cur{s}_multi_ring']=(k('cur',s,'ring'),s,'multi','nom','fly',.8,1.,{})
        for sc in('nom','pes'):A[f'cur{s}_multi_dark_{sc}']=(k('cur',s),s,'multi',sc,'fly',.17,1.,{})
    for c in(1.8,):
        A[f'nomesh_corr{c}']=(None,40,'multi','nom','fly',.8,c,{})
        for sc in('opt','nom','pes'):A[f'cur40_corr{c}_{sc}']=(k('cur',40),40,'multi',sc,'fly',.8,c,{})
        A[f'cur40_corr{c}_paper']=(k('cur',40),40,'paper','nom','fly',.8,c,{})
    A['nomesh_dark']=(None,40,'multi','nom','fly',.17,1.,{})
    A['cur40_multi_nom_sep30']=(k('cur',40),40,'multi','nom','fly',.8,1.,dict(sep=.3))
if sys.argv[1]=='d':
    k40=k('cur',40);b=dict(m.SC['nom'])
    for p,vs in(('kap',(1e-4,1e-2,3e-2,1e-1)),('tau',(1e-5,1e-3,1e-2)),('nsat',(5e7,5e5,1e5,5e4,2e4))):
        for v in vs:
            for alg in('multi','near'):A[f'{alg}_{p}={v:g}']=(k40,40,alg,dict(b,**{p:v}),'fly',.8,1.,{})
    for alg in('multi','near'):
        A[f'{alg}_nom']=(k40,40,alg,'nom','fly',.8,1.,{})
        for v in(.3,.9):A[f'{alg}_sep={v}']=(k40,40,alg,'nom','fly',.8,1.,dict(sep=v))
        for v in(.02,.3):A[f'{alg}_rmin={v}']=(k40,40,alg,'nom','fly',.8,1.,dict(rmin=v))
        A[f'{alg}_base2mm']=('cur_40_2.0_rand',40,alg,'nom','fly',.8,1.,{})
        A[f'{alg}_darkshell']=(k40,40,alg,'nom','fly',.8,1.,dict(rhos=.05))
        A[f'{alg}_pes']=(k40,40,alg,'pes','fly',.8,1.,{})
    for s in(5,15,40):A[f'near_huge{s}']=(k('huge',s),s,'near','nom','fly',.8,1.,{})
    for n,q in(('huge',5),('huge',40),('bigthin',40)):A[f'multi_{n}{q}_nsat5e4']=(k(n,q),q,'multi',dict(b,nsat=5e4),'fly',.8,1.,{})
import os
q=os.environ.get("Q")
if q:A={n:c for i,(n,c) in enumerate(A.items()) if i%4==int(q)}
go(A,int(sys.argv[3]),f"maps_{sys.argv[1]}{q or str()}.json")
