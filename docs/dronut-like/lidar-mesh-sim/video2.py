import numpy as np,json,sys,subprocess,os
import slam as m,rooms as R,learn as Lr,learn_map as LM,video as V
from multiprocessing import Pool
AV=json.load(open('learn_map.json'));SL=AV['slam'];A=AV['res'];n0=16;N=33;I=lambda s,t:np.array([1/s**2,1/s**2,1/t**2])
def fly(mode,seed,tuned):
    g=np.random.default_rng([seed,1]);ro=np.random.default_rng([seed,2]);ph=np.random.default_rng([seed,3]);WP=R.WP   # same draws as learn_map.sim
    tr=np.array([[*WP[i%n0][:2],0.] for i in range(N)]);tr[:,:2]+=g.normal(0,.03,(N,2));tr[:,2]=g.normal(0,.03,N);O=m.ODO;sx=g.normal(0,O['scale'],2);yb=g.normal(0,O['yawb'])*4;vb=g.normal(0,O['sb'],2);od=[tr[0]]
    for i in range(1,N):
        q=m.comp(m.inv(tr[i-1]),tr[i]);D=np.linalg.norm(q[:2]);q[:2]=q[:2]*(1+sx)+vb+g.normal(0,O['tn'],2)*np.sqrt(D);q[2]+=yb+g.normal(0,O['yawn']);od.append(m.comp(od[-1],q))
    od=np.array(od);bi=g.normal(0,m.RB,4);ix=np.tile(ro.integers(0,500,4),15);y=np.radians(np.arange(15)*3.);par=Lr.params(1,'nom',ro);S=[]
    for i in range(N):
        jit=np.cumsum(g.normal(0,.008,(15,2)),0);yw=y+np.cumsum(g.normal(0,.004,15));sa=tr[i,2]+yw[:,None]+m.SA;o=(tr[i,:2]+jit)[:,None]+R.RS*np.stack([np.cos(sa),np.sin(sa)],-1);a=(sa[...,None]+m.ZA).reshape(60,8);oo=np.repeat(o.reshape(60,1,2),8,1)
        c=[R.cast(oo,a+s) for s in np.radians([-1.9,0,1.9])];dh=np.maximum(np.mean([x[0] for x in c],0),.03)
        d=LM.READ[mode](Lr.sense(dh,c[1][1],np.full(60,1.),tuple(x[ix] for x in LM.LB),par,ph)).reshape(15,4,8)+bi[None,:,None];dh=dh.reshape(15,4,8)
        b=(y[:,None]+m.SA)[...,None]+m.ZA;u=np.stack([np.cos(b),np.sin(b)],-1);ob=R.RS*np.stack([np.cos(b-m.ZA),np.sin(b-m.ZA)],-1);ok=np.isfinite(d);gd=ok&(np.abs(d-dh)<.15);k=dh<4;ms=~ok&k
        S.append(dict(P=(ob+d[...,None]*u)[ok],good=gd[ok],fr=np.nonzero(ok)[0],M=(ob+dh[...,None]*u)[ms],mf=np.nonzero(ms)[0],acc=gd[k].mean()))
    w=I(SL['os'],SL['oy']) if tuned else I(.03,.015);ed=[(i-1,i,m.comp(m.inv(od[i-1]),od[i]),w,0) for i in range(1,N)];X=od.copy();H=[X.copy()];icp=[]
    for j in range(1,N):
        if tuned:
            x0=m.comp(m.inv(od[j-1]),od[j]);x=m.icp(S[j-1]['P'],S[j]['P'],x0)
            if x is not None and np.linalg.norm(x[:2]-x0[:2])<SL['gate'] and abs(m.wr(x[2]-x0[2]))<.12:ed.append((j-1,j,x,I(SL['cs'],SL['cy']),1))
            X=m.optimise(od,ed)
        if j>=n0:
            i=j-n0;base=X if tuned else od;x0=m.comp(m.inv(base[i]),base[j]);x=m.icp(S[i]['P'],S[j]['P'],x0);z=m.comp(m.inv(tr[i]),tr[j])
            icp.append(int(x is not None and np.linalg.norm(x[:2]-z[:2])<=.15 and abs(np.degrees(m.wr(x[2]-z[2])))<=5))
            if x is not None and (not tuned or np.linalg.norm(x[:2]-x0[:2])<.8):ed.append((i,j,x,I(.03,.02),1))
            X=m.optimise(od,ed)
        H.append(X.copy())
    E=lambda X:float(np.sqrt(np.mean(R.wd(np.vstack([m.ap(X[i],S[i]['P']) for i in range(N)]))**2)))
    return dict(tr=tr,od=od,hist=H,scans=S,icp=icp,map0=E(od),map1=E(X))
def pick(s):
    a,b=fly('filter',s,False),fly('net',s,True);q=lambda r:np.mean([r['scans'][i]['acc'] for i in(1,2,3,17,18,19)]);return a['map1'],b['map1'],q(a),q(b)
if __name__=='__main__' and sys.argv[1]=='pick':
    with Pool(4) as p:r=np.array(p.map(pick,range(40)))
    print(r.mean(0).round(3),np.median(r,0).round(3));d=(np.abs(r-r.mean(0))/r.std(0)).sum(1);print([(int(i),r[i].round(2).tolist()) for i in np.argsort(d)[:5]],'worse with new:',(r[:,1]>r[:,0]).sum());json.dump(int(np.argmin(d)),open('seed2.json','w'));sys.exit()
SD=json.load(open('seed2.json'));V.S={'asis':fly('filter',SD,False),'fix':fly('net',SD,True)};Z={k:(V.S['asis'] if k=='filter' else V.S['fix'] if k=='net' else fly(k,SD,False)) for k in('filter','tuned','net')}
OLD=(178,100,0);V.NAME={'asis':('개선 전: 기존 필터 + 기존 위치 보정',OLD),'fix':('개선 후: 학습 + 튜닝한 위치 보정',V.OK)}
V.CAP=['둘 다 벽을 잘 읽습니다. 차이는 지도가 벽에 얼마나 붙는지에서 보입니다','학습한 쪽은 바로 옆 벽도 거의 놓치지 않습니다','둘 다 대체로 읽지만, 3 m가 넘는 벽은 학습해도 어렵습니다','어두운 벽은 빛이 적게 돌아와 학습 효과가 작습니다']
C,OK,BAD,MISS,MUT,INK,LINE=V.C,V.OK,V.BAD,V.MISS,V.MUT,V.INK,V.LINE;GR=(128,140,145);HAND=(62,98,180)
NM={'filter':('기존 필터',OLD),'tuned':('손으로 튜닝한 필터',HAND),'net':('학습',OK)}
def intro(u):
    c=C();c.t(60,34,'메쉬 문제, 학습과 튜닝으로 더 나아질까?',48,1);c.t(60,98,'같은 비행에서 두 가지를 바꿔 봤습니다',29,0,MUT)
    for i,(h,a,b,col) in enumerate((('1. 센서 값 읽기','메쉬와 섞인 신호에서 벽 거리를 찾는 방법','기존 필터  →  손으로 튜닝한 필터  →  학습한 작은 신경망',OK),('2. 위치 보정','스캔을 서로 맞춰 드론 위치를 바로잡는 방법','같은 곳에 돌아왔을 때만 맞춤  →  바로 앞 스캔과도 맞춤',HAND))):
        y=230+i*330
        if u>.08+i*.25:c.r(60,y,10,210,col);c.t(100,y,h,46,1,col);c.t(100,y+74,a,32);c.t(100,y+140,b,32,1)
    c.t(60,930,'학습은 무작위로 만든 가상 방 3,000개로 했고, 여기 나오는 방과 메쉬 각도는 학습에 쓰지 않았습니다.',27,0,MUT);c.t(60,980,'모두 시뮬레이션이며, 실제 센서로는 확인하지 않았습니다.',27,0,MUT);return c.out()
def zoom(u):
    c=C();c.t(60,34,'좁은 복도 확대: 학습 효과가 가장 큰 곳',48,1);c.t(60,98,'벽이 0.6 m 안쪽이면 메쉬 신호와 벽 신호가 하나로 섞입니다',29,0,MUT);f=min(1,u/.7)*45;x0,x1=1.9,5.7
    for q,k in enumerate(('filter','tuned','net')):
        y=160+q*285;M=V.Map(60-x0*330,y+262,330);M.y=y+262-.0*330;w=(x1-x0)*330;s=Z[k]
        M.k=250;M.x=60-x0*250;M.y=y+250;w=(x1-x0)*250;c.r(60,y+250-.9*250,w,.9*250,V.TINT[1])
        for a,b in(((x0,0),(x1,0)),((2.2,.9),(5.4,.9))):c.l([M(a),M(b)],GR,5)
        for j in(1,2,3):
            fr=f-(j-1)*15
            if fr<0:continue
            sc=s['scans'][j]
            for P,h,col,r in((sc['P'],(sc['fr']<=fr)&sc['good'],OK,2.6),(sc['P'],(sc['fr']<=fr)&~sc['good'],BAD,3),(sc['M'],sc['mf']<=fr,MISS,3.4)):
                p=m.ap(s['tr'][j],P[h]);p=p[(p[:,0]>x0)&(p[:,0]<x1)&(p[:,1]>-.12)&(p[:,1]<1.02)];M.pts(c,p,col,r)
        j=min(3,1+int(f/15));M.drone(c,s['tr'][j])
        c.t(1080,y+28,NM[k][0],36,1,NM[k][1])
        if u>.72:v=A[f'1_nom_{k}']['acc'][1]*V.ease((u-.72)/.12);c.r(1080,y+96,620,44,LINE);c.r(1080,y+96,620*v,44,NM[k][1]);c.t(1720,y+118,f'{v*100:.0f}%',44,1,an='lm');c.t(1080,y+156,'맞게 읽은 비율 (40번 비행 평균)',24,0,MUT)
    V.legend(c);return c.out()
def cmpr(u):
    im=C();
    for k in('asis','fix'):
        s=V.S[k];a=round(V.ease((u-.3)/.25),2);X=s['od']+(s['hist'][-1]-s['od'])*a;l,x0=V.layer(k,X,N,('c',a));im.i.paste(l,(x0*2,260))
    im.r(0,0,1920,132,'white');im.t(60,28,'보정 전' if a<.5 else '보정 후',46,1);im.t(290,44,'왼쪽은 기존 위치 보정, 오른쪽은 바로 앞 스캔과도 맞추는 튜닝한 보정입니다',29)
    for k in('asis','fix'):
        s=V.S[k];V.header(im,k,'');x=60 if k=='asis' else 1010
        for i,(n,v) in enumerate((('보정 전 지도 오차',s['map0']),('보정 후 지도 오차',s['map1']))):
            if i and a<1:continue
            im.t(x+i*330,912,n,25,0,MUT);im.t(x+i*330,946,f'{v*100:.0f} cm',54,1,V.NAME[k][1] if i else INK)
    V.legend(im);return im.out()
def summ(u):
    c=C();g=V.ease(u/.12);c.t(60,30,'학습은 좁은 곳에서, 지도 오차는 위치 보정 튜닝에서 좋아졌습니다',46,1);c.t(60,92,'왼쪽: 벽을 맞게 읽은 비율. 40번 비행한 평균',27,0,MUT)
    K=(('none','메쉬 없음',GR),('filter','기존 필터',OLD),('tuned','손 튜닝',HAND),('net','학습',OK))
    for q in range(4):
        y=150+q*200;c.t(60,y+62,R.SEC[q],34,1)
        for i,(k,n,col) in enumerate(K):v=A[f'1_nom_{k}']['acc'][q];c.t(390,y+i*42+16,n,23,0,MUT,'rm');c.r(405,y+i*42,560*v*g,31,col);c.t(415+560*v*g,y+i*42+16,f'{v*100:.0f}%',25,1,an='lm')
    c.l([(1120,150),(1120,930)],LINE,2);c.t(1170,150,'보정 후 지도 오차 (낮을수록 좋음)',30,1)
    for r,(rm,n) in enumerate(((1,'이 영상의 방'),(2,'새로 만든 방'))):
        y=215+r*345;c.t(1170,y,n,27,0,MUT)
        for i,(k,s,t,col) in enumerate((('filter','map_base','기존 필터, 기존 보정',OLD),('net','map_base','학습만 적용',OK),('filter','map_tuned','보정 튜닝만 적용',HAND),('net','map_tuned','둘 다 적용',INK))):
            v=A[f'{rm}_nom_{k}'][s]*100;Y=y+44+i*66;c.t(1170,Y,t,23,0,MUT);c.r(1170,Y+30,16*v*g,24,col);c.t(1182+16*v*g,Y+42,f'{v:.0f} cm',27,1,an='lm')
    c.t(60,985,'손 튜닝만으로도 전체 결과는 학습과 비슷합니다. 넓은 홀과 어두운 방은 손 튜닝이 더 낫습니다.',27,1);c.t(60,1030,'시뮬레이션 결과이며 실제 센서로는 확인하지 않았습니다. 실제 센서가 가정과 다르면 학습 효과도 줄어듭니다.',24,0,MUT);return c.out()
T=[('intro',0,7.),('zoom',0,11.)]+[('scan',j,1.6 if j<n0 else .95) for j in range(N)]+[('cmp',0,7.5),('sum',0,12.)]
V.FR=[(k,j,(i+.5)/round(d*30)) for k,j,d in T for i in range(round(d*30))]
V.frame=lambda i:(lambda k,j,u:V.scan(j,u) if k=='scan' else dict(intro=intro,zoom=zoom,cmp=cmpr,sum=summ)[k](u))(*V.FR[i])
if __name__=='__main__':
    if sys.argv[1]=='test':
        from PIL import Image
        print(len(V.FR)/30,SD,{k:(v['map0'],v['map1'],sum(v['icp'])) for k,v in V.S.items()});a=Image.new('RGB',(1920,1620))
        for n,(k,j,u) in enumerate([('intro',0,.9),('zoom',0,.95),('scan',3,.8),('scan',12,.85),('cmp',0,.9),('sum',0,.9)]):
            i=min(range(len(V.FR)),key=lambda i:(V.FR[i][0]!=k,abs(V.FR[i][1]-j),abs(V.FR[i][2]-u)));f=V.frame(i);f.save(f'{k}{j}.png');a.paste(f.resize((956,538)),((n%2)*960,(n//2)*540))
        a.save('sheet.png')
    else:
        e=np.linspace(0,len(V.FR),33).astype(int)
        with Pool(4) as p:assert not any(p.map(V.part,[(i,e[i],e[i+1]) for i in range(32)],chunksize=1))
        subprocess.check_call(['ffmpeg','-y','-loglevel','error','-f','concat','-i','l.txt','-c','copy','-movflags','+faststart','mesh-learning-compare.mp4'])
