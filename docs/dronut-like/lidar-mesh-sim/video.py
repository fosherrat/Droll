import numpy as np,json,sys,subprocess,rooms as R,slam as m
from PIL import Image,ImageDraw,ImageFont
import koreanize_matplotlib,os
from multiprocessing import Pool
FD=os.path.dirname(koreanize_matplotlib.__file__)+'/fonts/';W,H,Q,FPS=1920,1080,2,30
_f={}
def F(s,b=0):
    if (s,b) not in _f:_f[s,b]=ImageFont.truetype(FD+('NanumGothicBold.ttf' if b else 'NanumGothic.ttf'),s*Q)
    return _f[s,b]
INK,MUT,OK,BAD,MISS,LINE=(20,33,38),(90,106,112),(0,128,136),(208,24,104),(226,140,0),(214,221,223)
TINT=[(232,243,242),(253,240,220),(230,237,248),(226,224,232)]
ZN=[[(0,0,2.2,7.6)],[(2.2,0,5.4,.9)],[(5.4,0,10.5,7.6)],[(2.2,4.2,5.4,7.6)]]
SEED=15;S={k:R.sim(k,SEED) for k in('asis','fix')};AV=json.load(open('rooms.json'));n0=len(R.WP);N=n0*2+1
SEC=[R.WP[i%n0][2] for i in range(N)]
CAP=['벽이 0.6~2 m에 있으면, 설정을 바꾼 쪽은 메쉬 너머 벽을 잘 봅니다','벽이 0.6 m보다 가까우면 메쉬와 벽 신호가 섞여, 설정을 바꿔도 놓치는 벽이 늘어납니다','넓은 곳도 대체로 읽지만, 벽이 3 m를 넘으면 신호가 약해집니다','어두운 벽은 빛을 적게 돌려줘, 1.5 m 정도만 떨어져도 놓치기 시작합니다']
class C:
    def __init__(s):s.i=Image.new('RGB',(W*Q,H*Q),'white');s.d=ImageDraw.Draw(s.i)
    def t(s,x,y,a,z=28,b=0,c=INK,an='la'):s.d.text((x*Q,y*Q),a,font=F(z,b),fill=c,anchor=an)
    def r(s,x,y,w,h,c):s.d.rectangle([x*Q,y*Q,(x+w)*Q,(y+h)*Q],fill=c)
    def l(s,P,c,w=2):s.d.line([(a*Q,b*Q) for a,b in P],fill=c,width=int(w*Q))
    def o(s,x,y,r,fill=None,line=None,w=2):s.d.ellipse([(x-r)*Q,(y-r)*Q,(x+r)*Q,(y+r)*Q],fill=fill,outline=line,width=int(w*Q))
    def out(s):return s.i.reduce(Q)
class Map:
    def __init__(s,x,y,k):s.x,s.y,s.k=x,y,k      # world origin at left-bottom corner (x,y)
    def __call__(s,p):return s.x+p[0]*s.k,s.y-p[1]*s.k
    def floor(s,c,names=False):
        for i,z in enumerate(ZN):
            for a,b,e,f in z:q=s((a,f));c.r(*q,(e-a)*s.k,(f-b)*s.k,TINT[i])
        q=s((2.2,4.2));c.r(*q,3.2*s.k,3.3*s.k,(236,238,239))
        for p,q,h in zip(R.P0,R.P1,R.RH):c.l([s(p),s(q)],(0,0,0) if h<.5 else (128,140,145),7 if h<.5 else 4)
    def pts(s,c,P,col,r=1.8,hollow=False):
        for p in P:
            x,y=s(p);c.o(x,y,r,None if hollow else col,col if hollow else None,1)
    def drone(s,c,p,mesh=True):
        x,y=s(p);c.o(x,y,.142*s.k+2,None,INK,2);c.o(x,y,.085*s.k,INK)
PX={'asis':Map(82,828,72),'fix':Map(1032,828,72)}
NAME={'asis':('실패: 논문 방식 그대로',BAD),'fix':('성공: 두 번째 표적 사용 + 15 cm 필터',OK)}
# ---------- timeline
T=[('plan',0,5.5),('mech',0,8.5)]+[('scan',j,2.0 if j<n0 else 1.15) for j in range(N)]+[('cmp',0,8.),('sum',0,11.)]
FR=[(k,j,(i+.5)/round(d*FPS)) for k,j,d in T for i in range(round(d*FPS))]
ease=lambda u:float(np.clip(u,0,1)**2*(3-2*np.clip(u,0,1)))
_b={}
def layer(k,X,upto,key):   # background with all finished scans
    if _b.get(k,(None,))[0]!=key:
        c=C();M=PX[k];M.floor(c);s=S[k]['scans']
        for i in range(upto):
            g=s[i]['good'];P=m.ap(X[i],s[i]['P']);M.pts(c,P[g][::2],OK,1.7);M.pts(c,P[~g][::2],BAD,1.7)
        for i in range(upto):M.pts(c,m.ap(X[i],s[i]['M'])[::2] if k=='fix' else s[i]['M'][:0],MISS,2.6)
        x0=0 if k=='asis' else 950
        _b[k]=(key,c.i.crop((x0*Q,130*Q,(x0+960)*Q,900*Q)),x0)
    return _b[k][1],_b[k][2]
def header(c,k,extra,col=MUT):
    x=60 if k=='asis' else 1010;c.t(x,136,NAME[k][0],31,1,NAME[k][1]);c.t(x+850,142,extra,25,0,col,'ra')
def bars(c,k,j,u):
    x=60 if k=='asis' else 1010;c.t(x,908,'벽을 맞게 읽은 비율 (구간별)',21,0,MUT)
    for q in range(4):
        a=[S[k]['scans'][i]['acc'] for i in range(j+(u>.95)) if SEC[i]==q];X=x+q*215;on=SEC[min(j,N-1)]==q and u<=1
        c.t(X,938,R.SEC[q],24,on);c.r(X,974,195,20,LINE)
        if a:v=np.mean(a);c.r(X,974,195*v,20,NAME[k][1]);c.t(X,1000,f'{v*100:.0f}%',30,1)
def legend(c):
    x=60;y=1056
    for col,h,a in((OK,0,'맞게 잰 벽'),(BAD,0,'15 cm 넘게 틀린 점'),(MISS,0,'못 읽은 벽')):
        c.o(x+7,y,7,None if h else col,col if h else None,2.5);c.t(x+24,y,a,21,0,MUT,'lm');x+=60+len(a)*21
    c.t(1860,y,'시뮬레이션 (실물 미확인) · 메쉬까지 40 mm · 점과 벽이 어긋난 만큼이 위치 오차',21,0,MUT,'rm')
def scan(j,u):
    c=C();tr=.3 if j<n0 else .25;en=.93 if j<n0 else .7
    for k in('asis','fix'):
        s=S[k];sc=s['scans'][j];hp=s['hist'][max(j-1,0)];hn=s['hist'][j]
        if j>=n0 and u>en:
            a=ease((u-en)/(1-en));X=hp+(hn-hp)*a;im,x0=layer(k,X,j+1,('b',j,round(a,3)))
        else:X=hp;im,x0=layer(k,X,j,('a',j))
        c.i.paste(im,(x0*Q,130*Q))
    c.r(0,0,W,132,'white')
    q=SEC[j];lap='첫 번째 바퀴: 지도 만들기' if j<n0 else '두 번째 바퀴: 아는 곳을 다시 보고 지도 보정'
    c.t(60,28,R.SEC[q],46,1);c.t(60+len(R.SEC[q])*46+30,44,CAP[q],29);c.t(1860,92,lap,24,0,MUT,'ra')
    for k in('asis','fix'):
        s=S[k];sc=s['scans'][j];M=PX[k];hp=s['hist'][max(j-1,0)];X=hp if not(j>=n0 and u>en) else hp+(s['hist'][j]-hp)*ease((u-en)/(1-en))
        if u<tr and j:
            a=ease(u/tr);p=X[j-1]+(X[j]-X[j-1])*a;M.drone(c,p)
        else:
            f=min(14,int((u-tr)/(min(en,.93)-tr)*15));P=m.ap(X[j],sc['P']);g=sc['good'];o=M(X[j])
            if u<en:
                now=(sc['fr']<=f)&(sc['fr']>f-2)
                for z,h in zip(P[now],g[now]):c.l([o,M(z)],(120,200,200) if h else (240,150,190),1)
                done=sc['fr']<=f;M.pts(c,P[done&g],OK,2.3);M.pts(c,P[done&~g],BAD,2.3);M.pts(c,m.ap(X[j],sc['M'][sc['mf']<=f]),MISS,3.2)
            M.drone(c,X[j])
        ic=s['icp'];e,col='',MUT
        if j>=n0:
            d=ic[:j-n0+(u>en)];e=f'위치 맞춤 성공 {sum(d)} / {len(d)}'
            if u>en:
                good=ic[j-n0];e=('맞춤 성공  ' if good else '맞춤 실패  ')+f'{sum(d)} / {len(d)}';col=OK if good else BAD
        header(c,k,e,col);bars(c,k,j,u)
    legend(c);return c.out()
def plan(u):
    c=C();M=Map(120,960,98);M.floor(c)
    c.t(60,34,'메쉬 구 안에서 거리센서로 지도를 만들 수 있을까?',48,1);c.t(60,98,'같은 방, 같은 비행을 두 가지 방식으로 비교합니다',29,0,MUT)
    w=np.array([p[:2] for p in R.WP]+[R.WP[0][:2]]);a=ease((u-.12)/.8)*(len(w)-1);i=int(min(a,len(w)-2));p=w[i]+(w[i+1]-w[i])*(a-i)
    c.l([M(z) for z in [*w[:i+1],p]],OK,4);M.drone(c,p)
    for q,(n,t,y) in enumerate((('보통 방','벽까지 1~2 m, 밝은 벽',250),('좁은 복도','폭 0.9 m, 벽이 바로 옆',400),('넓은 홀','벽까지 최대 5 m, 상자와 기둥',550),('어두운 방','반사율 17%의 어두운 벽',700))):
        c.r(1240,y,46,88,TINT[q]);c.t(1310,y+2,n,34,1);c.t(1310,y+50,t,27,0,MUT)
    for q,(x,y) in enumerate(((.55,6.6),(3.0,1.25),(6.0,7.0),(2.5,7.0))):c.t(*M((x,y)),R.SEC[q],26,1,an='lm')
    return c.out()
def mech(u):
    c=C();c.t(60,34,'센서 바로 앞의 메쉬 살이 벽보다 훨씬 강하게 반사합니다',44,1);c.t(60,98,'성공과 실패는 이 가까운 신호를 어떻게 처리하느냐에서 갈립니다',29,0,MUT)
    for n,(k,y0) in enumerate((('asis',330),('fix',740))):
        c.t(60,y0-150,NAME[k][0],33,1,NAME[k][1]);x0,x1,x2=130,330,1040
        c.d.polygon([(x0*Q,y0*Q),(x2*Q,(y0-95)*Q),(x2*Q,(y0+95)*Q)],fill=(238,244,245))
        c.r(x0-60,y0-32,60,64,INK);c.t(x0-30,y0+44,'센서',24,0,MUT,'ma')
        for h in(-62,-8,46):c.r(x1,y0+h,12,16,(186,160,110))
        c.t(x1+6,y0+76,'메쉬 살 (4 cm)',24,0,MUT,'ma');c.r(x2,y0-110,16,220,(128,140,145));c.t(x2-14,y0+112,'벽 (1 m)',24,0,MUT,'ra')
        v=(u*2.2)%1.1
        if v<1:
            f=lambda a:(x0+(a/.5)*(x2-x0)) if a<.5 else x2-(a-.5)/.5*(x2-x0)
            c.o(f(v),y0+14,9,OK)
            if v<.14:c.o(x0+v/.14*(x1-x0),y0-1,9,BAD)
            elif v<.28:c.o(x1-(v-.14)/.14*(x1-x0),y0-1,15,BAD)
        gx,gy=1180,y0+80;c.l([(gx,gy),(gx+640,gy)],INK,2);c.r(gx+34,gy-165,22,165,BAD);c.r(gx+430,gy-48,22,48,OK);c.t(gx+66,gy-165,'메쉬 신호',24,0,BAD);c.t(gx+441,gy-84,'벽 신호',24,0,OK,'ma');c.t(gx+640,gy+10,'거리',22,0,MUT,'ra')
        if k=='asis':c.t(gx,gy+44,'가장 강한 하나만 읽음 → 4 cm를 벽으로 착각',28,1,BAD)
        else:
            c.l([(gx+110,gy-140),(gx+110,gy)],MUT,2);c.l([(gx+20,gy-175),(gx+76,gy+4)],INK,5);c.t(gx+120,gy-122,'15 cm 안은 버림',23,0,MUT);c.t(gx,gy+44,'그다음 신호를 읽음 → 1 m 벽을 찾음',28,1,OK)
    c.t(60,1030,'두 번째 신호를 실제 센서가 내놓는지는 가정이며, 책상 시험으로 확인해야 합니다',25,0,MUT);return c.out()
def cmpr(u):
    c=C();a=ease((u-.35)/.25);a=round(a,2)
    for k in('asis','fix'):
        s=S[k];X=s['od']+(s['hist'][-1]-s['od'])*a;im,x0=layer(k,X,N,('c',a));c.i.paste(im,(x0*Q,130*Q))
    c.r(0,0,W,132,'white');c.t(60,28,'보정 전' if a<.5 else '보정 후',46,1);c.t(290,44,'주행하며 쌓인 위치 오차를 두 바퀴째 스캔으로 바로잡은 결과입니다',29)
    for k in('asis','fix'):
        s=S[k];header(c,k,'');x=60 if k=='asis' else 1010
        for i,(n,v) in enumerate((('보정 전 지도 오차',s['map0']),('보정 후 지도 오차',s['map1']))):
            if i and a<1:continue
            c.t(x+i*330,912,n,25,0,MUT);c.t(x+i*330,946,f'{v*100:.0f} cm',54,1,NAME[k][1] if i else INK)
        if a==1:c.t(x+660,950,'나아지지 않음' if k=='asis' else '크게 줄어듦',29,1,NAME[k][1])
    legend(c);return c.out()
def summ(u):
    c=C();c.t(60,34,'언제 되고, 언제 안 되나',48,1);c.t(60,98,'벽을 맞게 읽은 비율. 난수를 바꿔 40번 비행한 평균',29,0,MUT)
    V=[('메쉬 없음','none',(128,140,145)),('설정 변경','fix',OK),('논문 그대로','asis',BAD)];g=ease(u/.15)
    for q in range(4):
        y=170+q*175;c.t(60,y+44,R.SEC[q],36,1)
        for i,(n,k,col) in enumerate(V):
            v=AV[k]['acc'][q];c.t(470,y+i*44+17,n,25,0,MUT,'rm');c.r(490,y+i*44,620*v*g,32,col);c.t(500+620*v*g,y+i*44+17,f'{v*100:.0f}%',26,1,INK,'lm')
        a,b=[('잘 됨','벽이 0.6~2 m, 밝은 벽'),('약해짐','벽이 0.6 m 안쪽이면 두 신호가 섞임'),('대체로 됨','3 m 넘는 벽부터 신호가 약해짐'),('약해짐','어두운 벽은 1.5 m부터 놓침')][q]
        c.t(1240,y+20,a,33,1,OK if q in(0,2) else (178,100,0));c.t(1240,y+66,b,26)
    c.l([(60,882),(1860,882)],LINE,2)
    f=lambda k:f"{AV[k]['map0']*100:.0f} → {AV[k]['map1']*100:.0f} cm"
    c.t(60,902,'지도 오차 (보정 전 → 후)',26,0,MUT)
    for i,(n,k,col) in enumerate(V):c.t(60+i*600,944,n,26,0,MUT);c.t(60+i*600+150,934,f(k),38,1,col)
    c.t(60,1022,'논문 방식은 모든 구간에서 실패합니다. 시뮬레이션 결과이며 실제 센서로는 아직 확인하지 않았습니다.',26);return c.out()
def frame(i):
    k,j,u=FR[i];return dict(plan=plan,mech=mech,cmp=cmpr,sum=summ)[k](u) if k!='scan' else scan(j,u)
def part(a):
    n,lo,hi=a;p=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r',str(FPS),'-i','-','-c:v','libx264','-threads','1','-preset','veryfast','-crf','19','-pix_fmt','yuv420p',f'part{n:02d}.mp4'],stdin=subprocess.PIPE)
    last=None
    for i in range(lo,hi):p.stdin.write(frame(i).tobytes())
    p.stdin.close();return p.wait()
if __name__=='__main__':
    if sys.argv[1]=='test':
        import time
        print(len(FR)/FPS,'s',{k:(S[k]['map0'],S[k]['map1'],sum(S[k]['icp'])) for k in S})
        for n,(k,j,u) in enumerate([('plan',0,.9),('mech',0,.3),('scan',2,.8),('scan',12,.9),('scan',24,.99),('cmp',0,.9),('sum',0,.9)]):
            t=time.time();i=min(range(len(FR)),key=lambda i:(FR[i][0]!=k,abs(FR[i][1]-j),abs(FR[i][2]-u)));frame(i).save(f't{n}.png');print(k,round(time.time()-t,2))
    else:
        e=np.linspace(0,len(FR),33).astype(int)
        with Pool(4) as p:print(p.map(part,[(i,e[i],e[i+1]) for i in range(32)],chunksize=1))
        open('l.txt','w').write(''.join(f"file 'part{i:02d}.mp4'\n" for i in range(32)))
        subprocess.check_call(['ffmpeg','-y','-loglevel','error','-f','concat','-i','l.txt','-c','copy','-movflags','+faststart','mesh-lidar-compare.mp4'])
