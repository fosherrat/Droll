"""두 바퀴 띠 드론 MuJoCo 시뮬레이션 (구르기, 문턱, 방향 전환, 일어서기, 눕기).
띠 2개는 실제로 도는 관절, 카메라와 받침은 도는 부분이 아닌 본체에 붙어 있다.
본체 좌표: +Z 흡입구, -Y 카메라 앞, +X 구를 때 아래. 원점은 두 띠의 가운데. 추정값은 P 에 모음."""
import numpy as np, mujoco
DT=.001; G=9.81; RHO=1.2; A=np.pi*(.0645**2-.013**2)
P=dict(m=1.14, mb=.0495,           # 총무게, 띠 하나 무게 kg
    J=(.0043,.0054,.0061),         # 띠를 뺀 본체 관성 kg m2 (3D 모델 + 나사·전선 추정)
    e=0., ey=-.0022, zcg=-.0005,                 # 구를 때 아래쪽(+X) 치우침, 축 방향 무게중심 m
    R=.112, gap=.026, bw=.024, tw=.008, RS=.118,  # tw: 바닥에 닿는 고무 폭 (띠 바깥쪽)
    RF=.030, top=.121,
    skid=True, xr=.057, af=45., rf=.1257,  # 뒤 받침 거리, 앞 받침 각도와 반지름
    mu=.6, mu_skid=.15, crr=.03,   # 마찰, 구름저항 (추정)
    stall=.64, w0=5.83, bear=.01,  # 띠에서 본 정지 토크 Nm, 무부하 rad/s, 베어링·톱니 마찰 Nm
    Tmax=19.6, rev=.5, tau=.08)    # 최대 추력, 역회전 추력 비율 (추정), 모터 지연
def hull(p,s):
    pts=[]; z0=p['gap']/2+p['bw']+.002
    prof=[(min(.110,np.sqrt(p['RS']**2-z*z)),z) for z in np.linspace(z0,.0999,9)]
    if s<0: prof+=[(np.sqrt(p['RS']**2-z*z),z) for z in np.linspace(.104,np.sqrt(p['RS']**2-p['RF']**2),4)]
    else: prof+=[(np.sqrt(p['RS']**2-z*z),z) for z in np.linspace(.104,.1165,5)]+[(.006,p['top'])]
    for r,z in prof:
        for a in np.arange(64)*2*np.pi/64: pts+= [r*np.cos(a),r*np.sin(a),s*z]
    return ' '.join(f'{v:.5f}' for v in pts)
LIE=np.array([[0,-1,0],[0,0,1],[-1,0,0.]])   # 본체 +X 아래, -Y 앞(+x), +Z 옆(+y)
def Rq(R): q=np.zeros(4); mujoco.mju_mat2Quat(q,np.asarray(R,float).ravel()); return q
def rotz(a): c,s=np.cos(a),np.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
def rotx(a): c,s=np.cos(a),np.sin(a); return np.array([[1,0,0],[0,c,-s],[0,s,c]])
def model(p,steps=(),slope=0.,visual='',assets='',hide=False):
    mc=p['m']-2*p['mb']; k=p['m']/mc; c=(p['e']*k,p['ey']*k,p['zcg']*k); Jb=p['mb']*p['R']**2*.92; zb=p['gap']/2+p['bw']/2
    sk=''
    if p['skid']:
        ar=np.arctan2(p['xr'],p['R']); rr=np.hypot(p['R'],p['xr'])-.0005; af=np.radians(p['af'])
        for n,r,a in (('rear',rr-.005,ar),('front',p['rf']-.005,-af)):
            sk+=f'<geom name="{n}" type="sphere" size=".005" pos="{r*np.cos(a):.5f} {r*np.sin(a):.5f} 0" friction="{p["mu_skid"]} .001 .0001" priority="1" mass="0" rgba=".91 .5 .17 {0 if hide else 1}"/>'
    al=0 if hide else 1
    band=lambda n,s:f'''<body name="{n}" pos="0 0 {s*zb}"><joint name="{n}" axis="0 0 1" frictionloss="{p['bear']}" armature=".0004"/><inertial pos="0 0 0" mass="{p['mb']}" diaginertia="{Jb/2} {Jb/2} {Jb}"/>
<geom type="cylinder" size="{p['R']-.0015} {p['bw']/2}" contype="0" conaffinity="0" mass="0" rgba=".18 .5 .53 {al*.55}"/><geom name="g{n}" type="cylinder" size="{p['R']} {p['tw']/2}" pos="0 0 {s*(p['bw']-p['tw'])/2:.4f}" mass="0" friction="{p['mu']} .003 .0001" rgba=".18 .5 .53 {al*.55}"/><geom type="box" size=".012 .003 {p['bw']/2+.0004}" pos="{p['R']-.0118} 0 0" contype="0" conaffinity="0" mass="0" rgba="1 1 1 {al}"/>{visual if False else ''}</body>'''
    st=''.join(f'<geom type="box" pos="{x} 0 {h/2}" size="{w/2} 1 {h/2}" friction="{p["mu"]} .003 .0001" rgba=".62 .52 .4 1"/>' for x,w,h in steps)
    return f'''<mujoco><compiler angle="radian"/><option timestep=".001" integrator="implicitfast" cone="elliptic" impratio="5" gravity="{-G*np.sin(slope)} 0 {-G*np.cos(slope)}"/>
<visual><global offwidth="1280" offheight="720"/><quality shadowsize="4096"/><headlight ambient=".45 .45 .45" diffuse=".35 .35 .35"/></visual>
<asset><mesh name="ht" vertex="{hull(p,1)}"/><mesh name="hb" vertex="{hull(p,-1)}"/>{assets}
<texture name="sky" type="skybox" builtin="gradient" rgb1=".93 .95 .96" rgb2=".75 .8 .84" width="64" height="256"/>
<texture name="g" type="2d" builtin="checker" rgb1=".83 .85 .86" rgb2=".74 .77 .79" width="512" height="512"/><material name="g" texture="g" texrepeat="20 20"/></asset>
<worldbody><light pos="1 -2 4" dir="-.25 .45 -1" diffuse=".7 .7 .7"/><geom name="floor" type="plane" size="10 10 .1" material="g" friction="{p['mu']} .003 .0001"/>{st}
<body name="d" pos="0 0 .5"><freejoint/><inertial pos="{c[0]:.5f} {c[1]} {c[2]:.5f}" mass="{mc}" diaginertia="{p['J'][0]} {p['J'][1]} {p['J'][2]}"/>
<geom name="ht" type="mesh" mesh="ht" mass="0" condim="6" friction=".4 .003 {p["crr"]*p["RS"]:.5f}" rgba=".85 .84 .8 {al*.5}"/><geom name="hb" type="mesh" mesh="hb" mass="0" condim="6" friction=".4 .003 {p["crr"]*p["RS"]:.5f}" rgba=".85 .84 .8 {al*.5}"/>
<geom type="cylinder" size=".1 {p['gap']/2}" contype="0" conaffinity="0" mass="0" rgba=".25 .26 .3 {al}"/><geom name="cam" type="sphere" size=".009" pos="0 -.101 0" contype="0" conaffinity="0" mass="0" rgba=".1 .1 .9 {al}"/>{sk}{visual}
{band('A',1)}{band('B',-1)}</body></worldbody>
<actuator><motor joint="A"/><motor joint="B"/></actuator></mujoco>'''
class Sim:
    def __init__(s,p=None,R=LIE,z=None,steps=(),slope=0.,xy=(0,0),**kw):
        s.p={**P,**(p or {})}; s.m=mujoco.MjModel.from_xml_string(model(s.p,steps,slope,**kw)); s.d=mujoco.MjData(s.m); s.b=s.m.body('d').id
        s.d.qpos[:3]=[*xy,s.p['R'] if z is None else z]; s.d.qpos[3:7]=Rq(R); mujoco.mj_forward(s.m,s.d)
        s.T=0.; s.vane=np.zeros(2); s.t=0.; s.log=[]; s.frame=None; s.i=np.zeros(2); s.fz=np.zeros(2)
        s.bid=[s.m.body(n).id for n in 'AB']; s.gid=[s.m.geom('g'+n).id for n in 'AB']
    def R(s): return s.d.xmat[s.b].reshape(3,3)
    def pitch(s):   # 구를 때: 카메라가 위(+)/아래(-)로 돌아간 각도 (띠 축 둘레)
        x=s.R()[:,0]; f=np.cross(s.R()[:,2],[0,0,1.]); f/=max(1e-9,np.linalg.norm(f)); return np.degrees(np.arctan2(x@f,-x[2]))
    def tilt(s): return np.degrees(np.arccos(np.clip(s.R()[2,2],-1,1)))
    def step(s,u=(0,0),T=0.,vane=(0,0),n=1):
        """u: 띠 모터 전압 비율, T: 추력 명령 N(음수=역회전), vane: 두 축 베인 각 rad"""
        p,d=s.p,s.d
        for _ in range(n):
            w=d.qvel[6:8]; d.ctrl[:]=p['stall']*(np.clip(u,-1,1)-w/p['w0'])
            s.T+=(np.clip(T,-p['rev']*p['Tmax'],p['Tmax'])-s.T)*DT/p['tau']; s.vane+=np.clip(np.asarray(vane)-s.vane,-.01,.01)
            R=s.R(); d.xfrc_applied[:]=0; F=np.array([0,0,s.T]); M=np.zeros(3); com=d.xipos[s.b]; r0=R.T@(com-d.xpos[s.b])
            v=R.T@d.cvel[s.b][3:]*0+R.T@d.qvel[:3]
            if s.T>0:
                ve=np.sqrt(s.T/(RHO*A)); q=.5*RHO*ve*ve*.0485*.036
                Fv=2*q*3.*np.array([s.vane[0],s.vane[1],0]); F=F+Fv; M+=np.cross([0,0,-.049],Fv)
                fr=-RHO*A*ve*np.array([v[0],v[1],0]); F=F+fr; M+=np.cross([0,0,.087],fr)
            M-=np.cross(r0,F); d.xfrc_applied[s.b,:3]=R@F; d.xfrc_applied[s.b,3:]=R@M
            s.fz[:]=0; f=np.zeros(6)
            for i in range(d.ncon):
                c=d.contact[i]
                for k in (0,1):
                    if s.gid[k] in (c.geom1,c.geom2): mujoco.mj_contactForce(s.m,d,i,f); s.fz[k]+=abs(f[0])
            ax=R[:,2]
            for k in (0,1):   # 구름저항: 띠의 절대 회전 반대로 Crr N R
                wa=d.cvel[s.bid[k]][:3]@ax; d.xfrc_applied[s.bid[k],3:]-=ax*p['crr']*min(s.fz[k],20)*p['R']*np.tanh(wa/.1)*np.sqrt(max(0,1-ax[2]**2))
            mujoco.mj_step(s.m,d); s.t+=DT
            if s.frame: s.frame(s)
    def drive(s,v,yaw=0.,lim=None):
        """전진 속도 v m/s, 회전 rad/s. 모터 엔코더(상대 속도)와 본체 자이로만 쓴다. lim: 진자 방식의 합 토크 한계 Nm"""
        p=s.p; h=p['gap']/2+p['bw']-p['tw']/2; wz=s.d.cvel[s.b][2]; s.y=np.clip(getattr(s,'y',0)+(yaw-wz)*.002*2,-2,2) if yaw else 0; yaw=yaw+s.y
        tgt=(v+np.array([-1,1])*yaw*h)/p['R']
        wb=s.d.cvel[s.b][:3]@s.R()[:,2]; wabs=s.d.qvel[6:8]+wb; e=tgt-wabs
        s.i=np.clip(s.i+e*.002*3.,-.6,.6); tq=.25*e+s.i
        if lim:   # 진자 방식: 목표 기울기만큼만 토크를 주고 본체 흔들림을 줄인다
            s.j=np.clip(getattr(s,'j',0)+(v/p['R']-wabs.mean())*.002*.04,-.9*lim,.9*lim)
            tot=np.clip(.03*(v/p['R']-wabs.mean())+s.j,-.9*lim,.9*lim)+.03*wb; tq=np.full(2,tot/2)
        u=tq/p['stall']+s.d.qvel[6:8]/p['w0']; s.step(u,n=2)
def straight(p,v=.4,T=6.,slope=0.,steps=(),ramp=.8,lim=None,frame=None,**kw):
    s=Sim(p,steps=steps,slope=slope,**kw); s.frame=frame; L=[]
    for _ in range(100): s.step(n=1)
    x0=s.d.qpos[0]
    while s.t<T:
        s.drive(v*min(1,s.t/ramp),lim=lim); L.append((s.t,s.d.qpos[0]-x0,s.d.qvel[0],s.pitch(),abs(s.R()[2,2])))
    L=np.array(L); k=L[:,0]>T-2; un=np.degrees(np.unwrap(np.radians(L[:,3])))
    return dict(dist=L[-1,1],v=L[k,2].mean(),pitch=un[k].mean(),pmax=np.abs(un).max(),side=np.degrees(np.arcsin(L[:,4].max())),log=L)
def turn(p,v,yaw,T=5.):
    s=Sim(p); [s.step(n=1) for _ in range(100)]; L=[]
    while s.t<T:
        k=min(1,s.t/.8); s.drive(v*k,yaw*k); f=np.cross(s.R()[:,2],[0,0,1.]); L.append((s.t,*s.d.qpos[:2],np.arctan2(f[1],f[0]),abs(s.R()[2,2])))
    L=np.array(L); k=L[:,0]>T-2; h=np.unwrap(L[:,3]); return dict(yaw=np.polyfit(L[k,0],h[k],1)[0],side=np.degrees(np.arcsin(L[:,4].max())),log=L)
def rate(s,dt=.002):   # 기울기 각속도 rad/s (자이로로 잴 수 있는 값)
    th=np.radians(s.tilt()); r=(th-getattr(s,'th0',th))/dt; s.th0=th; s.rf=getattr(s,'rf',0)+.15*(r-getattr(s,'rf',0)); return s.rf
def stand(p,Trev,frame=None,T=6.,w=2.5):
    """누운 자세에서 역회전 추력으로 일어서기. 자이로 되먹임: 세워지는 속도를 w 로 맞추고, 다시 기울 때만 민다"""
    s=Sim(p); s.frame=frame; [s.step(n=1) for _ in range(200)]; t0=s.t; y0=s.d.qpos[:2].copy(); sl=0; tu=None; past=False
    while s.t-t0<T:
        t=s.t-t0; r=rate(s); th=s.tilt(); past|=th<65; ww=w*min(1,th/40+.15)
        c=Trev*np.clip(1+(-ww-r)*0 if not past else (r+ww)/1.0,0,1)*min(1,t/.3)
        if t>T-1.5 or (th<4 and abs(r)<.3): c=0
        s.step(T=-c if not (not past and t>2) else 0,n=2); sl=max(sl,np.hypot(*(s.d.qpos[:2]-y0)))
        if th>5: tu=t
    return dict(ok=bool(s.tilt()<5),tilt=s.tilt(),t=tu,slide=float(sl))
def lay(p,tilt=15.,drop=.03,vy=.2,frame=None,T=5.,w=1.6,az=0.,lag=0.):
    """낮게 떠서 +X(아래가 될 쪽)로 기울여 닿은 뒤, 추력(정/역)을 자이로 되먹임으로 조절해 90도로 천천히 눕힌다"""
    a=np.radians(tilt); c,s_=np.cos(a),np.sin(a); s=Sim(p,R=np.array([[c,0,s_],[0,1,0],[-s_,0,c]]),z=.118+drop); s.frame=frame
    W0=s.p['m']*G; s.T=W0*.9; s.d.qvel[0]=vy; hit=None; end=False; mx=0
    while s.t<T:
        r=rate(s); th=s.tilt()
        if hit is None and s.d.ncon: hit=s.t
        if hit: end|=bool((abs(th-90)<8 and abs(r)<.25) or s.t-hit>3.)
        rd=w*np.clip((88-th)/25,-1,1); f=.1*np.sign(88-th) if abs(th-90)>18 else 0
        c=W0*.9 if hit is None else 0 if end or (abs(th-90)<18 and abs(r)<1.) else W0*np.clip(f+.35*(rd-r),-.45,.6)
        s.step(T=c,n=2); mx=max(mx,th)
    R=s.R(); st='누움' if abs(R[2,2])<.06 else '섬' if R[2,2]>.97 else '거꾸로' if R[2,2]<-.5 else '중간'
    return dict(state=st,pitch=s.pitch(),travel=float(np.hypot(*s.d.qpos[:2])),max=mx,t=s.t)
def land(p,tilt,vy,hold=False,T=4.):
    a=np.radians(tilt); c,s_=np.cos(a),np.sin(a); s=Sim(p,R=np.array([[c,0,s_],[0,1,0],[-s_,0,c]]),z=.125); s.T=s.p['m']*G*.8; s.d.qvel[0]=vy
    while s.t<T: 
        hit=locals().get('hit',False) or s.d.ncon>0 or s.t>.1; r=rate(s); th=s.tilt()
        s.step(T=s.T if not hit else -.6*s.p['m']*G*np.clip(r+2.5*min(1,th/40+.15),0,1) if hold and s.t<T-1 and (th>4 or abs(r)>.3) else 0,n=2)
    return '섬' if s.tilt()<4 else f'{s.tilt():.0f}도'
def recover(p,az,u=.9,frame=None):
    """엉뚱한 방향으로 누웠을 때: 띠 모터로 본체를 받침 너머까지 돌린 뒤 천천히 전진한다"""
    s=Sim(p,R=LIE@rotz(np.radians(az)),z=.127); s.frame=frame; [s.step(n=1) for _ in range(300)]; p0=s.pitch(); x0=s.d.qpos[0]; t0=s.t; done=None
    while s.t-t0<4:
        if done is None and -20<s.pitch()<30: done=s.t; s.i[:]=0
        if done is None: s.step((u*min(1,(s.t-t0)/.2),)*2,n=2)
        else: s.drive(.1 if s.t-t0<3.3 else 0)
    return dict(before=p0,after=s.pitch(),move=s.d.qpos[0]-x0,side=s.tilt())
OK=lambda r:'O' if r['ok'] else 'x'
def T_flat(z):
    show=lambda n,r:print(f"{n:20s} 거리 {r['dist']:5.2f} m, 끝 속도 {r['v']:5.2f} m/s, 본체 기울기 평균 {r['pitch']:5.0f} / 최대 {r['pmax']:5.0f}도")
    print('== 평지 0.4 m/s 목표, 6초 (구름저항 3%)'); show('치우침 0, 받침 없음',straight(dict(skid=False,zcg=z)))
    for e in (.006,.010,.015): show(f'진자 e={e*1000:.0f} mm',straight(dict(skid=False,e=e,zcg=z),lim=P['m']*G*e,ramp=2.))
    for c in (.015,.05): show(f'받침, Crr {c*100:.1f}%',straight(dict(crr=c,zcg=z)))
    print('== 경사 (0.3 m/s 목표), 끝 속도')
    for sl in (2,3,5,8,12,14,16): print(f"  {sl:2d}도: 진자10mm {straight(dict(skid=False,e=.010,zcg=z),v=.3,T=5,slope=np.radians(sl),lim=P['m']*G*.01)['v']:5.2f} | 받침 {straight(dict(zcg=z),v=.3,T=5,slope=np.radians(sl))['v']:5.2f} m/s")
def T_step(z):
    print('== 문턱 (폭 30 mm 막대). 0.4 / 0.15 m/s 로 접근')
    for h in (.002,.004,.006,.008,.010,.012,.015):
        st=((.5,.03,h),); f=lambda q,v,lim=None:'통과' if straight(q,steps=st,v=v,T=3.5 if v>.3 else 6.5,lim=lim,ramp=1. if lim else .5)['dist']>.72 else '막힘'
        a=dict(skid=False,e=.010,zcg=z); L=P['m']*G*.01; print(f"  {h*1000:3.0f} mm: 진자10mm {f(a,.4,L)} / {f(a,.15,L)} | 받침 {f(dict(zcg=z),.4)} / {f(dict(zcg=z),.15)}",flush=True)
def T_turn(z):
    print('== 방향 전환')
    for v,y in ((0,1),(0,3),(.3,1),(.3,3),(.5,2),(.5,4),(.5,6)):
        r=turn(dict(zcg=z),v,y,T=4); print(f"  {v} m/s, 목표 {y} rad/s: 실제 {r['yaw']:.2f} rad/s, 옆 기울기 최대 {r['side']:.1f}도{' (넘어짐)' if r['side']>30 else ''}")
def T_rec(z):
    print('== 엉뚱한 방향으로 누운 뒤 띠 모터로 자세 찾기 (시작 카메라 각도 -> 끝)'); 
    for u in (.5,.9): print(f'  모터 {u*100:.0f}%:',', '.join(f"{r['before']:.0f}->{r['after']:.0f}{'!' if abs(r['side']-90)>10 else ''}" for r in (recover(dict(zcg=z),a,u) for a in range(-150,181,30))))
def T_stand(z,mu=.6): print(f"== 일어서기 무게중심 {z*1000:.0f} mm, 마찰 {mu}: ",', '.join(f"{T} N {OK(r)} {r['slide']*100:.0f}cm" for T in (3.,4.,5.,6.,7.,9.) for r in [stand(dict(zcg=z,mu=mu),T)]))
def T_land(z):
    for h in (False,True): print('== 똑바로 착륙,', '역회전 추력 되먹임 사용:' if h else '추력만 끔:             ',' || '.join(f'기울기 {tl}도: '+' '.join(land(dict(zcg=z),tl,v,h) for v in (0,.15,.3)) for tl in (3,6,10)))
def T_lay(z):
    o=f'== 눕기 무게중심 {z*1000:.0f} mm (열: 옆 속도 -.1, 0, .2, .4, .6)\n'
    for tl in (10,15,20,25): o+=f'  기울기 {tl}도: '+', '.join(f"{r['state']}({r['pitch']:.0f}도)" for v in (-.1,0,.2,.4,.6) for r in [lay(dict(zcg=z),tl,vy=v)])+'\n'
    print(o,end='')
if __name__=='__main__':
    import sys; z=float(sys.argv[2])/1000 if len(sys.argv)>2 else -.006
    globals()['T_'+sys.argv[1]](z,*map(float,sys.argv[3:]))
