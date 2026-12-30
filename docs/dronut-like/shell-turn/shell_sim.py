"""껍질만 돌리는 드론 MuJoCo 시뮬레이션. 본체(프로펠러, 카메라)는 늘 똑바로, 틀과 바퀴 껍질이 카메라 축(y)으로 90도 돈다.
틀 각도 0 = 비행(바퀴 수평), 90 = 구르기(바퀴 수직). 카메라 앞 = -y. 추정값은 P 에 모음.  python3 shell_sim.py switch|roll|slope|step|turn|land"""
import numpy as np, mujoco, sys
G=9.81; DT=.001
P=dict(rho=.118,e=.0141,M=.860,sh=.346,gap=.026,   # 본체 공 반지름, 전체 무게중심 아래, 본체/껍질 무게 (size 계산)
    mu=.6,mu_skid=.15,crr=.03,skid=True,xs=.057,ey=-.0005,   # 마찰, 구름저항, 받침 거리 (추정), 앞쏠림(부품을 뒤로 옮겨 맞출 목표값, 지금 배치는 -1.9 mm)
    tq=.25,kp=4.,kd=.12, stall=.64,w0=5.2,bear=.01, Tmax=19.6,tau=.08)     # 틀 회전 모터 최대 토크, 띠 모터 (바퀴에서 본 값, 추정)
FOOT=.008   # 극의 평평한 발 반지름
def bowl(R,b,s):
    z=R*np.sin(np.linspace(np.arcsin(b/R),np.arccos(FOOT/R),34)); o=[]
    for zz in z:
        for a in np.arange(90)*2*np.pi/90: o+=[np.sqrt(R*R-zz*zz)*np.cos(a),np.sqrt(R*R-zz*zz)*np.sin(a),s*zz]
    return ' '.join(f'{v:.5f}' for v in o)
def xml(p,steps=(),extra=('','',''),hide=0):
    R=p['rho']+.015; b=p['gap']/2; tot=p['M']+p['sh']; ec=p['e']*tot/p['M']; bm=.115; rm=p['sh']-2*bm; Rc=np.sqrt(R*R-b*b); sk=''
    if p['skid']:
        for n,s,r,a in (('rear',1,np.hypot(Rc,p['xs'])-.0055,np.arctan2(p['xs'],Rc)),('front',-1,R+.002,np.radians(40))): sk+=f'<geom name="{n}" type="sphere" size=".005" pos="{r*np.cos(a):.5f} {s*r*np.sin(a):.5f} 0" priority="1" friction="{p["mu_skid"]} .001 .0001" mass="0" rgba=".91 .5 .17 1"/>'
    st=''.join(f'<geom type="box" pos="0 {-y} {h/2}" size="1 {w/2} {h/2}" friction="{p["mu"]} .003 .0001" rgba=".62 .52 .4 1"/>' for y,w,h in steps)
    bw=lambda n,s:f'''<body name="{n}"><joint name="{n}" axis="0 0 1" frictionloss="{p['bear']}" armature=".0004"/><inertial pos="0 0 {s*.035}" mass="{bm}" diaginertia=".0008 .0008 .0012"/>
<geom name="g{n}" type="mesh" mesh="b{n}" mass="0" condim="4" friction="{p['mu']} .002 .0001" rgba=".2 .55 .6 {0 if hide else .35}"/>{extra[1 if s>0 else 2]}</body>'''
    return f'''<mujoco><option timestep="{DT}" integrator="implicitfast" cone="elliptic" impratio="5"/><compiler angle="radian"/>
<visual><global offwidth="1280" offheight="720"/><quality shadowsize="4096"/><headlight ambient=".45 .45 .45" diffuse=".35 .35 .35"/></visual>
<asset><mesh name="bA" vertex="{bowl(R,b,1)}"/><mesh name="bB" vertex="{bowl(R,b,-1)}"/>{extra[0]}
<texture name="s" type="skybox" builtin="gradient" rgb1=".93 .95 .96" rgb2=".75 .8 .84" width="64" height="256"/><texture name="g" type="2d" builtin="checker" rgb1=".83 .85 .86" rgb2=".74 .77 .79" width="512" height="512"/><material name="g" texture="g" texrepeat="20 20"/></asset>
<worldbody><light pos="1 -2 4" dir="-.25 .45 -1" diffuse=".7 .7 .7"/><geom name="floor" type="plane" size="10 10 .1" material="g" friction="{p['mu']} .001 .0001"/>{st}
<body name="core" pos="0 0 {R+.001}"><freejoint/><inertial pos="0 {p['ey']} {-ec:.5f}" mass="{p['M']}" diaginertia=".0032 .0042 .0045"/>{p.get('corevis','')}
<body name="ring"><joint name="ring" axis="0 1 0" damping=".002" armature=".0002" range="-.35 1.92" limited="true"/><inertial pos="0 0 0" mass="{rm}" diaginertia=".0008 .0008 .0015"/>{sk}{p.get('ringvis','')}
{bw('A',1)}{bw('B',-1)}</body></body></worldbody>
<actuator><motor joint="ring"/><motor joint="A"/><motor joint="B"/></actuator></mujoco>'''
class Sim:
    def __init__(s,p=None,ang=0.,steps=(),slope=0.,frame=None,Rc=None,z=None,**kw):
        s.p={**P,**(p or {})}; s.m=mujoco.MjModel.from_xml_string(xml(s.p,steps,**kw)); s.d=mujoco.MjData(s.m); s.frame=frame
        s.m.opt.gravity[:]=[0,G*np.sin(slope),-G*np.cos(slope)]; s.d.qpos[7]=ang; s.tgt=ang; s.i=np.zeros(2); s.t=0; s.tqmax=0; s.c=s.m.body('core').id
        if Rc is not None: q=np.zeros(4); mujoco.mju_mat2Quat(q,np.asarray(Rc,float).ravel()); s.d.qpos[3:7]=q
        if z: s.d.qpos[2]=z
        mujoco.mj_forward(s.m,s.d)
    def lean(s): return np.degrees(np.arccos(np.clip(s.d.xmat[s.c][8],-1,1)))
    def shell(s):   # 바퀴 축이 수직에서 기운 각도: 0 비행, 90 구르기
        return np.degrees(np.arccos(np.clip(s.d.body('ring').xmat[8],-1,1)))
    def crr(s):   # 구름저항: 닿은 그릇의 수평 회전을 거스르는 토크 crr*N*R
        d=s.d; f=np.zeros(6); N={}; d.xfrc_applied[:]=0
        for i in range(d.ncon):
            c=d.contact[i]
            for n in 'AB':
                if s.m.geom('g'+n).id in (c.geom1,c.geom2): mujoco.mj_contactForce(s.m,d,i,f); N[n]=N.get(n,0)+abs(f[0])
        for n,v in N.items():
            b=s.m.body(n).id; w=d.cvel[b][:3]*[1,1,0]; k=np.linalg.norm(w); d.xfrc_applied[b,3:]=-s.p['crr']*min(v,25)*(s.p['rho']+.015)*w/(k+1e-9)*np.tanh(k/.04)
    def air(s):   # 추력, 베인 힘, 옆으로 움직일 때 흡입구 항력. 공력은 계산식(추정), CFD 아님
        s.T=getattr(s,'T',0.)+(np.clip(getattr(s,'Tc',0.),0,s.p['Tmax'])-getattr(s,'T',0.))*DT/s.p['tau']
        if s.T<.05: return
        d=s.d; R=d.xmat[s.c].reshape(3,3); s.v=getattr(s,'v',np.zeros(3)); s.v+=np.clip(np.asarray(getattr(s,'vc',np.zeros(3)))-s.v,-.01,.01)
        ve=np.sqrt(s.T/(1.2*.01254)); q=.5*1.2*ve*ve; k=2*q*3.*.0485*.036
        Fv=k*np.array([s.v[0],s.v[1],0]); vb=R.T@d.qvel[:3]; fr=-1.2*.01254*ve*np.array([vb[0],vb[1],0])
        F=np.array([0,0,s.T])+Fv+fr; c0=R.T@(d.xipos[s.c]-d.xpos[s.c]); M=np.cross([0,0,-.065]-c0,Fv)+np.cross([0,0,.055]-c0,fr)+np.cross(-c0,[0,0,s.T])+[0,0,2*k*.03*s.v[2]]
        d.xfrc_applied[s.c,:3]=R@F; d.xfrc_applied[s.c,3:]=R@M
    def fly(s,xy,z,free=True):
        """위치·높이 -> 기울기 -> 베인. free=False 면 바닥에 닿은 상태라 자세만 잡는다"""
        d=s.d; W=(s.p['M']+s.p['sh'])*G; R=d.xmat[s.c].reshape(3,3); a=.065-s.p['e']
        ac=np.clip(1.6*(np.asarray(xy)-d.qpos[:2])-2.2*d.qvel[:2],-1.2,1.2) if free else np.zeros(2)
        zb=np.array([ac[0]/G,ac[1]/G,1]); zb/=np.linalg.norm(zb); er=R.T@np.cross(R[:,2],zb); w=d.qvel[3:6]
        s.ie=np.clip(getattr(s,'ie',np.zeros(3))+er*DT*.6,-.03,.03) if free else getattr(s,'ie',np.zeros(3))
        al=60*(er+s.ie*5)-13*w; tau=.0068*al; q=max(s.T,2)/(2*.01254); k=2*q*3.*.0485*.036
        s.vc=np.clip([-tau[1]/a/k,tau[0]/a/k,-.004*w[2]/(2*k*.03)*3],-.35,.35)
        if not free: s.vc=np.zeros(3)   # 둥근 바닥에 닿은 동안 베인은 가운데: 접촉점 위를 밀어 오히려 넘어뜨린다
        if z is not None: s.iz=np.clip(getattr(s,'iz',0)+(z-d.qpos[2])*DT*1.5,-1.5,1.5); s.Tc=(W+1.2*(5*(z-d.qpos[2])-3.6*d.qvel[2])+s.iz)/max(.8,R[2,2])
        s.step()
    def step(s,u=None,n=1):
        for _ in range(n):
            q,w=s.d.qpos[7],s.d.qvel[6]; T=np.clip(s.p['kp']*(s.tgt-q)-s.p['kd']*w,-s.p['tq'],s.p['tq']); s.tqmax=max(s.tqmax,abs(T))
            wb=s.d.qvel[7:9]; s.d.ctrl[:]=[T,*(s.p['stall']*(np.clip(u if u is not None else (0,0),-1,1)-wb/s.p['w0']))]
            s.crr(); s.air(); mujoco.mj_step(s.m,s.d); s.t+=DT
            if s.frame: s.frame(s)
    def drive(s,v,yaw=0.):
        p=s.p; R=p['rho']+.015; b=p['gap']/2+.004; ax=s.d.body('ring').xmat.reshape(3,3)[:,2]; wz=s.d.cvel[s.c][2]
        s.y=np.clip(getattr(s,'y',0)+(yaw-wz)*.002*3,-4,4) if yaw else 0.
        tg=(v+np.array([-1,1])*(yaw+s.y)*b*np.sign(ax[0]))/R*np.sign(ax[0])
        e=tg-s.d.qvel[7:9]; s.i=np.clip(s.i+e*.006,-.6,.6); s.step((.25*e+s.i)/p['stall']+s.d.qvel[7:9]/p['w0'],2)
def swstep(s,to,m):
    """전환 한 걸음. m 은 상태 dict(ln, done, t0). 본체 IMU 와 틀 각도 센서로 껍질 각도를 안다"""
    rate,maxl=60.,75.; sg=1 if to else -1; R=s.d.xmat[s.c].reshape(3,3); f=-R[:,1]*[1,1,0]; f/=np.linalg.norm(f); right=np.cross(f,[0,0,1.])
    core=np.degrees(np.arctan2(-R[:,2]@right,R[2,2])); sh=core+np.degrees(s.d.qpos[7]); w=np.degrees(s.d.cvel[s.m.body('ring').id][:3]@-f)
    E=(to-sh)*sg-.3*w*sg; ln=m['ln']
    if abs(to-sh)<3 and abs(w)<8: m['done']=m['done'] or (s.t-m['t0'] if to else None)
    want=0 if abs(to-sh)<3 else np.clip(4*E,-maxl,maxl); m['ln']=ln+(np.clip(want-ln,-rate*DT,rate*DT) if abs(want)>abs(ln) or want*ln<0 else np.clip(want-ln,-150*DT,150*DT))
    if to==0 and abs(sh)<3.4 and abs(w)<25: m['done']=m['done'] or s.t-m['t0']
    s.tgt=np.radians(to) if m['done'] else np.radians(np.clip(sh+sg*m['ln'],-18,108)); s.step()
def switch(p=None,to=90,frame=None,T=9.):
    """본체를 기울여(75도까지) 껍질을 굴린 뒤 다시 세운다"""
    s=Sim(p,ang=np.radians(90-to),frame=frame); [s.step() for _ in range(300)]; mx=0; x0=s.d.qpos[:2].copy(); s.tqmax=0; m=dict(ln=0.,done=None,t0=s.t)
    while s.t-m['t0']<T: swstep(s,to,m); mx=max(mx,s.lean())
    return dict(ok=bool(abs(s.shell()-to)<6 and s.lean()<6),shell=s.shell(),lean=s.lean(),maxlean=mx,t=m['done'] or -1,move=float(np.hypot(*(s.d.qpos[:2]-x0))),tq=s.tqmax)
def mission(p=None,frame=None,h=.6,gust=0.,log=None):
    """구르기 -> 전환 -> 이륙 -> 앞으로 비행 -> 착륙 -> 전환 -> 구르기. 프로펠러 역회전 없음"""
    s=Sim(p,ang=np.pi/2,frame=frame); R0=s.p['rho']+.015; out={}; say=lambda n:(setattr(s,'stage',n),log and log(n,s))
    say('구르기'); [s.step() for _ in range(150)]; t=s.t
    while s.t-t<2.2: s.drive(.35*min(1,(s.t-t)/.6)*min(1,max(0,(2.0-(s.t-t))/.5)))
    say('전환: 구르기 → 비행'); s.i[:]=0; m=dict(ln=0.,done=None,t0=s.t)
    while s.t-m['t0']<11 and not (m['done'] and s.t-m['t0']>m['done']+1.2): swstep(s,0,m)
    out['toF']=(bool(m['done']),round(float(s.shell()),1),round(float(s.lean()),1))
    if not m['done'] or s.shell()>10: out['ok']=False; out['why']='비행 전환 안 됨, 시동 금지'; return out
    say('이륙'); xy=s.d.qpos[:2].copy(); t=s.t; mxl=0
    while s.t-t<2.6:
        k=s.t-t; up=s.d.qpos[2]>R0+.004
        if up or getattr(s,'up',False): s.up=True; s.fly(xy,R0+.05+(h-.05)*min(1,max(0,k-.4)/1.8))
        else: s.fly(xy,None,free=False); s.Tc=(.3 if k<.4 else 1.35)*(s.p['M']+s.p['sh'])*G   # 바닥에서는 약하게 돌리다 한 번에 뜬다
        mxl=max(mxl,s.lean())
    say('앞으로 비행'); t=s.t; f=-s.d.xmat[s.c].reshape(3,3)[:2,1]; tx=xy.copy()
    while s.t-t<4.5:
        k=min(1,(s.t-t)/2.8); s.g=gust; tx=xy+f*.9*k
        if gust and 1.<s.t-t<1.4: s.d.qvel[0]+=gust*DT/(s.p['M']+s.p['sh'])
        s.fly(tx,R0+h); mxl=max(mxl,s.lean())
    out['err']=round(float(np.hypot(*(s.d.qpos[:2]-tx))),3); say('착륙'); t=s.t; z0=s.d.qpos[2]; hit=None; vz=0
    while s.t-t<7 and not (hit and s.t-hit>2.):
        if hit is None and s.d.ncon: hit=s.t; vz=s.d.qvel[2]; Th=s.T
        if hit is None: s.fly(tx,z0-.2*(s.t-t))
        else: s.Tc=Th*max(0,1-(s.t-hit)/.1); s.fly(tx,None,free=False)
        mxl=max(mxl,s.lean()) if hit is None else mxl
    s.Tc=0; s.vc=np.zeros(3); out['maxfly']=round(float(mxl),1); out['vz']=round(float(vz),2); out['landlean']=round(float(s.lean()),1)
    say('전환: 비행 → 구르기'); m=dict(ln=0.,done=None,t0=s.t)
    while s.t-m['t0']<11 and not (m['done'] and s.t-m['t0']>m['done']+.8): swstep(s,90,m)
    out['toR']=(bool(m['done']),round(float(s.shell()),1),round(float(s.lean()),1)); say('다시 구르기'); s.i[:]=0; t=s.t; p0=s.d.qpos[:2].copy()
    while s.t-t<2.2: s.drive(.35*min(1,(s.t-t)/.6))
    out['roll']=round(float(np.hypot(*(s.d.qpos[:2]-p0))),2); out['ok']=bool(m['done'] and out['roll']>.4 and s.lean()<30 and out['maxfly']<30 and out['landlean']<30); out['t']=round(s.t,1); return out
def straight(p=None,v=.4,T=5.,slope=0.,steps=(),frame=None):
    s=Sim(p,ang=np.pi/2,slope=slope,steps=steps,frame=frame); [s.step() for _ in range(150)]; y0=s.d.qpos[1]; mx=0; L=[]
    while s.t<T: s.drive(v*min(1,s.t/.8)); mx=max(mx,s.lean()); L.append((s.t,y0-s.d.qpos[1],s.lean(),abs(90-s.shell())))
    L=np.array(L); k=L[:,0]>T-1.5; return dict(dist=L[-1,1],v=np.polyfit(L[k,0],L[k,1],1)[0],lean=L[k,2].mean(),mx=mx,tip=L[:,3].max())
def turn(v,yaw,p=None,T=4.,frame=None):
    s=Sim(p,ang=np.pi/2,frame=frame); [s.step() for _ in range(150)]; L=[]; tip=0
    while s.t<T:
        k=min(1,s.t/.8); s.drive(v*k,yaw*k); f=-s.d.xmat[s.c].reshape(3,3)[:,1]; L.append((s.t,np.arctan2(f[1],f[0]))); tip=max(tip,s.lean())
    L=np.array(L); k=L[:,0]>T-1.5; return np.polyfit(L[k,0],np.unwrap(L[:,1])[k],1)[0],tip
def land(tilt,v,p=None,ax=0,T=3.,frame=None):
    a=np.radians(tilt); c,n=np.cos(a),np.sin(a); Rm=[[c,0,n],[0,1,0],[-n,0,c]] if ax==0 else [[1,0,0],[0,c,-n],[0,n,c]]
    s=Sim(p,Rc=Rm,z=P['rho']+.015+.03,frame=frame); s.d.qvel[ax]=v; mx=0
    while s.t<T: s.step(); mx=max(mx,s.lean())
    return s.lean(),mx
SZ={254:dict(rho=.112,e=.0065,sh=.332),260:dict(rho=.115,e=.0104,sh=.339),266:dict(rho=.118,e=.0141,sh=.346),274:dict(rho=.122,e=.0176,sh=.356)}
if __name__=='__main__':
    k=sys.argv[1]; q=dict(SZ[int(sys.argv[2])] if len(sys.argv)>2 else {})
    if len(sys.argv)>3: q['gap']=float(sys.argv[3])/1000
    if k=='switch':
        for c in (.01,.03,.05):
            for to in (90,0): r=switch({**q,'crr':c},to); print(sys.argv[2],'저항',c,'구르기로' if to else '비행으로','O' if r['ok'] else 'x',{a:round(float(b),2) for a,b in r.items() if a!='ok'},flush=True)
    if k=='mission': print(mission(q,log=lambda n,s:print(f'{s.t:5.1f}s {n} 높이 {s.d.qpos[2]*100:.0f}cm 기울기 {s.lean():.1f}'))); sys.exit()
    if k=='roll':
        for c in (.015,.03,.05):
            for sk in (True,False): r=straight({**q,'crr':c,'skid':sk}); print('받침' if sk else '진자',c,{a:round(float(b),2) for a,b in r.items()},flush=True)
    if k=='slope':
        for a in (3,5,8,12,15): print(a,round(straight(q,v=.3,T=4,slope=np.radians(a))['v'],2),flush=True)
    if k=='step':
        for h in (.004,.006,.008,.010,.012): print(h,[round(float(straight(q,v=v,T=T,steps=((.45,.03,h),))['dist']),2) for v,T in ((.4,3.),(.15,5.5))],flush=True)
    if k=='turn':
        for v,y in ((0,1.),(0,3.),(.2,1.),(.3,.5),(.3,1.),(.5,.5)): print(v,y,[round(float(x),2) for x in turn(v,y,q)],flush=True)
    if k=='land':
        for t in (5,10,20): print(t,[tuple(round(float(x),1) for x in land(t,v,q,ax)) for v in (0,.3) for ax in (0,1)],flush=True)
