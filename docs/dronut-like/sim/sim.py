"""1차 드론 본체 MuJoCo 비행 시뮬레이션.

강체 운동, 접촉, 서보 관절은 MuJoCo가 풀고, 공력은 아래 식으로 넣는다(전산유체해석 아님).
P 안의 값 중 '추정'은 추력 시험대에서 재서 바꿔야 한다.
"""
import json, os
import numpy as np, mujoco
H = os.path.dirname(os.path.abspath(__file__))
BODY = {n: json.load(open(f'{H}/{n}.json')) for n in ('body', 'body_before')}
RHO, G = 1.2, 9.81
P0 = dict(body='body', zfoot=-.137,   # body_before = 베인을 키우기 전
    A=np.pi * (.0645**2 - .013**2),   # 출구 면적
    Tmax=19.6,       # 최대 추력 N (추정)
    tau_m=.05,       # 모터 지연 s (추정)
    kq=.013,         # 프롭 토크/추력 m (추정)
    Sv=.0485 * .036, # 베인 1장 면적
    zv=-.076, rv=.038,
    cla=3.0,         # 베인 양력 기울기 1/rad (추정, 종횡비 2)
    stall=np.radians(20), kv=1.0,
    zram=.060,       # 옆바람 운동량 항력 작용 높이 (추정, 입구 바로 위)
    CdA=.024, zb=-.02,
    servo_rate=np.radians(600), tau_s=.02, delay=.012, slop=np.radians(.7),
    swirl=.004,      # 남은 회전류 토크 Nm (추정)
    dcg=(0., 0., 0.),# 무게중심 오차 m
    gyro=.02, att=np.radians(.3), pos=.01, vel=.03)
LIM = np.radians(25)
# ArduPilot 같은 구조: 위치 P > 속도 PI > 자세 P > 각속도 PID
K0 = dict(att=5.0, rp=14., ri=14., rd=.35, yatt=2.5, yp=6., yi=3., px=.9, vp=2.2, vi=.7, zp=1.5, zvp=5., zvi=2.5, tilt=np.radians(15), vmax=1.0)

def xml(p):
    B = BODY[p['body']]
    c = np.array(B['cg']) + p['dcg']; J = np.array(B['J'])
    mesh = lambda n, rgba: f'<geom type="mesh" mesh="{n}" rgba="{rgba}" contype="0" conaffinity="0" group="2" mass="0"/>'
    names = ['white', 'cover', 'dark', 'orange', 'prop_up', 'prop_low'] + [f'vane{i}' for i in range(4)]
    feet = ''.join(f'<geom type="sphere" size=".0027" pos="{.094*np.cos(a):.5f} {.094*np.sin(a):.5f} {p['zfoot']}" mass="0" rgba="0 0 0 0" friction="0.8 .01 .001" solref=".01 1"/>' for a in np.arange(16) * np.pi / 8)
    vanes = ''; dz = p['zv'] - P0['zv']; sz = p['Sv'] / P0['Sv']
    for i in range(4):
        a = i * np.pi / 2; u = np.round([np.cos(a), np.sin(a), 0], 6)
        vanes += f'<body name="v{i}" pos="0 0 {-.074 + dz}"><joint name="v{i}" axis="{u[0]} {u[1]} 0" range="-25 25" damping="2e-5" armature="2e-6"/><inertial pos="{u[0]*.038} {u[1]*.038} -.006" mass="1e-4" diaginertia="2e-7 2e-7 2e-7"/>{mesh(f"vane{i}", ".91 .5 .17 1")}</body>'
    return f'''<mujoco><compiler angle="degree" meshdir="{H}/meshes"/><option timestep=".001" integrator="implicitfast"/>
<visual><global offwidth="1280" offheight="720"/><quality shadowsize="4096"/><headlight ambient=".45 .45 .45" diffuse=".35 .35 .35"/></visual>
<asset>{''.join(f'<mesh name="{n}" file="{n}.stl" scale="1 1 {sz if n.startswith('vane') else 1}"/>' for n in names)}
<texture name="sky" type="skybox" builtin="gradient" rgb1=".93 .95 .96" rgb2=".75 .8 .84" width="64" height="256"/>
<texture name="g" type="2d" builtin="checker" rgb1=".83 .85 .86" rgb2=".76 .79 .8" width="512" height="512"/><material name="g" texture="g" texrepeat="12 12"/></asset>
<worldbody><light pos="1 -2 4" dir="-.25 .45 -1" diffuse=".7 .7 .7"/><geom type="plane" size="6 6 .1" material="g" friction="0.8 .01 .001"/>
<body name="d" pos="0 0 {-p["zfoot"] + .003}"><freejoint/><inertial pos="{c[0]} {c[1]} {c[2]}" mass="{B['mass']}" fullinertia="{J[0,0]} {J[1,1]} {J[2,2]} {J[0,1]} {J[0,2]} {J[1,2]}"/>
{mesh('white','.91 .9 .87 1')}{mesh('cover','.17 .48 .5 1')}{mesh('dark','.2 .21 .24 1')}{mesh('orange','.91 .5 .17 1')}{feet}
<body name="pu"><joint name="pu" axis="0 0 1" damping="0"/><inertial pos="0 0 .028" mass="1e-4" diaginertia="1e-7 1e-7 1e-7"/>{mesh('prop_up','.91 .5 .17 1')}</body>
<body name="pl"><joint name="pl" axis="0 0 1" damping="0"/><inertial pos="0 0 -.028" mass="1e-4" diaginertia="1e-7 1e-7 1e-7"/>{mesh('prop_low','.91 .5 .17 1')}</body>
{vanes}</body></worldbody>
<actuator>{''.join(f'<position joint="v{i}" kp=".02" kv="2e-4"/>' for i in range(4))}</actuator></mujoco>'''

def fly(T=10., ref=None, wind=None, push=None, p=None, k=None, seed=0, start=None, frame=None, vane_stuck=None, control=True, rate_cmd=None):
    """ref(t)->(x,y,z,yaw), wind(t)->m/s 벡터, push(t)->N 벡터. 기록과 요약을 돌려준다."""
    p = {**P0, **(p or {})}; B = BODY[p['body']]; k = {**K0, **(k or {})}; rng = np.random.default_rng(seed)
    m = mujoco.MjModel.from_xml_string(xml(p)); d = mujoco.MjData(m); bid = m.body('d').id
    ref = ref or (lambda t: (0, 0, 1., 0)); wind = wind or (lambda t: np.zeros(3)); push = push or (lambda t: np.zeros(3))
    if start is not None: d.qpos[:3] = start
    mujoco.mj_forward(m, d)
    mass = m.body_mass.sum(); J = np.diag(np.array(B['J'])); zcg0 = B['cg'][2]
    T12 = np.full(2, mass * G / 2 if start is not None else 0.); cmdT = T12.copy(); th_cmd = np.zeros(4); th = np.zeros(4)
    buf = [np.zeros(4)] * max(1, int(p['delay'] / .0025)); iw = np.zeros(3); iv = np.zeros(3); wf = np.zeros(3); wprev = np.zeros(3); df = np.zeros(3)
    acc = np.zeros(2); thr = mass * G; log = []; satn = 0; n = int(T / .001); crashed = None; att_sp = np.zeros(2); bias = rng.normal(0, .003, 3)
    vh = [m.joint(f'v{i}').qposadr[0] for i in range(4)]; pu, pl = m.joint('pu').dofadr[0], m.joint('pl').dofadr[0]
    yaw_i0 = None
    for s in range(n):
        t = s * .001; R = d.xmat[bid].reshape(3, 3); w = d.cvel[bid][:3]; wb = d.qvel[3:6].copy()
        x = d.qpos[:3].copy(); v = d.qvel[:3].copy(); w3 = R @ wb
        rpy = np.array([np.arctan2(R[2, 1], R[2, 2]), -np.arcsin(np.clip(R[2, 0], -1, 1)), np.arctan2(R[1, 0], R[0, 0])])
        if s % 10 == 0 and control:   # 100 Hz 위치
            r = np.array(ref(t), float); xm = x + rng.normal(0, p['pos'], 3); vm = v + rng.normal(0, p['vel'], 3)
            vs = np.clip(k['px'] * (r[:3] - xm), -k['vmax'], k['vmax']); vs[2] = np.clip(k['zp'] * (r[2] - xm[2]), -.6, .8); e = vs - vm
            iv += np.array([k['vi'], k['vi'], k['zvi']]) * e * .01; lim = G * np.tan(k['tilt']); iv = np.clip(iv, [-lim*.8, -lim*.8, -3], [lim*.8, lim*.8, 6])
            a = np.array([k['vp'], k['vp'], k['zvp']]) * e + iv; a[:2] *= min(1, lim / max(1e-9, np.hypot(*a[:2])))
            thr = np.clip(mass * (G + a[2]) / max(.6, np.cos(rpy[0]) * np.cos(rpy[1])), .1 * mass * G, p['Tmax'])
            cy, sy = np.cos(rpy[2]), np.sin(rpy[2]); att_sp = np.array([-(-sy * a[0] + cy * a[1]) / G, (cy * a[0] + sy * a[1]) / G])
        if s % 5 == 0:   # 200 Hz 각속도 루프
            dt = .005; wm = wb + rng.normal(0, p['gyro'], 3) + bias; wf += (1 - np.exp(-dt * 2 * np.pi * 40)) * (wm - wf)
            am = rpy + rng.normal(0, p['att'], 3); ye = (ref(t)[3] - am[2] + np.pi) % (2 * np.pi) - np.pi
            ws = np.array([k['att'] * (att_sp[0] - am[0]), k['att'] * (att_sp[1] - am[1]), k['yatt'] * ye]); ws = np.clip(ws, [-3, -3, -1.5], [3, 3, 1.5])
            if rate_cmd: ws = np.array(rate_cmd(t, am))
            e = ws - wf; df += (1 - np.exp(-dt * 2 * np.pi * 20)) * (-(wf - wprev) / dt - df); wprev = wf.copy()
            if x[2] > .008 - p['zfoot'] or t > 1: iw += np.array([k['ri'], k['ri'], k['yi']]) * e * dt
            al = np.array([k['rp'], k['rp'], k['yp']]) * e + iw + np.array([k['rd'], k['rd'], 0]) * df
            tq = al * J; q = .5 * RHO * max(.3 * mass * G, thr) / (RHO * p['A'])   # 설계 제어기는 명목값만 안다
            f = q * p['Sv'] * 3.0 * abs(p['zv'] - zcg0) * 2
            ax, ay = tq[0] / f, tq[1] / f; axl, ayl = np.clip([ax, ay], -LIM, LIM); iw[0] -= (ax - axl) * f / J[0] * .5; iw[1] -= (ay - ayl) * f / J[1] * .5
            satn += (abs(ax) > LIM or abs(ay) > LIM) and t > 1
            # 베인 0,2: 롤 / 1,3: 피치. 방위 차동: 두 모터 회전수 차
            cmd = np.array([axl, ayl, -axl, -ayl]) if control else np.zeros(4); buf.append(cmd); th_cmd = buf.pop(0).copy()
            dT = np.clip(tq[2] / P0['kq'], -.35 * thr, .35 * thr); cmdT = np.clip(np.array([thr - dT, thr + dT]) / 2, 0, p['Tmax'] / 2 * 1.15)
            if cmdT.sum() > p['Tmax']: cmdT *= p['Tmax'] / cmdT.sum()
        T12 += (cmdT - T12) * .001 / p['tau_m']; tgt = th_cmd
        step = np.clip((tgt - th) / p['tau_s'], -p['servo_rate'], p['servo_rate']) * .001
        th += np.where(abs(tgt - th) > p['slop'] / 2, step, 0)
        if vane_stuck is not None and t > vane_stuck[1]: th[vane_stuck[0]] = vane_stuck[2]
        d.ctrl[:] = th; ang = d.qpos[vh]
        # --- 공력 (기체 좌표) ---
        Tt = T12.sum(); ve = np.sqrt(max(Tt, 1e-6) / (RHO * p['A'])); vr = R.T @ (v - np.asarray(wind(t)))
        F = np.array([0, 0, Tt]); cg = np.array(B['cg']) + p['dcg']; M = np.cross(-cg, F)
        for i in range(4):
            a = i * np.pi / 2; tg = np.array([-np.sin(a), np.cos(a), 0]); pos = np.array([p['rv'] * np.cos(a), p['rv'] * np.sin(a), p['zv']])
            vl = np.cross(wb, pos - cg) @ tg; al = np.clip(ang[i] - vl / max(ve, 3), -p['stall'], p['stall'])
            q = .5 * RHO * ve * ve * p['Sv'] * p['kv']; Fi = q * p['cla'] * al * tg + np.array([0, 0, -q * (.02 + 1.2 * ang[i]**2)])
            F += Fi; M += np.cross(pos - cg, Fi)
        fr = -RHO * p['A'] * ve * np.array([vr[0], vr[1], 0]); F += fr; M += np.cross([0, 0, p['zram']] - cg, fr)
        fd = -.5 * RHO * p['CdA'] * np.linalg.norm(vr) * vr; F += fd; M += np.cross([0, 0, p['zb']] - cg, fd)
        M[2] += p['kq'] * (T12[1] - T12[0]) + p['swirl'] * Tt / 8.5
        d.xfrc_applied[bid, :3] = R @ F + push(t); d.xfrc_applied[bid, 3:] = R @ M
        d.qvel[pu], d.qvel[pl] = 40, -40
        mujoco.mj_step(m, d)
        if frame: frame(m, d, t)
        if s % 10 == 0: log.append([t, *x, *np.degrees(rpy), *v, *np.degrees(ang), Tt, *(ref(t) if control else (0, 0, 0, 0))])
        if max(abs(rpy[:2])) > 1.05: crashed = t; break
    L = np.array(log); return dict(log=L, crashed=crashed, sat=satn / max(1, (n - 1000) / 5))
