"""조종성 시험 모음: python3 tests.py  -> results.json"""
import json, sys, numpy as np
from multiprocessing import Pool
from sim import fly, H
HOV = dict(start=(0, 0, 1.))
def run(a):
    kind, x, p, seed = a; kw = dict(HOV); T = 9
    if kind == 'wind': u = x; kw['wind'] = lambda t: np.array([u * min(1, max(0, t - 1) / 1.5), 0, 0])
    if kind == 'gust': u = x; kw['wind'] = lambda t: np.array([u * (2 < t < 3), 0, 0])
    if kind == 'cg': p = {**p, 'dcg': (x, 0, 0)}
    if kind == 'push': u = x; T = 7; kw['push'] = lambda t: np.array([u * (2 < t < 2.2), 0, 0])
    if kind == 'speed': u = x; kw['ref'] = lambda t: (u * max(0, t - 1), 0, 1., 0); kw['k'] = dict(px=1.6, vmax=4.)
    if kind == 'step': u = x; kw['ref'] = lambda t: (u * (t > 1), 0, 1., 0)
    if kind == 'yaw': u = np.radians(x); kw['ref'] = lambda t: (0, 0, 1., u * (t > 1))
    if kind == 'stuck': u = np.radians(x); kw['vane_stuck'] = (0, 2., u)
    if kind == 'climb': u = x; kw['ref'] = lambda t: (0, 0, 1 + u * (t > 1), 0)
    r = fly(T, p=p, seed=seed, **kw); L = r['log']; e = L[:, 1:4] - L[:, 15:18]; tail = L[:, 0] > T - 3
    ok = r['crashed'] is None
    return dict(kind=kind, x=x, seed=seed, p={k: (list(v) if isinstance(v, tuple) else float(v)) for k, v in p.items()}, crashed=r['crashed'], sat=r['sat'],
        end=float(np.linalg.norm(e[tail], axis=1).max()) if ok else None, peak=float(np.linalg.norm(e, axis=1).max()), tilt=float(abs(L[:, 4:6]).max()),
        vane=float(abs(L[tail, 10:14]).max()) if ok else 25., yaw=float(L[-1, 6]), vx=float(L[tail, 7].mean()) if ok else None)
# 합격 기준: 뒤집히지 않고, 마지막 3초 동안 목표에서 0.5 m 안(바람·속도) 또는 0.25 m 안(나머지)
good = lambda r: r['crashed'] is None and r['end'] < (.5 if r['kind'] in ('wind', 'speed') else .25)
BETTER = dict(Sv=.0485*.036, zv=-.076)   # 베인 길이 24 -> 36 mm, 20 mm 아래로
VAR = {'지금 설계': {}, '베인만 크게': dict(Sv=.0485*.036), '베인 크게 + 20 mm 아래': BETTER, '무게중심 10 mm 위로': dict(dcg=(0,0,.010)), '배터리를 맨 아래로(v3 안)': dict(dcg=(0,0,-.0147))}
def jobs(part):
    J = []; add = lambda k, xs, p={}, tag='': J.extend((k, x, p, 1, tag) for x in xs)
    if part == 'limits':
        add('gust', (.75, 1, 1.5, 2)); add('cg', (.001, .002, .003, .0035, .004)); add('push', (1, 2, 4, 5, 6)); add('speed', (.5, .75, 1, 1.25, 1.5)); add('step', (.5, 1, 2)); add('yaw', (90, 170)); add('stuck', (0, 5, 10, 25)); add('climb', (1.5,))
        add('cg', (.004, .006, .008), BETTER, 'better'); add('gust', (1.5, 2, 3), BETTER, 'better'); add('speed', (1, 1.5, 2), BETTER, 'better')
    if part == 'wind':
        for n, v in VAR.items(): add('wind', (.75, 1, 1.25, 1.5, 1.75, 2, 2.25, 2.5), v, n)
    if part == 'random':
        rng = np.random.default_rng(7)
        for i in range(30):
            q = dict(kv=rng.uniform(.6, 1.1), Tmax=rng.uniform(13.5, 21), tau_m=rng.uniform(.03, .1), delay=rng.uniform(.008, .03), tau_s=rng.uniform(.015, .04), servo_rate=np.radians(rng.uniform(400, 700)),
                slop=np.radians(rng.uniform(.3, 2)), zram=rng.uniform(.044, .08), swirl=rng.uniform(-.012, .012), dcg=tuple(rng.uniform(-.002, .002, 2)) + (rng.uniform(-.005, .005),), gyro=rng.uniform(.01, .06))
            for tag, v in (('지금 설계', {}), ('베인 크게 + 20 mm 아래', BETTER)):
                J += [('step', 1., {**q, **v}, 100 + i, tag), ('wind', .75, {**q, **v}, 100 + i, tag)]
    return J
def one(a):
    r = run(a[:4]); r['tag'] = a[4]; r['ok'] = good(r); return r
if __name__ == '__main__':
    part = sys.argv[1]
    with Pool(4) as P: R = P.map(one, jobs(part), chunksize=1)
    json.dump(R, open(H + f'/results_{part}.json', 'w'), ensure_ascii=False)
    f = lambda v: '-' if v is None else round(v, 2)
    if part == 'random':
        for tag in ('지금 설계', '베인 크게 + 20 mm 아래'):
            for k in ('step', 'wind'):
                g = [r for r in R if r['kind'] == k and r['tag'] == tag]; print(tag, k, sum(r['ok'] for r in g), '/', len(g), '뒤집힘', sum(r['crashed'] is not None for r in g))
    else:
        for r in R: print(r['tag'], r['kind'], r['x'], 'OK' if r['ok'] else 'FAIL', 'crash', f(r['crashed']), 'end', f(r['end']), 'peak', f(r['peak']), 'tilt', f(r['tilt']), 'vane', f(r['vane']), 'sat', f(r['sat']), 'vx', f(r['vx']))
