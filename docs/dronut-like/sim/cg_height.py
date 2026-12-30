"""무게중심 높이를 바꿔 가며 옆바람을 비교한다. python3 cg_height.py (4코어에서 약 1분 30초)
무게중심 높이만 바꾸고, 관성은 그대로 둔다. 제어기는 바뀐 높이를 안다고 본다."""
import copy, json, os
from multiprocessing import Pool
import numpy as np, sim
B0 = copy.deepcopy(sim.BODY['body'])
DZ = (-20, -10, 0, 10, 20, 30); WIND = (1, 1.25, 1.5, 1.75, 2, 2.25, 2.5, 3); GUST = (1., 1.5, 2.); SEEDS = (0, 1)

def one(a):
    dz, kind, u, seed = a
    b = copy.deepcopy(B0); b['cg'][2] += dz / 1000; sim.BODY['body'] = b
    wind = (lambda t: np.array([u * min(1, max(0, t - 1) / 1.5), 0, 0])) if kind == 'wind' else (lambda t: np.array([u * (2 < t < 3), 0, 0]))
    r = sim.fly(T=9, start=(0, 0, 1), wind=wind, seed=seed); L = r['log']; e = np.hypot(L[:, 1], L[:, 2])
    return dict(dz_mm=dz, kind=kind, speed=u, seed=seed, ok=bool(r['crashed'] is None and e[-200:].mean() < .5),
                drift_m=round(float(e.max()), 3), vane_deg=round(float(np.abs(L[-300:, 10:14]).max(1).mean()), 1))

if __name__ == '__main__':
    J = [(dz, k, u, s) for dz in DZ for k, us in (('wind', WIND), ('gust', GUST)) for u in us for s in SEEDS]
    with Pool() as p: R = p.map(one, J, 1)
    json.dump(R, open(os.path.join(sim.H, 'results_cg_height.json'), 'w'), indent=0)
    for dz in DZ:
        w = [r for r in R if r['dz_mm'] == dz and r['kind'] == 'wind']; best = 0
        for u in WIND:
            if not all(r['ok'] for r in w if r['speed'] == u): break
            best = u
        print(f"{dz:+d} mm: 버틴 옆바람 {best} m/s, 1 m/s 에서 베인 {np.mean([r['vane_deg'] for r in w if r['speed'] == 1]):.1f} deg")
