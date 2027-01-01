"""v5 드론 4S / 6S 비교 계산.  python3 calc.py   (표준 라이브러리만 사용)

방법: 제조사 시험표(아래 BENCH)에서 '모터에 걸린 전압 = 스로틀 x 공급 전압'으로 읽고,
프로펠러(5.1인치 -> 6x3x3), 동축+덕트+메쉬 영향, 배터리 전압 강하를 차례로 적용한다.
[추정] 은 재지 않은 값. 추력 시험대 결과가 나오면 KP, KS 를 바꿔 다시 돌릴 것.
"""
import random

# iFlight XING2 2207 시험표, GF51466 프로펠러: 스로틀, 추력 g, 전력 W (모터 1개, 덕트 없음)
BENCH = {
    1855: (24.0, [(.5, 864, 197.5), (.6, 1021, 284.6), (.7, 1208, 423.1), (.8, 1339, 539.5), (.9, 1509, 657.1), (1., 1685, 841.9)]),
    2755: (16.0, [(.5, 650, 176.3), (.6, 823, 254.2), (.7, 1052, 352.2), (.8, 1242, 453.1), (.9, 1386, 543.4), (1., 1576, 645.6)]),
}
IMAX = {1855: 35.08, 2755: 40.35}   # A, 제조사 최대 전류 (모터 1개)
D_RATIO = 6.0 / 5.1                 # 프로펠러 지름 비
W0 = 1110 + 30                      # g, v5 모델 계산 무게 + 납땜·나사 여유 [추정]
W_PACK0 = 4 * 43                    # g, 그 안에 든 배터리
KP = (.95, 1.15, 1.35)              # 같은 전압에서 6x3x3 이 먹는 전력 / GF51466 [추정]
KS = (.70, .80, .95)                # 동축 2개의 실제 추력 / 모터 1개 추력 x 2. 덕트 이득과 메쉬 손실 포함 [추정]
RC = (.008, .011, .015)             # ohm, 650 mAh 셀 하나의 저항 [추정]
R_WIRE = .008                       # ohm, 전선·커넥터·ESC [추정]
P_ELEC = 12.0                       # W, 비행 컨트롤러·서보·영상·센서 [추정]
USABLE = .80                        # 쓸 수 있는 배터리 비율
V_FULL, V_AVG = 4.0, 3.7            # V/셀: 최대 추력 계산용(거의 충전), 비행시간 계산용

# 이름, KV, 직렬, 병렬, Ah, 배터리 총무게 g
CASES = [
    ('A  4S 지금 (2S 650 x4)', 1855, 4, 2, .65, 172),
    ('A+ 4S OVONIC (2S 750 x4)', 1855, 4, 2, .75, 176),
    ('B  4S + 2755KV (2S 750 x4)', 2755, 4, 2, .75, 176),
    ('C  6S (3S 650 x4)', 1855, 6, 2, .65, 236),
    ('D  6S 가벼운 것 (3S 650 x2)', 1855, 6, 1, .65, 118),
]


def interp(x, pts):
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        if x <= x1:
            break
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0)


def motor(kv, ve, kp):
    """모터에 ve 볼트가 걸릴 때 추력 g 과 전력 W (모터 1개, 6인치로 환산)"""
    v0, t = BENCH[kv]
    u = ve / v0
    if u < .5:                      # 표 아래쪽: 추력 ~ u^2, 전력 ~ u^3
        g, p = t[0][1] * (u / .5) ** 2, t[0][2] * (u / .5) ** 3
    else:
        g, p = interp(u, [(a, b) for a, b, _ in t]), interp(u, [(a, c) for a, _, c in t])
    return g * (kp * D_RATIO) ** (2 / 3), p * kp    # 같은 날개 효율이면 T^1.5 ~ P*D


def solve(case, kp=KP[1], ks=KS[1], rc=RC[1], dw=0):
    _, kv, s, n, ah, wb = case
    w = W0 - W_PACK0 + wb + dw
    r = s * rc * (.65 / ah) / n + R_WIRE

    def at(thr, vcell):             # 전압 강하를 포함해 반복 계산
        v = s * vcell
        for _ in range(200):
            g, p = motor(kv, thr * v, kp)
            i = (2 * p + P_ELEC) / v
            v += .3 * (s * vcell - i * r - v)
        return 2 * g * ks, 2 * p + P_ELEC, i, v, p / v

    def find(ok):                   # 조건을 만족하는 가장 큰 스로틀
        lo, hi = 0., 1.
        if ok(1.):
            return 1.
        for _ in range(40):
            m = (lo + hi) / 2
            lo, hi = (m, hi) if ok(m) else (lo, m)
        return lo
    full = at(1., V_FULL)
    thr = find(lambda x: at(x, V_FULL)[4] <= IMAX[kv])
    cap = at(thr, V_FULL)
    th = find(lambda x: at(x, V_AVG)[0] <= w)
    hov = at(th, V_AVG)
    e = s * V_AVG * n * ah * USABLE
    return dict(w=w, t100=full[0], i100=full[4], cap_thr=thr, t=cap[0], tw=cap[0] / w, p=cap[1], ib=cap[2], im=cap[4],
                v=cap[3], c=cap[2] / n / ah, hthr=th, hp=hov[1], min=e / hov[1] * 60)


def spread(case, n=250):
    rnd = random.Random(1)
    rs = [solve(case, rnd.triangular(KP[0], KP[2], KP[1]), rnd.triangular(KS[0], KS[2], KS[1]),
                rnd.triangular(RC[0], RC[2], RC[1]), rnd.uniform(-30, 50)) for _ in range(n)]

    def q(k):
        v = sorted(x[k] for x in rs)
        return v[n // 10], v[-n // 10]
    return q


if __name__ == '__main__':
    # 점검: 프로펠러·손실 보정을 빼면 시험표가 그대로 나와야 한다
    assert abs(motor(1855, 24, 1)[1] - 841.9) < 1e-6 and abs(motor(2755, 16, 1)[1] - 645.6) < 1e-6
    print('| 안 | 총무게 g | 최대 추력 g (범위) | 추력/무게 (범위) | 모터 전류 A | 배터리 전류 A | 팩당 C | 남는 전압 V | 허용 스로틀 | 호버 스로틀 | 호버 W | 호버 분 (범위) |')
    print('|' + '---|' * 12)
    for c in CASES:
        r, q = solve(c), spread(c)
        a, b, d = q('t'), q('tw'), q('min')
        print(f"| {c[0]} | {r['w']:.0f} | {r['t']:.0f} ({a[0]:.0f}~{a[1]:.0f}) | {r['tw']:.2f} ({b[0]:.2f}~{b[1]:.2f}) | {r['im']:.0f} | {r['ib']:.0f} | {r['c']:.0f} "
              f"| {r['v']:.1f} | {r['cap_thr']*100:.0f}% | {r['hthr']*100:.0f}% | {r['hp']:.0f} | {r['min']:.1f} ({d[0]:.1f}~{d[1]:.1f}) |")
    print('\n전류 제한 없이 스로틀 100%일 때 (모터 전류가 제조사 최대값을 넘는지)')
    for c in CASES:
        r = solve(c)
        print(f"  {c[0]}: 모터 {r['i100']:.0f} A / 최대 {IMAX[c[1]]:.0f} A, 추력 {r['t100']:.0f} g")
