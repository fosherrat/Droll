"""두 바퀴 띠 드론: 모델을 그리기 전 손계산. python3 calc.py
[추정] 표시는 재지 않은 값, 나머지는 치수·무게에서 계산한 값."""
import numpy as np
g=9.81
m=1.14            # kg, 총무게 (3D 모델 1.01 + 나사·전선 추정 0.13)
R=.112            # 띠 바깥 반지름
GAP=.026; BW=.024 # 띠 사이 틈, 띠 하나의 폭
W=GAP/2+BW        # 중심에서 띠 바깥 모서리까지
RS=.118           # 둥근 극의 반지름
RF=.030           # 바닥에 서는 평평한 발의 반지름
RB=.080           # 배터리 중심의 반지름
TMAX=19.6         # 최대 추력 N [추정, 실측 전]
MU=.6             # TPU 띠와 바닥 마찰 [추정]
def deg(x): return np.degrees(x)
def lean(e,crr=0,slope=0,a=0):
    """본체가 기우는 각도: e sin(th) = R (crr cos s + sin s + a/g). 1을 넘으면 본체가 헛돔"""
    s=R*(crr*np.cos(slope)+np.sin(slope)+a/g)/e
    return deg(np.arcsin(s)) if s<=1 else None
f=lambda x: '헛돔' if x is None else f'{x:4.0f}도'
if __name__=='__main__':
    print(f'무게 {m} kg, 띠 지름 {2*R*1000:.0f}, 띠 전체 폭 {2*W*1000:.0f} mm\n')
    print('1a. 진자 방식: 치우침 e 에 따른 본체 기울기 (평지, 일정 속도)')
    print('  e mm | Crr1.5% | 3% | 5% | 경사3도+3% | 경사5도+3% | 가속0.5m/s2+3% | 최대경사(3%) | 최대가속(3%)')
    for e in (.003,.006,.010,.015,.020,.026):
        ms=deg(np.arcsin(min(1,max(0,e/R-.03)))); am=g*(e/R-.03)
        print(f'  {e*1000:4.0f} |',' | '.join(f(lean(e,*k)) for k in ((.015,),(.03,),(.05,),(.03,np.radians(3)),(.03,np.radians(5)),(.03,0,.5))),f'| {ms:.1f}도 | {am:.2f}')
    print('\n1b. 진자 방식으로 천천히 넘는 문턱 높이: 무게중심이 모서리보다 앞에 와야 함')
    for e in (.006,.010,.020): print(f'  e={e*1000:.0f} mm -> {(R-np.sqrt(R*R-e*e))*1000:.2f} mm')
    print('\n1c. 배터리를 얼마나 옮겨야 하나 (덕트 바깥 고리 안에서만 가능, 덕트를 가로지를 수 없음)')
    for e in (.006,.010,.015):
        s=e*m/(.204*RB); one=e*m/.102
        two=f'각각 {deg(np.arcsin(s)):.0f}도 ({RB*np.arcsin(s)*1000:.0f} mm)' if s<np.sin(np.radians(65)) else '불가능 (65도 한계를 넘음)'
        print(f'  e={e*1000:.0f} mm: 두 팩을 고리 따라 {two} / 한 팩만이면 직선 {one*1000:.0f} mm')
    print(f'  이론상 최대 (두 팩이 겹칠 수 없어 각각 65도까지): e = {.204*RB*np.sin(np.radians(65))/m*1000:.0f} mm')
    print('\n1d. 고정된 치우침을 베인으로 비행 균형 잡기')
    A=np.pi*(.0645**2-.013**2); T=m*g; q=T/(2*A); arm=.053
    for e in (.003,.006,.010):
        al=T*e/(q*.0485*.036*3.0*arm*2); print(f'  e={e*1000:.0f} mm: 베인 {deg(al):.0f}도 상시 (실속 추정 20도, 기계 한계 25도)')
    print('\n1e. 받침(꼬리) 방식: 틈 사이 앞뒤 받침이 바닥에 닿아 반작용을 버팀')
    for x in (.045,.057):
        r=np.hypot(R,x)
        for name,fr in (('평지 3%',.03),('평지 5%',.05),('경사 10도+3%',.03+np.sin(np.radians(10))),('경사 15도+3%',.03+np.sin(np.radians(15)))):
            print(f'  받침 거리 {x*1000:.0f} mm (띠 밖 {1000*(r-R):.0f} mm 돌출): {name}: 띠 하나 토크 {fr*m*g*R/2*1000:.0f} mNm, 받침 힘 {fr*m*g*R/x:.1f} N')
    print('  문턱(뒤 받침이 버틸 때): 높이 | 모서리 각도 | 필요한 마찰 | 띠 하나 토크')
    for h in (.005,.010,.015,.020):
        d=np.sqrt(2*R*h-h*h); b=np.arccos(1-h/R); N=m*g*(1-d/(d+.057)); print(f'   {h*1000:.0f} mm | {deg(b):.0f}도 | {np.tan(b):.2f} | {N*d/2*1000:.0f} mNm')
    print('\n2a. 일어서기: 누운 채 추력. 띠 모서리 넘기기 조건 T*R > m g W, 미끄러짐 조건 T < mu m g')
    print(f'  넘어가는 최소 추력 {m*g*W/R:.1f} N, 미끄러지는 추력 {MU*m*g:.1f} N, 필요한 마찰계수 {W/R:.2f} 이상')
    print('  방향: 정방향 추력은 흡입구가 아래로 가게 넘김(거꾸로 섬). 일어서려면 역회전 추력이 필요')
    F=.5*1.2*1; Fv=2*(MU*m*g/(2*A))*.0485*.036*3*np.radians(20); print(f'  베인만: 미끄러지기 직전 추력에서 옆힘 {Fv:.2f} N x 팔 {(W+.049)*1000:.0f} mm = {Fv*(W+.049):.2f} Nm, 필요 {m*g*W:.2f} Nm')
    print('  배터리 z 이동 40 mm: 무게중심', f'{.204*.04/m*1000:.0f} mm 이동, 필요 {W*1000:.0f} mm')
    print('2b. 눕기: 바닥 모양에 따른 넘어뜨리는 턱')
    for name,rf,hz in (('현재 착륙 링 (반지름 94)',.094,.110),('덕트 출구로 바로 섬 (66)',.066,.080),('둥근 극 + 작은 발 (30)',RF,np.sqrt(RS**2-RF**2))):
        top=max(np.hypot(rf,hz),np.hypot(R,W)); E=m*g*(top-hz)
        print(f'  {name}: 첫 토크 {m*g*rf:.2f} Nm, 넘을 높이 {(top-hz)*1000:.0f} mm = {E*1000:.0f} mJ, 옆으로 {np.sqrt(2*E/m):.2f} m/s 로 닿으면 넘어감, 정적 전도각 {deg(np.arctan(rf/hz)):.0f}도')
    t=np.sqrt(2*(np.pi/2)/(.10/.006)); print(f'  공중에서 90도 눕기: 최대 베인 토크 약 0.10 Nm [추정] 으로 최소 {t:.2f} s -> 그동안 낙하 {.5*g*t*t:.2f} m (실내 불가)')
    print('\n3. 옆 넘어짐')
    print(f'  옆 경사 {deg(np.arctan(W/R)):.0f}도, 옆 가속 {W/R:.2f} g; 0.6 m/s 에서 회전 반지름 {0.36/(W/R*g)*100:.0f} cm 이상')
    for w in (.016,.024,.036): ww=GAP/2+w; print(f'  띠 폭 {w*1000:.0f}: 옆 경사 {deg(np.arctan(ww/R)):.0f}도, 일어서는 최소 추력 {m*g*ww/R:.1f} N')
    print('\n5. 공기 흐름 (호버링)')
    v=np.sqrt(T/(1.2*A)); q=.5*1.2*v*v; cap=2*np.pi*RS*(RS-.039); vi=v*A/cap
    print(f'  출구 풍속 {v:.0f} m/s, 위쪽 극 표면 평균 풍속 {vi:.1f} m/s -> 위쪽 살 손실은 1% 아래')
    a=6*.003*(.0645-.024)+2*np.pi*.024*.003
    for cd,n in ((.3,'유선형 살'),(1.2,'네모난 살')): print(f'  아래쪽 살 면적 {a*1e6:.0f} mm2, {n}: 저항 {cd*q*a:.2f} N = 추력의 {100*cd*q*a/T:.0f}%')
    print('\n6. 띠 구동: 안쪽 톱니 210개(모듈 1), 피니언 18개, N20 50:1 HP 6V (650 rpm, 정지 73 mNm)')
    k=210/18; print(f'  감속 {k:.1f}, 무부하 속도 {650/k*2*np.pi/60*R:.2f} m/s, 띠 하나 정지 토크 {.073*k*.75*1000:.0f} mNm (효율 75% 추정)')
