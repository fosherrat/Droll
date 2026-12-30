"""껍질만 돌리는 드론: 크기, 무게, 무게중심 계산. 껍질 무게와 나사·전선은 추정. python3 size.py"""
import numpy as np
import json,os; K=json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)),"core_parts.json")))   # 이름, g, 무게중심 x y z mm (3D 모델에서); g=9.81
def case(rho,half=34,gap=.018,strip=0):
    # zc: 가능한 한 높게(무게중심을 상대적으로 낮게), 서보/출구가 공 안에 들어가는 한도
    servo=lambda zc: np.hypot(94.0,abs(-77.5-zc)+0) 
    best=None
    for zc in np.arange(-26,10,.25):
        need=max(np.hypot(66,107+zc),np.hypot(84,46-zc),np.hypot(94.5,60+zc+0 if 0 else 57.5+(zc+20)) if 0 else 0, 112.0+(zc+20)*.54)
        if need<=rho: best=zc
    zc=best; rb=np.hypot(90.5,37.5); zb=zc-np.sqrt(rho**2-rb**2)+17+1   # 배터리 중심
    L=[(m,np.array([x,y,z if not n.startswith('batteries') else zb])) for n,m,x,y,z in K]
    L+=[(45,np.array([0,0,-25.])),(125,np.array([0,0,-25.])),(4,np.array([-70,0,-50.])),(20,np.array([0,-80,zc]))]
    M=sum(m for m,_ in L); C=sum(m*c for m,c in L)/M; R=rho+15
    ring=2*np.pi*(rho+5)*16*3.5*1.27e-3; shell=ring+27+4+23+6+25 + 2*np.pi*(R-1.5)*24*2.6*1.27e-3*2 + 12 + 55*(R/124)**2
    tot=M+shell; e=(zc-C[2])*M/tot
    return R,zc,zb,M,shell,tot,e,C
print('본체공반지름 | 바깥지름 | 배터리 중심 z(중심 기준) | 본체 g | 껍질 g | 총 g | 무게중심 아래 e mm | 추력여유')
for rho in (112,115,118,122,126,130):
    R,zc,zb,M,sh,t,e,C=case(rho); print(f'{rho} | {2*R:.0f} | {zb-zc:.0f} | {M:.0f} | {sh:.0f} | {t:.0f} | {e:.1f} | {2000/t:.2f}  앞쏠림 {C[1]:.1f}')
