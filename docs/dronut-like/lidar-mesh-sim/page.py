import json
fig=open('fig.json').read()
sw=json.load(open('sweep.json'));g=lambda k,a,s,r:[round(o[1]*100) for x in sw if x[:4]==[k,a,s,r] for o in x[5]]
c='cur_40_4.0_rand'
cur=[dict(n='메쉬 없음',v=g(None,'paper','nom',.8),c='--ink'),dict(n='메쉬 40 mm, 두 번째 표적 사용',v=g(c,'multi','nom',.8),c='--ok'),dict(n='같은 조건, 어두운 벽',v=g(c,'multi','nom',.17),c='--ok',d=1),dict(n='메쉬 40 mm, 논문 방식 그대로',v=g(c,'paper','nom',.8),c='--bad')]
A={}
for x in 'abc':A.update(json.load(open(f'maps_{x}.json')))
for i in range(4):A.update(json.load(open(f'maps_d{i}.json')))
rows=[('기준','메쉬 없음 (센서 위치는 우리 본체)','nomesh_ourbody','기준'),
('논문 그대로','현재 메쉬, 5 mm','cur5_paper','안 됨'),('논문 그대로','현재 메쉬, 15 mm','cur15_paper','안 됨'),('논문 그대로','현재 메쉬, 40 mm','cur40_paper','안 됨'),
('가까운 값만 버림','현재 메쉬, 40 mm','cur40_near','조건부'),('가까운 값만 버림','같은 조건, 빛샘이 10배','near_kap=0.01','안 됨'),
('두 번째 표적 사용','현재 메쉬, 5 mm','cur5_multi_nom','조건부'),('두 번째 표적 사용','현재 메쉬, 15 mm','cur15_multi_nom','조건부'),('두 번째 표적 사용','현재 메쉬, 40 mm','cur40_multi_nom','됨'),('두 번째 표적 사용','같은 조건, 불리한 가정','cur40_multi_pes','조건부'),
('두 번째 표적 사용','40 mm, 벽이 모두 어두움','cur40_multi_dark_nom','조건부'),('두 번째 표적 사용','40 mm, 어두운 벽 + 불리한 가정','cur40_multi_dark_pes','안 됨'),
('두 번째 표적 사용','잠금 링이 네 센서 앞, 40 mm','cur40_multi_ring','조건부'),('두 번째 표적 사용','잠금 링이 네 센서 앞, 5 mm','cur5_multi_ring','안 됨'),
('두 번째 표적 사용','살 1.0 mm, 40 mm','thin40_multi_nom','됨'),('두 번째 표적 사용','구멍 약 20 mm, 살 1.2 mm, 40 mm','bigthin40_multi_nom','됨'),
('논문 그대로','센서 앞 창, 40 mm (껍질 고정)','win40_paper','됨'),
('두 번째 표적 사용','구르는 중, 40 mm','cur40_multi_nom_roll','됨'),('논문 그대로','구르는 중, 40 mm','cur40_paper_nom_roll','안 됨')]
cl={'됨':'y','안 됨':'n','조건부':'m','기준':''}
tb=''.join(f'<tr><td>{a}</td><td>{b}</td><td>{A[k]["valid"]*100:.0f}</td><td>{A[k]["far"]*100:.0f}</td><td>{A[k]["icpfail"]*100:.0f}</td><td>{A[k]["map1"]*100:.0f}</td><td class="{cl[v]}">{v}</td></tr>' for a,b,k,v in rows)
H=open('tpl.html').read().replace('@@FIG',fig).replace('@@CUR',json.dumps(cur,ensure_ascii=False)).replace('@@ROWS',tb)
open('index.html','w').write(H)
for a,b,k,v in rows:print(b,[round(A[k][q]*100) for q in('valid','far','icpfail','map1')],v)
