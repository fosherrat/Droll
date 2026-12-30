import base64,numpy as np
A='/tmp/claude-0/s/616923384523/scratchpad/claude-0/a/00000000-0000-0000-0000-000000000000/scratchpad/artifact-files/e9efe0a8-da68-4a00-b656-230d9e99a215/project/'
zz=lambda z:(z>>1)^-(z&1)
def dec(n):
    h,b=open(A+n).read().split('\n',1); nt=int(h.split()[1]); d=base64.b64decode(''.join(b.split()))
    p=0;V=[];s=[]
    def vi():
        nonlocal p
        k=0;r=0
        while 1:
            c=d[p];p+=1;r|=(c&127)<<k;k+=7
            if c<128:return r
    for i in range(nt*3):
        u=vi()-1
        if u<0:
            q=V[s[-1]] if s else (0,0,0)
            V.append([(q[k]+zz(vi()))&0xffffffff for k in range(3)]);s.append(len(V)-1)
        else:s.append(s[i-1-u%4]+zz(u//4))
    v=np.array(V,dtype=np.uint32).view(np.float32).astype(float);t=np.array(s).reshape(-1,3)
    print(n,nt,len(V),p==len(d));return v,t
out={}
for n in('up','low'):
    v,t=dec(f'shell_{n}.stl.txt');r=np.linalg.norm(v,axis=1);print(v.min(0),v.max(0))
    for zc in(0,-15,-19.6,-25):print(zc,np.percentile(np.linalg.norm(v-[0,0,zc],axis=1),[0,5,50,95,100]).round(2))
    out['v'+n]=v;out['t'+n]=t
np.savez('shell.npz',**out)
