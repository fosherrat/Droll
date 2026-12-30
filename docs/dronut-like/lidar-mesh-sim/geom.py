import numpy as np
from embreex import rtcore_scene as rtcs
from embreex.mesh_construction import TriangleMesh
def real():
    z=np.load('shell.npz');v=[];o=0;f=[]
    for n in('up','low'):
        v.append(z['v'+n]-[0,0,-16]);f.append(z['t'+n]+o);o+=len(v[-1])
    return np.vstack(v),np.vstack(f)
def geo(nu):
    p=(1+5**.5)/2
    V=np.array([[-1,p,0],[1,p,0],[-1,-p,0],[1,-p,0],[0,-1,p],[0,1,p],[0,-1,-p],[0,1,-p],[p,0,-1],[p,0,1],[-p,0,-1],[-p,0,1]],float)
    F=[[0,11,5],[0,5,1],[0,1,7],[0,7,10],[0,10,11],[1,5,9],[5,11,4],[11,10,2],[10,7,6],[7,1,8],[3,9,4],[3,4,2],[3,2,6],[3,6,8],[3,8,9],[4,9,5],[2,4,11],[6,2,10],[8,6,7],[9,8,1]]
    P={};L=[];T=[]
    def idx(q):
        q=q/np.linalg.norm(q);k=tuple(np.round(q,6)+0.)
        if k not in P:P[k]=len(L);L.append(q)
        return P[k]
    for a,b,c in F:
        g={}
        for i in range(nu+1):
            for j in range(nu+1-i):g[i,j]=idx(V[a]+(V[b]-V[a])*i/nu+(V[c]-V[a])*j/nu)
        for i in range(nu):
            for j in range(nu-i):
                T.append((g[i,j],g[i+1,j],g[i,j+1]))
                if i+j<nu-1:T.append((g[i+1,j],g[i+1,j+1],g[i,j+1]))
    return np.array(L),np.array(T)
def lattice(nu=13,w=1.6,t=2.,ring=9.,ri=140.,window=None):
    """window=(half-angle deg) hole around +x"""
    L,T=geo(nu);C=L[T].mean(1);C/=np.linalg.norm(C,axis=1)[:,None]
    E={}
    for k,tr in enumerate(T):
        for a,b in((0,1),(1,2),(2,0)):E.setdefault(tuple(sorted((tr[a],tr[b]))),[]).append(k)
    e=np.array(list(E.values()));A,B=C[e[:,0]],C[e[:,1]];M=(A+B)/2
    if window:
        k=np.degrees(np.arccos(np.clip(M[:,0]/np.linalg.norm(M,axis=1),-1,1)))>window;A,B,M=A[k],B[k],M[k]
    u=B-A;u/=np.linalg.norm(u,axis=1)[:,None];s=np.cross(M,u);s/=np.linalg.norm(s,axis=1)[:,None]
    v=[];ro=ri+t
    ex=w*.29  # fill the hexagon joints
    for r in(ri,ro):
        for q,sg in((A,-1),(B,1)):
            for h in(-1,1):v.append(q*r+u*sg*ex+s*h*w/2)
    v=np.stack(v,1);n=len(v)
    q=[[0,1,3,2],[4,5,7,6],[0,1,5,4],[2,3,7,6],[0,2,6,4],[1,3,7,5]]
    f=np.array([x for a,b,c,d in q for x in([a,b,c],[a,c,d])]);F=(np.arange(n)[:,None,None]*8+f).reshape(-1,3);v=v.reshape(-1,3)
    if ring:
        a=np.linspace(0,2*np.pi,721)[:-1]
        if window:a=a[np.abs((a+np.pi)%(2*np.pi)-np.pi)>np.radians(window)];
        da=2*np.pi/720;R=[];RF=[]
        for x in a:
            for r in(ri,ro+1):
                o=len(R)+len(v)
                R+=[[r*np.cos(x+d),r*np.sin(x+d),z] for d in(0,da) for z in(-ring/2,ring/2)];RF+=[[o,o+1,o+3],[o,o+3,o+2]]
        v=np.vstack([v,R]);F=np.vstack([F,RF])
    return v,F
def scene(v,f):
    s=rtcs.EmbreeScene();TriangleMesh(s,v[f].astype(np.float32));return s
