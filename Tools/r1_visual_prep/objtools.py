import numpy as np, collections
def load(path):
    V=[];VT=[];VN=[];groups=collections.OrderedDict();cur=None;mat=None;mtl=None
    for l in open(path,errors='ignore'):
        t=l.split()
        if not t: continue
        if t[0]=='v': V.append([float(x) for x in t[1:4]])
        elif t[0]=='vt': VT.append([float(x) for x in t[1:3]])
        elif t[0]=='vn': VN.append([float(x) for x in t[1:4]])
        elif t[0]=='mtllib': mtl=l[7:].strip()
        elif t[0]=='o': cur=l[2:].strip(); groups[cur]=[]
        elif t[0]=='usemtl': mat=t[1]
        elif t[0]=='f':
            idx=[tuple((int(p.split('/')[k])-1 if len(p.split('/'))>k and p.split('/')[k] else -1) for k in range(3)) for p in t[1:]]
            groups[cur].append((mat,idx))
    return np.array(V),np.array(VT),np.array(VN),groups,mtl
def verts(V,faces,mat=None):
    s=set()
    for m,idx in faces:
        if mat is None or m==mat:
            for i in idx: s.add(i[0])
    return V[sorted(s)]
