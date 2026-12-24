"""Offline asset prep: compares two MTL files material by material (numeric values, ignoring Ni / illum). Usage: compare_mtl.py <A.mtl> <B.mtl>.
Use it to check a blender_materials.py --baseline run against the artist's materials, or to list exactly what an edited MTL changed."""
import re, sys
def parse(path):
    d={}; cur=None
    for l in open(path,errors='ignore').read().replace('\r','').split('\n'):
        t=l.strip()
        if not t or t.startswith('#'): continue
        k,_,v=t.partition(' ')
        if k=='newmtl': cur=v.strip(); d[cur]={}
        elif cur is not None: d[cur][k]=v.strip()
    return d
def num(v):
    try: return [round(float(x),4) for x in v.split()]
    except: return v
a=parse(sys.argv[1]); b=parse(sys.argv[2])
print('only in A:',sorted(set(a)-set(b)),'| only in B:',sorted(set(b)-set(a)))
IGN={'Ni','illum'}
for m in sorted(set(a)&set(b)):
    diffs=[]
    for k in sorted((set(a[m])|set(b[m]))-IGN):
        va,vb=a[m].get(k),b[m].get(k)
        if (num(va) if va else None)!=(num(vb) if vb else None): diffs.append(f'{k}: {va} -> {vb}')
    if diffs: print(m,'|',' ; '.join(diffs))
print('compare done')
