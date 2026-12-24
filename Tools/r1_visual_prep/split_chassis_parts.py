#!/usr/bin/env python3
"""Offline asset prep (not used at runtime): splits the optional visual parts out of the baked chassis.obj so the F5 customization panel
can show/hide them. Each part keeps the chassis COM frame (no offset needed) and is drawn as its own proxy on the chassis body.
Usage: split_chassis_parts.py <Assets/Models/YamahaR1>   (reads chassis.obj, rewrites it without the parts, writes chassis_<part>.obj)
Presentation only; the physical model and collision boxes are untouched. Idempotent only on a pristine chassis.obj."""
import sys, os
PARTS = {  # output suffix -> chassis OBJ objects
    'mirrors': ['Yam_R1_Left_Mirror', 'Yam_R1_Right_Mirror'],
    'tail': ['Yam_R1_Tail', 'Yam_R1_Left_Indicator', 'Yam_R1_Right_Indicator'],   # tail fender + turn signals (the taillight unit behind the lens stays on the chassis)
    'plate': ['Yam_R1_License_Plate'],
}
d = sys.argv[1]; src = os.path.join(d, 'chassis.obj')
V, VT, VN, objs, order, cur = [], [], [], {}, [], None
SRC_HEADER = open(src).read().split('\n', 2)[1] + '\n'
for line in open(src):
    t = line.split()
    if not t: continue
    k = t[0]
    if k == 'v': V.append(line)
    elif k == 'vt': VT.append(line)
    elif k == 'vn': VN.append(line)
    elif k == 'o': cur = line[2:].strip(); objs[cur] = []; order.append(cur)
    elif k in ('usemtl', 'f'): objs[cur].append(line)
want = {o for v in PARTS.values() for o in v}
assert want <= set(objs), want - set(objs)
def write(path, names, header=None):
    maps = [{}, {}, {}]; out = [[], [], []]; body = []
    def remap(tok):
        parts = (tok.split('/') + ['', '', ''])[:3]; res = []
        for k, p in enumerate(parts):
            if p == '': res.append(''); continue
            i = int(p)
            if i not in maps[k]: maps[k][i] = len(maps[k]) + 1; out[k].append(i)
            res.append(str(maps[k][i]))
        return '/'.join(res)
    for n in names:
        body.append('o %s\n' % n)
        for l in objs[n]:
            body.append(l if l.startswith('usemtl') else 'f ' + ' '.join(remap(x) for x in l.split()[1:]) + '\n')
    with open(path, 'w') as f:
        f.write('mtllib R1.mtl\n' + (header or '# %s: split from chassis.obj, chassis COM frame (see Tools/r1_visual_prep/split_chassis_parts.py)\n' % os.path.basename(path)))
        f.writelines(V[i-1] for i in out[0]); f.writelines(VT[i-1] for i in out[1]); f.writelines(VN[i-1] for i in out[2]); f.writelines(body)
for suffix, names in PARTS.items():
    write(os.path.join(d, 'chassis_%s.obj' % suffix), names)
write(src + '.new', [o for o in order if o not in want], header=SRC_HEADER); os.replace(src + '.new', src)   # the chassis keeps its original header
