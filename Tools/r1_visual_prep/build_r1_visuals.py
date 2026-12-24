#!/usr/bin/env python3
"""Offline asset prep (not used at runtime, not part of the test suite): bakes the 2022 Yamaha R1 OBJ into one OBJ per
simulated body, expressed in that body's COM frame at the reference pose, so the BodyVisualProxy needs no mesh offset or scale.
Usage: build_r1_visuals.py <R1.obj> <R1.mtl> <cfg.json from dump_motorcycle_config.gd> <out_dir>
The MTL is the one written by blender_materials.py (the material look is authored there, not here); re-fixing its paths below is idempotent.
Model frame: +X right, +Y forward, +Z up, metres.  Sim frame: +X right, +Y up, -Z forward.  Presentation only."""
import sys, json, numpy as np
from objtools import load, verts
obj_path, mtl_path, cfg_path, out = sys.argv[1:5]
cfg = json.load(open(cfg_path)); V, VT, VN, G, _ = load(obj_path)
sim2 = lambda p: np.array([-p[2], p[1]])            # sim world -> (forward, up)
J = {k: sim2(v['p']) for k, v in cfg['joints'].items()}; a_sim = sim2(cfg['joints']['steering_head']['a'])
cross = lambda a, b: a[0]*b[1] - a[1]*b[0]
bbc = lambda P: np.array([(P[:, 1].min()+P[:, 1].max())/2, (P[:, 2].min()+P[:, 2].max())/2])
TF = verts(V, G['Yam_R1_Front_Wheel'], 'Front_Tire'); TR = verts(V, G['Yam_R1_Rear_Wheel'], 'Rear_Tire')
hf, hr = bbc(TF), bbc(TR); Rf = np.hypot(TF[:, 1]-hf[0], TF[:, 2]-hf[1]).max(); Rr = np.hypot(TR[:, 1]-hr[0], TR[:, 2]-hr[1]).max()
RAKE_MODEL = np.radians(24.0)                        # R1 spec; verified: fork stub centre is 1.2 mm from this axis through the hub
d = np.array([-np.sin(RAKE_MODEL), np.cos(RAKE_MODEL)]); piv = np.array([-0.16705, 0.46131])   # pivot: circle fit of swingarm lug
rot = lambda t: np.array([[np.cos(t), -np.sin(t)], [np.sin(t), np.cos(t)]])
sC = cross(a_sim, J['swingarm_pivot']-J['steering_head']) / cross(d, piv-hf)
thC = np.arctan2(a_sim[1], a_sim[0]) - np.arctan2(d[1], d[0])
v_m, v_s = hr-piv, J['rear_axle']-J['swingarm_pivot']
sS = np.linalg.norm(v_s)/np.linalg.norm(v_m); thS = np.arctan2(v_s[1], v_s[0]) - np.arctan2(v_m[1], v_m[0])
# name -> (scale, theta, model anchor, sim anchor)
T = {'frame': (sC, thC, piv, J['swingarm_pivot']), 'swing': (sS, thS, piv, J['swingarm_pivot']),
     'fwheel': (cfg['fr']/Rf, 0.0, hf, J['front_axle']), 'rwheel': (cfg['rr']/Rr, 0.0, hr, J['rear_axle']),
     'fender': (cfg['fr']/Rf, thC, hf, J['front_axle'])}
P = 'Yam_R1_'
MAP = {  # body -> [(object, transform)]  ; 'obj*upper'/'obj*lower' would split an object at z=0.62 (unused: the fork object goes whole to steering, collars included)
 'chassis': [(P+n, 'frame') for n in ['Body','Headlights','Glasses','Frame_&_Engine','Front_End_&_Dash','Left_Mirror','Right_Mirror','License_Plate','Left_Indicator','Right_Indicator','Tail','Exhaust','Fuel_Cap','Kick_Stand','Quickshifter_Linkage','Rear_Brake_Actuator','Right_Rider_Footpeg','Left_Rider_Footpeg','Shock_Strut_Tower','Shock_Strut','Spring','Gear_Lever','Quickshifter','Brake_Lever','Taillight']],
 'steering': [(P+'Front_Forks_and_Handle_Bars', 'frame')] + [(P+n, 'frame') for n in ['Front_Brake_Lever_Adjuster','Clutch_Lever','Indicator_Switch','Menu_Select_Switch','Modes_Switch','Hazards_Switch','Front_Brake_Lever','Front_Brake_Actuator','Highbeam_Flasher','Horn_Switch','Key','Killswitch','Lights_Switches','Modes_Selector_Switch','Throttle']],
 'fork_slider': [(P+'Front_Fender', 'fender')],
 'swingarm': [(P+n, 'swing') for n in ['Rear_Swingarm','Chain','Suspension_-_Swingarm_Linkage','Shock_-_Swingarm_Linkage']],
 'front_wheel': [(P+'Front_Wheel', 'fwheel')], 'rear_wheel': [(P+'Rear_Wheel', 'rwheel')]}
DROPPED = {'Chain_Path': 'helper curve, no faces', 'Material_Plane': 'flat 0.25 m helper plane at z=0'}
used = {n.split('*')[0] for v in MAP.values() for n, _ in v}
assert used | set(DROPPED) == set(G), set(G) ^ (used | set(DROPPED))
def qmat(q):
    x, y, z, w = q; return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
def to_world(p, n, tname):
    s, th, m0, s0 = T[tname]; R = rot(th)
    fu = s*(R @ (p[1:]-m0)) + s0; w = np.array([s*p[0], fu[1], -fu[0]])
    nn = None
    if n is not None: r = R @ n[1:]; nn = np.array([n[0], r[1], -r[0]])
    return w, nn
import os; os.makedirs(out, exist_ok=True); report = {}
for body, parts in MAP.items():
    pos = np.array(cfg['bodies'][body]['pos']); Rb = qmat(cfg['bodies'][body]['q']).T   # world -> local
    vo, to, no, lines, allp = {}, {}, {}, [], []
    def idx(store, lst, key, val):
        if key not in store: store[key] = len(store)+1; lst.append(val)
        return store[key]
    vl, tl, nl = [], [], []
    for name, tname in parts:
        base, _, sel = name.partition('*'); faces = G[base]
        lines.append('o ' + base); cur = None
        for mat, ix in faces:
            if sel:
                z = np.mean([V[i[0]][2] for i in ix]); 
                if (sel == 'upper') != (z >= 0.62): continue
            if mat != cur: lines.append('usemtl ' + str(mat)); cur = mat
            fs = []
            for (a, b, c) in ix:
                w, nn = to_world(V[a], VN[c] if c >= 0 and len(VN) else None, tname)
                lp = Rb @ (w-pos); allp.append(lp)
                ia = idx(vo, vl, tuple(np.round(lp, 6)), lp)
                it = idx(to, tl, tuple(VT[b]), VT[b]) if b >= 0 else None
                inn = None
                if nn is not None: ln = Rb @ nn; ln /= (np.linalg.norm(ln) or 1); inn = idx(no, nl, tuple(np.round(ln, 5)), ln)
                fs.append(f"{ia}/{it if it else ''}/{inn if inn else ''}")
            lines.append('f ' + ' '.join(fs))
    with open(f'{out}/{body}.obj', 'w') as f:
        f.write(f'mtllib R1.mtl\n# {body}: baked in the body COM frame at the reference pose (see Tools/r1_visual_prep)\n# materials: R1.mtl, authored in Blender (Tools/r1_visual_prep/blender_materials.py)\n')
        f.writelines('v %.6f %.6f %.6f\n' % tuple(v) for v in vl); f.writelines('vt %.6f %.6f\n' % tuple(t) for t in tl)
        f.writelines('vn %.5f %.5f %.5f\n' % tuple(n) for n in nl); f.write('\n'.join(lines)+'\n')
    A = np.array(allp); report[body] = {'verts': len(vl), 'aabb_min': A.min(0).round(4).tolist(), 'aabb_max': A.max(0).round(4).tolist()}
# materials: keep the MTL, point every texture at the bundled PNGs
import re
txt = open(mtl_path, errors='ignore').read()
missing = set()
def _fix(m):
    name = m.group(2).replace(' ', '_')
    if not os.path.exists(f'{out}/textures/{name}'): missing.add(name); return ''
    return f"{m.group(1)} textures/{name}"
txt = re.sub(r'(map_\w+)[ \t]+[^\r\n]*[\\/]([^\\/\r\n]+)', _fix, txt)
txt = re.sub(r'(?m)^[ \t]*Ka[ \t].*\r?\n', '', txt)   # Godot ignores ambient (Ka) in PBR and warns
open(f'{out}/R1.mtl', 'w').write(txt); print('texture maps dropped (file not supplied):', sorted(missing))
print(json.dumps({'scales': {k: round(float(v[0]), 4) for k, v in T.items()}, 'pitch_deg': {k: round(float(np.degrees(v[1])), 2) for k, v in T.items()}, 'model_wheel_R': [round(float(Rf), 4), round(float(Rr), 4)], 'bodies': report}, indent=1))
