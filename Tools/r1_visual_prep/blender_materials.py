#!/usr/bin/env python3
"""Offline asset prep (Blender 4.x, headless; not used at runtime, not part of the test suite): authors the material look of the R1 model IN BLENDER
and writes the MTL that Godot imports, so the game needs no material code at load time.
Usage: blender -b --python blender_materials.py -- <2022 Yamaha R1.obj> <textures_dir> <out R1.mtl> [--baseline]
  <textures_dir>  folder with the bundled PNGs (Brake_Discs.png, ...). The original OBJ's MTL points at the artist's D:/ drive; each image node is
                  re-pointed at the bundled file of the same name (spaces -> underscores) so Blender sees the real textures.
  --baseline      apply NO edits (round-trip check: the exported MTL must equal the original's materials).
The edits are made on the Principled BSDF nodes (the exporter turns them into Kd / d / Ke / map_*):
  * bare metal (no image texture: bolts, footpegs, levers, fork tubes, exhaust trim) -> dark gray / silver base color
  * Windshield -> transparent (alpha 0.25, the same as the model's Glass material)
  * Display (dash screen) -> black: the TFT screen image and its emission are removed
Glass, lights, indicators and reflectors are left exactly as the artist made them.
The exported MTL is then post-processed like build_r1_visuals.py does (texture paths -> textures/<name>, Ka lines dropped: Godot ignores ambient in
PBR and warns), so the result can be copied to Assets/Models/YamahaR1/R1.mtl as is. Geometry is NOT touched or re-exported."""
import bpy, os, re, sys, tempfile

argv = sys.argv[sys.argv.index('--') + 1:]
obj_path, tex_dir, out_mtl = argv[0], argv[1], argv[2]
BASELINE = '--baseline' in argv

METAL_COLOR = (0.30, 0.31, 0.33, 1.0)   # dark gray / silver (Kd as Godot reads it)
METAL_MATERIALS = ['Bolts', 'Forks', 'Mechanicals-Aluminum', 'Front_End_-_Aluminum', 'Exhaust-Aluminum', 'Muffler-Aluminum']
WINDSHIELD_ALPHA = 0.25
BLACK = (0.0, 0.0, 0.0, 1.0)

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.wm.obj_import(filepath=obj_path)   # default axes: the exporter's default axes undo them, so the MTL is unaffected either way

# Re-point image nodes at the bundled textures (the MTL names a folder on the artist's machine).
bundled = {f.lower(): f for f in os.listdir(tex_dir)}
for image in bpy.data.images:
    key = os.path.basename(image.filepath.replace('\\', '/')).replace(' ', '_').lower()
    if key in bundled:
        image.filepath = os.path.join(tex_dir, bundled[key])
        image.reload()


def bsdf_of(name: str):
    material = bpy.data.materials[name]   # KeyError = the model changed: fail loudly instead of editing nothing
    return material, next(n for n in material.node_tree.nodes if n.type == 'BSDF_PRINCIPLED')


def unlink(node, socket_name: str) -> None:
    for link in list(node.inputs[socket_name].links):
        source = link.from_node
        node.id_data.links.remove(link)
        if source.type == 'TEX_IMAGE' and not any(o.links for o in source.outputs):
            node.id_data.nodes.remove(source)


# Blender's OBJ importer drops the DRLs' emission (MTL: Ke 5 5 5); restore it so the exported MTL keeps the artist's value (all modes).
_, bsdf = bsdf_of('DRLs')
bsdf.inputs['Emission Color'].default_value = (1.0, 1.0, 1.0, 1.0)
bsdf.inputs['Emission Strength'].default_value = 5.0

if not BASELINE:
    for name in METAL_MATERIALS:
        _, bsdf = bsdf_of(name)
        assert not bsdf.inputs['Base Color'].links, name + ' has an image texture: not bare metal'
        bsdf.inputs['Base Color'].default_value = METAL_COLOR

    material, bsdf = bsdf_of('Windshield')
    bsdf.inputs['Alpha'].default_value = WINDSHIELD_ALPHA
    material.blend_method = 'BLEND'   # viewport only; the exporter writes d from the Alpha input

    material, bsdf = bsdf_of('Display')
    unlink(bsdf, 'Base Color')
    unlink(bsdf, 'Emission Color')
    bsdf.inputs['Base Color'].default_value = BLACK
    bsdf.inputs['Emission Color'].default_value = BLACK
    bsdf.inputs['Emission Strength'].default_value = 0.0

tmp = tempfile.mkdtemp()
bpy.ops.wm.obj_export(filepath=os.path.join(tmp, 'R1.obj'), path_mode='STRIP', export_materials=True)
text = open(os.path.join(tmp, 'R1.mtl'), errors='ignore').read()

# Same post-processing as build_r1_visuals.py: bundled texture paths, drop maps whose file was not supplied, drop Ka.
missing = set()
def fix(m):
    name = m.group(2).replace(' ', '_')
    if not os.path.exists(os.path.join(tex_dir, name)):
        missing.add(name)
        return ''
    return f"{m.group(1)} textures/{name}"
text = re.sub(r'(map_\w+)[ \t]+(?:[^\r\n]*[\\/])?([^\\/\r\n]+)', fix, text)   # path_mode STRIP writes bare file names; any folder prefix is dropped too
text = re.sub(r'(?m)^[ \t]*Ka[ \t].*\r?\n', '', text)
text = re.sub(r'(?m)^# Blender.*\n# www\.blender\.org\n', '', text)
header = '# R1 materials: authored in Blender (Tools/r1_visual_prep/blender_materials.py%s)\n' % (' --baseline' if BASELINE else '')
open(out_mtl, 'w').write(header + text)
print('BLENDER_MATERIALS_DONE baseline=%s maps dropped (file not supplied): %s' % (BASELINE, sorted(missing)))
