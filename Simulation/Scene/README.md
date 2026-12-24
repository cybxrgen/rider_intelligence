# Scene objects and the F2 scene editor

Thin geometry layer on top of the EXISTING physics. Nothing in the solver, SimWorld, ContactConstraint, TirePatchNormalSupport,
BoxGroundContact or the motorcycle code was modified. The only edited existing file is `Scenes/motorcycle_test.gd` (F2 hooks).

| File | Role |
|---|---|
| `scene_shape.gd` | Pure math. Exact closest point / outward normal / signed distance for ramp, box, ball, cone; mass properties; meshes. |
| `feature_contact.gd` | `ContactConstraint` subclass that re-seats its anchors and normal from the layer every step (same pattern as `BoxGroundContact`). |
| `ramp_tire_patch.gd` | `TirePatchNormalSupport` subclass overriding only `prepare()`: re-seats the patch plane on the ramp feature nearest to the hub. |
| `scene_broadphase.gd` | `SimForceProvider` (applies no force): once per step enables/disables the slots of far-apart pairs so the solver skips them. |
| `scene_layer.gd` | Objects (spec -> SimRigidBody -> visual) and the wiring of every pair that can touch. |
| `../../Scenes/scene_editor.gd` | F2 editor: free camera, drag-and-drop window (DraggablePanel), selection, move, sliders, delete. |

## Contacts created (all generic ContactConstraint, Coulomb friction mu = sqrt(mu_a mu_b))
- object points (box corners, cone apex + 12 rim points, ball centre - n R) against: ground, ramps, other objects, the 4 motorcycle collision boxes;
- motorcycle collision-box corners against every object;
- each wheel against each dynamic object: one rigid point contact at the tread point facing the nearest feature (decision: generic contact);
- each wheel against each ramp: the existing tyre patch (real traction and compliance).

## Known limitations (documented, not hidden)
- Vertex-vs-face contacts only: edge-edge contact (e.g. a box edge on a ramp edge) is not detected.
- Wheel vs dynamic object is rigid (no tyre compliance); wheel vs ramp uses the tyre patch but ignores near-side-wall hits (|n.axle| > 0.8).
- A ramp's own vertices are not tested against the motorcycle (ramps are static; collision boxes and wheels are).
- Ramps are always fixed; box/ball/cone are always dynamic. Max 24 objects. Objects reset to their placed pose on R.
- Cost: about 2 ms/frame per extra object headless (baseline bike 9 ms, 4 objects 17 ms).
- Verified headless only (no display): shapes, resting/stacking, ramp climb, push of a box, editor logic with synthetic mouse events.
  The visual drag-and-drop feel has not been looked at on a real screen.

## Checks (headless, Godot 4.7-stable): `--headless --path . --script res://Tests/<name>.gd`
`scene_shape_check`, `scene_layer_check`, `scene_cost_check`, `editor_smoke`, `editor_mouse`.
