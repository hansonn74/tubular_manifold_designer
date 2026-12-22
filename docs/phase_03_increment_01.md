# Phase 3 — Increment 1: five-runner assembly

Base: phase_02_fabrication_constraints at 9dbeb7d5ff207243f009532a82e41b1ccceff268.
The single-runner editor is retained. New entry point: manifold.html.

## Geometry data
- HF-001 from mondeo_cad_and_fabrication, commit 5e56003776c26f271613750462689b8c61b34ebd, component_library/flanges/hf_001.json. Overall envelope 494 × 58 × 16 mm, five 48 mm ports, 91 mm pitch, twelve 8 mm bolt holes. Chamfers not included (dimensions pending). Head front face at Y=0; P3 at X=Z=0. 
- Original v10_5into1_clickfit_collector.stl: 2,796,384 bytes, 55,926 triangles. SHA-256 ce8c3030cc6d37186780ac7c90824c07927c48eb0d4c54a226630edf778f4809. Socket centres at radius 46 mm and height 42 mm, every 72°, inward/downward flow at 45°. The actual STL can be read from the user's local file or served from assets/. No substitute solid is used.
- T3 112 × 76 × 12 mm plate envelope, nominal 60 × 43 opening and 18 mm transition; placeholder geometry only, no bolt holes pending dimensions.
- Provisional tube OD 48.3 mm, CLR 57 mm, head stubs 22.5 mm. Bends split at 90°; no arbitrary mitre generation. Chord measurements pending verification.
- Initial collector origin (0,270,70) mm is an interaction demonstration, not a vehicle fitment estimate.

## Interaction
Five separately selectable runners; three guide handles per runner; lock freezes guide coordinates, not endpoint refits. One-to-one socket reassignment swaps ports. Independent head flange and collector translation/rotation refit all five; click either fixture to attach the translation gizmo or select its Move/Rotate control. previous fit retained only for identical endpoint poses. Undo/redo snapshots include both fixture poses, guides, locks, socket assignment and candidate selections. Weld rings at piece boundaries, cut list and sampled clearance warnings. The selected route is fitted to guides heuristically; not guaranteed to pass through each guide.

## Verification
Run node --test tests/*.test.mjs. 20 tests: original 12 plus 8 new tests covering socket geometry, rigid transform, 90° splitting, initial five fitted chains and clearance, head flange and collector movement, socket remapping/history, and overlap warning. Initial minimum sampled tube-to-tube clearance ~5.78 mm. Pairwise centreline samples at <=5 mm spacing; excludes collector/flange interference, self-interference, weld access and engine bay constraints. Even positive sampled clearance is not a certified solid collision check.
Browser acceptance remains pending; CDN access is unavailable in the execution environment. Do not merge to main before acceptance.
