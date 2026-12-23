# Phase 3 — Increment 4: parametric collector prototypes

Base: ff37220392c649f57f757c32a03b4339b1095e51. Original V10 and existing runner topology retained.

## Collector models
All dimensions provisional except the V10 source interface. Local outlet datum Z=0, incoming flow towards -Z.
- V10: original 46 mm pitch radius, 45° direction and 42 mm mouth height; original STL when loaded. Existing 18 mm transition.
- V11: 46 mm pitch radius, 18° inward inclination and 29 mm mouth height; zero separate transition.
- V12: 3+2 staggered mouths at X [-55,0,55,27.5,-27.5], Y [-24,-24,-24,24,24], Z [32,28,32,36,36] mm; inward inclination 8–15°. Zero separate transition.
- V13: elongated linear layout, X [-110,-55,0,55,110], Y=0, Z [38,32,28,32,38] mm, inward inclination 0–28°. Zero separate transition.

V11–V13 are conceptual convex packaging envelopes connecting actual 48.3 mm mouth rings to the T3 aperture perimeter; not CAD-ready merged tube solids. The V10 mesh remains separate and immutable. The T3 dimensions remain provisional. Changing presets preserves the turbo flange centroid and orientation in world space. All mouth positions/angles are editable on concept presets; span X/Y controls scale centre positions and max Z changes height. T3 offset, orientation and transition length can be set independently or positioned using a gizmo. Overall collector and head movement remains available. Zero all stubs and Load V12 trial edits are undoable.

## Comparison and constraints
Compare collectors runs the existing bounded assembly solver on all four standard presets in a cancellable worker. Fixed head flange, turbo mounting plane, guide/loop poses, individual topology and clearance target. Each valid result can be applied as one undoable edit. Any user edits invalidate comparison application. Overall envelope depth = maximum of conservative runner depth and collector/T3 fixture projection from head face; fixture bounds and mouth separation screen are included. Inlet centre separation uses a conservative OD-based distance proxy. V10 bounds from original STL audit. Width/height limits constrain collector/T3 as well as runners. Individual routes and full assemblies still need actual solid interference, weld access and flow validation; a compatible result only certifies the bounded sampled runner-to-runner screen.

## Controlled comparison
Same initial head pose and collector orientation, original collector datum Y=190 mm, T3 plane preserved, five zero-length head stubs, direct topology, 48.3 mm OD, 57 mm CLR, max 10° joint deviation and 5 mm clearance target.

| Preset | Fixture depth mm | Complete envelope mm | Result |
|---|---:|---:|---|
| V10 | 251.7 | 273.7 | Compatible candidate |
| V11 | 256.8 | — | No compatible candidate |
| V12 | 237.9 | 239.4 | Compatible candidate |
| V13 | 228.0 | — | No compatible candidate |

V12 total centreline runner length 1525.0 mm vs V10 1728.4 mm. Reconstructed V12 trial has 6.7 mm minimum sampled clearance and five closed routes. V12 depth 12.5% less than V10 in this controlled comparison. The V10 result improves on previous increments because analytic tangent evaluation/updated candidate enumeration and zero stubs were used, not because the V10 geometry changed. V12 trials at Y=160 and 130 mm did not find compatible arrangements with either original collector orientation or +35° X tilt (T3 orientation preserved). Bounded search failure does not prove physical infeasibility.

## Tests
45 automated tests (35 previous and 10 added), including baseline V10 interface, distinct mouths, parameter and pose transformations, T3 preservation, new candidate end tangents, fixture bounds, undo, tiny-arc tangent regression, and reproducible V12 trial. Browser/WebGL acceptance remains pending; CDN access unavailable in execution environment. The supplied trial is a routing/packaging prototype, not fabrication-ready.
