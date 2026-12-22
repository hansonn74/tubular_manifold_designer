# Phase 3 — Increment 3: explicit runner topology

Base: 5728ed25dfb6063519a849320c3e41b2628faa39. Retains original collector and both fixture controls.

## UI
Each runner has a topology selector:
- Direct / guides: previous guide-driven or compact selection, depending on routing mode.
- 180° return: rigid two-stock-elbow subchain.
- 270° loop: rigid three-stock-elbow subchain.
- Required guides: compact solver requires each guide within the chosen tolerance, in sequence, or returns no fit.

The orange loop centreline and anchor remain visible even if no full route fits. Move/Rotate loop attaches the same 3D gizmo used for fixtures; loop extension inserts a straight between the first and second bends, retaining 57 mm nominal radius. Find loop position searches alternative initial orientations, head-plane placements, and leads in a cancellable worker. Selecting a loop initially seeds a head-plane return and starts the search if no full fit is found. The search changes only the selected loop and does not move the collector, head flange or other runners. Undo/redo stores topology, anchor, rotation, span, guides, sockets, and fixture poses. Lock freezes loop and guide edits. Loop positions are in world coordinates, remaining fixed when a fixture moves; bridges refit.

Head stub length per runner adjustable 0–100 mm, default 22.5 mm. Zero emits no straight. The displayed head-plane clearance near the port uses the projected tube radius to allow a bend starting directly at the flange. Individual custom and loop routing use compact geometry regardless of the direct routing mode. Global compact assembly preserves explicit topology and loop pose; it does not silently move or remove a loop.

## Geometry
Loop chain is constructed from 90° circular elbows with optional straight extension. It is not a freeform spline. Two exact endpoint-closure bridges are generated independently using an analytic two-arc connector (sample middle tangent, solve three straight lengths) and polygon fillets with permitted mitres. Source, target and loop-end tangents are coaxial. An exact one-arc connector is also supported. Candidates include an approximate sampled self-interference screen for non-neighbouring portions of the chain. Analytic connectors also supplement direct compact routing.

## Evidence
- At collector Y=190 mm (same initial orientation), runner 1 can retain an explicit 180° return or 270° loop at zero head stub, both below 200 mm conservative runner depth. This is an individual-runner test, not a complete interference-free assembly.
- A five-runner trial at this same pose with zero stubs and the fixed 180° return did not find a compatible assembly with 5 mm clearance in the bounded search. No proof of geometric infeasibility.
- Unit/regression tests include zero-length stub, rigid loop templates, exact bridge, 180° and 270° tight runner fits, ordered required guides, invalid loop no-fallback, and undo/redo.
- Browser acceptance remains pending; CDN not accessible in execution environment.

## Outstanding
Actual collector/body and vehicle interference, welding access, stock geometry measurements, exact solid mitres and thermally validated clearance remain separate engineering checks. The 190 mm test result indicates further improvement of assembly search and possibly collector geometry is still necessary.
