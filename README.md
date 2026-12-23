# Tubular Manifold Designer

Browser-side parametric tube routing for rapid fabrication prototyping.

## Governance
- One feature branch per phase; merge only after acceptance.
- Millimetres and degrees; versioned JSON is authoritative.
- Lightweight centreline geometry during editing; expensive CAD and jigs only on demand.
- Separate geometry, constraints, viewport, fabrication and export modules.
- Record assumptions and test results; do not claim fabrication readiness from visual fit alone.

## Roadmap
1. Single runner: fixed endpoints, draggable controls, orbit/pan/zoom, wireframe/solid, length and curvature, JSON save/load, desktop and Android acceptance.
2. Fabrication: standard elbows, partial cuts, straight sections, mitred joints, fixed endpoint tangents.
3. Five runners, flange and collector, collision and packaging envelopes.
4. Optimisation: length, weld count, depth, access and material.
5. STEP/STL, cut lists, templates and approved PLA jigs.

## Provisional defaults
Maximum joint centreline deviation 10 degrees (symmetric mitre 5 degrees per face), runner clearance 5 mm, minimum straight 10 mm, runner length variation +/-10%. These are adjustable and not validated manufacturing limits.

## Phase 1
Three.js and TypeScript planned. Arbitrary dimensions for interaction testing only. No fabrication claims. No exact vehicle measurements required until packaging validation.

## Phase 3 — Increment 1
Run `python -m http.server 8000` from the repository root and open
`http://localhost:8000/manifold.html`. The page uses the same pinned Three.js CDN as the previous editors.

Select a runner and drag the orange guide points; use Move/Rotate on either the head flange or the collector. Both fixture bodies can also be selected directly in the viewport. The corresponding position and rotation fields provide precise placement.
The original V10 collector asset is loaded automatically if placed at
`assets/v10_5into1_clickfit_collector.stl`, or choose it with the local file picker.
The file is not bundled in Git; use the original 55,926-triangle STL from the CAD project Library.
Without it the five exact socket rings remain visible and routing still works.
See [Phase 3 Increment 1](docs/phase_03_increment_01.md).

## Phase 3 — Increment 2
Open `manifold.html`, place both fixtures, and choose **Compact fabrication** for compact individual fits or **Compact assembly** to search compatible socket assignments and route combinations without moving fixtures. Adjust the joint, clearance and envelope settings as needed. Successful searches can be undone; cancelled/failed searches do not change the assembly. See [compact routing notes](docs/phase_03_increment_02.md).

## Phase 3 — Increment 3
Select a runner, choose **180° return**, **270° loop** or **Required guides**, and edit the loop pose or guides. **Find loop position** seeds a fixed stock-elbow return; **Move loop** and **Rotate loop** allow freehand placement. Adjust loop extension and head stub length, including zero. Global compact search retains these explicit topologies and poses. See [topology notes](docs/phase_03_increment_03.md).

## Phase 3 — Increment 4
Select V10, V11, V12 or V13 under **Collector design**. The three new prototypes have editable mouth positions and angles, dimensions, and independently positionable T3 flange. **Compare collectors** searches all four presets while preserving the turbo mounting plane; use a successful result or **Load V12 trial** to inspect the tested 239.4 mm complete envelope. **Zero all stubs** is a separate undoable command. Concept bodies are translucent packaging envelopes, not manufacturable collector meshes. See [collector notes](docs/phase_03_increment_04.md).
