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
