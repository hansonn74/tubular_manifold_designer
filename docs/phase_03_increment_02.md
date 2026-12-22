# Phase 3 — Increment 2: compact fabrication routing

Base: e96deec0ae2acab6df8e8c4b12eebe5e2ff13a84. Existing guide-driven solver remains the initial mode. The V10 STL and both fixture poses are unchanged.

## Controls
- Compact fabrication mode refits individual runners with zero-length intermediate straight allowed, partial 57 mm CLR elbows and configurable total joint deviation 0–10 degrees.
- Compact assembly searches alternate unique socket assignments and combinations of up to 16 candidate routes per pair (bounded subset in the global search). The search runs off the UI thread; Cancel discards the search. Both fixture poses remain fixed. Locked guides and their socket assignments are retained. Failed searches leave the existing assembly unchanged. A successful search is a single undoable edit.
- Target runner-to-runner clearance default 5 mm. Optional maximum depth, width and height relative to the head datum; zero means no limit. Width and height are centred on the datum. The conservative radial envelope is calculated from centreline samples plus the tube radius. This checks runners, not the collector/T3/engine bay solids.
- Mitre ring and projected join surfaces illustrate a symmetric cut plane; cut list reports per-face angle and flags short straight pieces. This is an approximation, not an exact swept solid trimming or approved cut template. Socket and stub tangents remain coaxial. Dragging in compact mode refits on release, rather than at each pointer event.

## Solver
For a polygon turn angle A and symmetric face tilt f, arc sweep is A−2f and trim is R sin((A−2f)/2)/cos(A/2). This preserves endpoint closure and nominal radius. Each face tilt is at most half the permitted joint deviation. Adjacent bends can share an exact joint; no degenerate straight is emitted. Candidate generation uses guide subsets, variable leads, alternate head-plane offsets, direct-join root solving and legacy candidates. All bends exceeding 90 degrees are split into stock pieces. Global search filters candidate pairs by sampled polyline distance (with sagitta allowance), enforces distinct sockets, and ranks combinations by runner depth, length and piece count. It is bounded, not a proof of feasibility or global optimum.

## Regression
- Original 20 tests plus 7 compact tests, including direct 90° elbow weld, 10° mitred direct weld, fixed endpoint tangents, depth and width constraints, crossing detection and whole-assembly depth reduction.
- Default fixture pose (collector Y=270 mm): 513.1 mm baseline conservative runner-depth estimate, compact 349.9 mm; nominal total runner centreline length excluding flange stubs decreased from 2626.1 to 1886.5 mm. The result met the 5 mm sampled pairwise clearance target. This is a software test, not an engine fitment result.
- At collector Y=190 mm, no compatible candidate found with the original collector orientation and 5 mm target. Does not prove infeasibility; modify pose or investigate collector geometry.
- Browser interaction testing remains pending (Three.js CDN not accessible in execution environment). Geometry tests run with Node.

## Outstanding
Self-interference, interference with actual fixture and vehicle solids, welding access, bend stock end shape, exact mitre cut geometry, validated clearance at temperature, true packaging measurements, and runner length balance remain outstanding. Do not use the displayed cut list as a manufacturing release. Compact candidate mode can show individual collisions; the global search rejects sampled runner-to-runner clashes.
