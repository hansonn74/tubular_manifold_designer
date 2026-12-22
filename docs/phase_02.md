# Phase 2 — increment 1
Branch based on desktop-accepted Phase 1, not main; Android acceptance still pending.
Pure centreline primitives and joint validation, no viewport changes. Run node --test tests/fabrication.test.mjs with Node.js 20+.
A joint deviation is the angle between forward centreline tangents. For equal diameter straight cylindrical ends, symmetric mitres use half that angle on each face. Curved elbow cut surfaces require separate exact surface-intersection checks; centreline validation alone does not prove matching faces, wall thickness, welding access or manufacturability.
Next: interactive component-chain editor with fixed endpoint poses, elbow stock library, roll/sweep parameters, and endpoint residual display. Then constrained solver and collision checks.
Tests authored but not yet executed.
