# Phase 1 prototype
Run from repository root: python -m http.server 8000, then open http://localhost:8000. Requires internet for pinned Three.js CDN modules.

Acceptance: select each orange point and drag along axes; verify grey endpoints remain fixed; orbit and pinch; toggle wireframe; change diameter; save, reset and reload JSON; reject altered endpoint JSON. Check desktop and Android independently.

Limitations: sampled Catmull-Rom spline, approximate curvature, no enforced endpoint tangent, collision or fabrication constraints. Dimensions are arbitrary. JavaScript modules used for zero-build prototyping instead of planned TypeScript; migrate after acceptance. No browser validation performed yet.
