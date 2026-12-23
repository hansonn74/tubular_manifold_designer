# Assembly save/load
- Save from the assembly page when not dragging, including unsuccessful layouts.
- Attach the downloaded JSON for investigation; no need to obtain a successful fit first.
- Version 1 stores mm/degree fixture poses, collector mouths/T3, runner guides, socket assignments, locks, topology/loop, stubs, candidate indices, tolerances, compact settings and viewport. Solver revision and tube dimensions are included for provenance.
- Imported state is validated before fitting. Candidate indices may be clamped if recomputation offers fewer candidates. The previous assembly is an undo step; the original diagnostic data, stale route shapes and prior edit history are not installed into the live solver. Retain the original file for investigation.
- Diagnostics include each current/previous/missing fit, parts, mitres, sample-based clearances (including previous fits, if present), search messages and up to 20 recent completed edits/search outcomes. These are not manufacturing certification.
- The V10 STL is not embedded; load the separate original STL if unavailable.
- In Compact fabrication mode, the Max joint field controls total centreline deviation, currently up to 10° (5° per mating face for the symmetric mitre). Explicit return/loop/required-guide routing also uses this setting. Guide-driven direct routes do not use mitred fitting. Neither setting permits misalignment at fixed interfaces.

## Freeform collector development
- V10 remains the original radial STL, V14 is a near-parallel staggered mouth seed (48.3 mm OD, nominal 55 mm pitch and 48 mm row spacing). All concept mouths can move and rotate independently; the runner connected to each mouth refits on release. Hide the preview with Show merge when laying out the endpoints.
- The provisional merge is five intersecting lofted surfaces between the exact mouths and a common 76.3 mm round outlet at the collector datum. Its sampled exterior determines concept packaging bounds. It is not a Boolean-unioned hollow solid and does not certify inside flow, weld access, collector-to-runner clearance or manufacturability. V10 uses its audited STL bounds.
- T3 geometry is not displayed or counted in packaging. Existing provisional T3 values remain in JSON for compatibility but do not dictate preset placement; the collector outlet datum stays fixed. The older V12 trial retains its previously tested position.
