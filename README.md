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

## Phase 3 — Increment 4 (historical; superseded by Increment 5)
Select V10, V11, V12 or V13 under **Collector design**. The three new prototypes have editable mouth positions and angles, dimensions, and independently positionable T3 flange. **Compare collectors** searches all four presets while preserving the turbo mounting plane; use a successful result or **Load V12 trial** to inspect the tested 239.4 mm complete envelope. **Zero all stubs** is a separate undoable command. Concept bodies are translucent packaging envelopes, not manufacturable collector meshes. See [collector notes](docs/phase_03_increment_04.md).

## Phase 3 — Increment 5
**Save assembly (.json)** downloads a versioned, editable project snapshot even if none of the five runners fit. **Load assembly** validates the file, restores editable geometry and view, and recomputes routes with the current solver. Undo returns to the previous geometry. The snapshot includes selected candidate indices, fit diagnostics, sampled clearance, recent completed edits/search outcomes, and whether the V10 asset was loaded; the STL itself is not embedded. Previous (stale) fits and imported history are diagnostic evidence in the original file, not reinstated as current valid routes. Keep the original export when submitting a problematic design. See [assembly interchange](docs/phase_03_increment_05.md).

Use **V14 freeform parallel mouths** as a compact starting point, not a prescribed collector. Select a mouth then **Move mouth** / **Rotate mouth** to adjust the connected tube endpoint freehand. Toggle **Show merge** to inspect the provisional five-way loft or position bare mouths. T3 is no longer displayed or included in the packaging screen; collector presets preserve the outlet datum. The loft is only a visual merge preview, not a watertight CAD model or validated flow path.

## Follow-on workstream — exhaust routing and silencer placement
After the manifold workflow is proven, adapt the reusable routing, component pose, joint and clearance engines for underbody exhaust layout. Support multiple fixed/adjustable fixtures, pipe diameters, stock bends, reducers, Y-pieces, catalysts, valves and silencers with independent orientations, clearance envelopes and modular routing. First target: the Mondeo AWD exhaust and Double-Y/silencer packaging. This is a recorded future workstream, not functionality delivered by Increment 5.

### Default collector location
New assemblies and Reset assembly use outlet datum X = 50.367139801453135 mm, Y = 112.9424019523824 mm, Z = -81.68530638283204 mm, taken from the user export dated 2026-12-23. Collector type and routing settings are unchanged; use Compact fabrication for difficult direct routes. Existing imports and the historical V12 trial retain their original poses.

## Phase 3 — Increment 6: freehand spline and Best Fit (superseded interaction below)
Select a runner and click **Edit spline**. Existing fitted geometry seeds three editable orange points; if no fit exists a simple endpoint-based spline is seeded. Drag the points directly in the viewport plane; use Top, Front or Side to adjust other axes. The smooth ghost tube follows immediately, with fixed head and collector endpoints and tangent directions. No fabrication solver runs while shaping a spline.

Click **Best Fit · 57 mm** to search for the closest available fixed-radius stock-elbow/straight assembly. It ranks candidates by bidirectional sampled deviation from the whole spline, rejects routes behind the head face, screens self-intersections and active envelope/joint limits, and bounds excess length. The cut list is for the selected fitted candidate, not the spline. The orange line shows the desired path after fitting. Further dragging clears the fit, not the spline. Failed searches leave the desired path editable. Other-runner clearance is reported separately; this is a bounded individual fit, not a globally optimised or certified assembly.

Spline points, fitted/unfitted state and candidate choice are saved in JSON and undo/redo. Existing saved legacy routes load unchanged. Compact assembly and Compare collectors remain available for legacy topologies; use Best Fit individually while spline runners are present, so a global search cannot silently replace the desired path or its socket. 

## Phase 3 — Increment 7: grab anywhere
- Drag directly on the surface of any visible unlocked direct or spline runner. A click selects it without editing; a drag converts a legacy direct fit into a concept spline if necessary. Existing stock segments are represented by cubic Bézier arcs before editing, preserving the visible starting shape to sub-millimetre approximation. A normal grab after Best Fit begins from the displayed fabricated route; Shift editing keeps the original desired spline.
- The grab inserts a knot into the cubic without changing its shape, then moves a local neighbourhood with 90 mm centreline falloff. Head and collector end points and tangent controls stay fixed. Orbit by dragging empty space; change Top/Front/Side view to move different axes. Fixed stubs do not move.
- Hold **Shift** to display editable knots and drag an existing one precisely. Orange points are hidden by default. Explicit loop/required-guide topologies are not automatically replaced; select **Edit spline** if you intend to convert them. A runner with no fitted tube can also be seeded with **Edit spline**.
- **Best Fit · 57 mm** is unchanged in intent: fits the desired curve using the existing bounded fabrication search. Save/load and undo/redo preserve the variable cubic path (up to 32 segments); old three-point spline and legacy JSON still work. Solver guide seeds are limited to three representative locations to keep the fabrication search bounded.

## Phase 3 — Increment 8: movable collector ends
Select a runner and click **Drag collector end**. A turquoise marker appears at its outlet; drag it or the nearby tube end directly in a view plane, or use the existing Move/Rotate mouth controls. The desired runner spline follows the end without an automatic fabrication fit. **Fix collector end** captures its world position and direction, even if the collector is subsequently moved or rotated. The head end remains fixed. Each runner's collector-end control is independent of the guide/loop lock.
On first unlocking an end, V10 is converted to editable V14-type geometry with the same mouth coordinates (the original immutable STL is no longer used); other presets retain their inlet layout. Preset switching, global comparison and socket reassignment are disabled while individually customised ends exist to avoid accidentally replacing them. Reset assembly or Undo returns to the prior layout.
**Merge overlap zone mm** defaults to 57 mm when the first end is unlocked. Both tubes must be within their terminal N mm of centreline length for mutual overlap to be exempted. Set 0 to restore ordinary clearance, or adjust up to 200 mm. Upstream interference is still screened/reported; intentional merge-zone proximity is listed separately from ordinary runner clearance. This is a design allowance, not a Boolean union, cut template or validated collector.
The outlet anchors, free/fixed modes and merge zone are retained in JSON and undo/redo. Click Best Fit once the freehand layout is satisfactory; the fabrication solver still uses 57 mm CLR and fixed endpoints for each individual fit.

### Default runner assignments (2026-12-23 15:37 export)
The original cylinder/colour order uses sockets 3, 4, 2, 5, 1 respectively (one-based). This mapping and collector pose are retained in subsequent presets. No freehand spline, lock, candidate selection or camera is copied from the user export. Existing saves and the historical V12 trial retain their own assignments.

## Phase 3 — Increment 9: linked radial angles and sweep-preserving Best Fit
- **All mouths radial inclination** sets every mouth to the same inward angle (0° parallel, 90° radial). Click Apply to all. This preserves the five centres, collector pose and runner/socket assignments; original V10 switches to editable loft geometry. Individually fixed world-space ends block group changes until unlocked. The group update retains existing freehand curves, invalidates fabrication fits and is undoable as a single operation.
- **Best Fit · 57 mm** follows the full ordered spline. It now searches tangent-derived multi-corner polygons as well as the legacy route families and can recover existing 57 mm arc chains exactly, including successive 90° bends with no straight between them. Ranking uses ordered and symmetric shape error plus absolute length deviation, not absolute length/depth. Candidate must retain at least 80% of the desired length, have ≤30 mm symmetric maximum spatial error, ≤40 mm maximum ordered deviation and ≤20 mm ordered RMS deviation. Fixed end tangents, joint limits, envelope and self-clearance still apply. No acceptable candidate means the desired spline remains visible, not a shortened substitute. Search is bounded; a failure is not proof that no stock-bend approximation exists.
- **Edit loop as spline** also works if a rigid 180°/270° topology has no valid connector fit: the orange loop becomes an editable desired spline with cubic end connections, rather than losing the loop. Cancel any running loop search first. These connectors are not fabrication parts until Best Fit succeeds.

### V15 default collector (2026-12-23)
New and reset assemblies use V15: five equally spaced mouths, 15° inward inclination, 100 mm nominal branch-axis length to the outlet plane (96.59 mm axial height), existing 46 mm mouth-centre radius. Outlet pose, runner colours/socket mapping and head stubs are unchanged. V15 is selectable independently of the historical presets. The rendered merger is still a conceptual loft, not a fabrication-ready solid; the 100 mm dimension defines the mouth axes, not the curved loft centreline. Existing JSON retains its stored collector geometry; omitted collector specs still mean historical V10.

## Phase 3 — Increment 10: measured stock and flexible tube editing
- Stock calibration from the supplied linear outer/inner chords of 106/45 mm and nominal 48.3 mm OD: circular-arc assumption gives CLR 59.781 mm and maximum stock sweep 78.317°. Two full bends turn 156.635°, three 234.952°. All individual fabricated elbows are split to at most the measured sweep; longer arcs are divided evenly to avoid tiny slivers. Existing 180°/270° topology IDs now represent two/three measured stock bends. Old JSON remains readable and fits are recalculated with the new stock.
- Freehand drags use a smooth arc-length influence region (Shift narrows the region, not an unconstrained point edit). Per-gesture stretch/shortening, sampled minimum bend radius and nonlocal self-overlap limit the accepted motion. Already imperfect curves can be edited with tolerances relative to their starting shape. This is a geometric approximation of flexible tubing, not a physics simulation or proof of buildability.
- Head-stub changes translate the first attached section and smoothly taper the movement towards the unchanged collector end. This creates an editable desired spline and invalidates the old fabrication fit; Best Fit recalculates it. Zero all stubs uses the same operation. Undo restores the previous assembly.
- The historical V12 trial has been retuned for measured stock: outlet moved 10 mm further away from the flange and candidate assignments updated. Its verified envelope is now below 250 mm rather than 240 mm.

## Phase 3 — Increment 11: articulated return loops
- Select a two-bend return or three-bend sweep and use **Bend 1/2/3 clock °** sliders (or numeric inputs). Each rotates that elbow around its own incoming pipe tangent, transporting the downstream bends with it. A zero angle retains the previous plane; positive and negative angles produce spatial sweeps. The stock CLR and sweep remain unchanged; all weld centres and adjacent tangents match.
- Slider movement shows the articulated body and weld rings immediately. Release to refit only the connectors to the fixed head and collector. If no closure is found, the articulated body remains visible and editable rather than being flattened or silently replaced. Move/Rotate loop and Find loop position retain the chosen clocking.
- Reset bend clocking restores a planar loop. JSON and Undo/Redo retain all angles; older files without angle arrays still load with zero clocking. Edit loop as spline retains the full spatial curve.

## Phase 3 — Increment 12: piece-by-piece editing
Click a fitted runner piece (without dragging), or its row in the cut list. The selected piece is highlighted and the **Selected fabrication piece** panel exposes straight length, stock-bend sweep, elbow clock angle, and allowed joint deviation/clock. Choose Apply, Add before/after or Delete piece. The head stub remains separately editable.

The first piece edit adopts the actual fitted chain in its local weld frames and preserves its geometry; the edited list is anchored at the head and subsequent parts move with upstream changes. Only a connector after the explicit list is searched to reach the fixed collector; the fitter never silently changes the explicitly edited parts. If closure or clearance fails, the explicit parts stay visible with a dashed open connection and no valid fabrication fit. Delete/rework downstream parts as needed, or switch to Edit spline. Click an automatically added connector piece to adopt it for further editing. Choose Piece-by-piece topology to start from a fitted chain or a 40 mm straight. Piece specs and actions are saved in JSON and undoable. Old assemblies still load.

## Phase 3 — Increment 13: connected piece editing
**Keep both ends connected** is enabled by default, independently for each runner. Apply or insert a piece and the selected specification stays fixed, while the other straight lengths, bend sweeps and clock angles may adjust to match both fixture positions and tangents. The solver preserves the piece sequence and measured bend radius, prefers existing joint angles, and can use the configured joint deviation if necessary. Delete rebalances the remaining pieces. If no acceptable local solution is found, the edit is rejected without altering the previous chain.

**Reconnect ends** repairs a previously open explicit runner, including one loaded from earlier JSON. Select a piece to keep it unchanged, or select the runner without a piece to let the entire chain adjust. Uncheck the option to retain the original open-chain workflow. Preferences and solved pieces survive save/load and undo. The local solve checks stock bounds, self-overlap and the enabled packaging envelope; inter-runner clearance still needs to be checked separately using the assembly report.

## Phase 3 — Increment 14: first straight is a runner component
There is no separate head-stub length editor or bulk stub-removal command. Click the first straight in the viewport or cut list and use the same piece editor to resize, replace or delete it. The **Keep both ends connected** setting applies exactly as for any other component. Automatic guide/loop routing still uses its existing initial straight as a routing seed; adopting a route for piece editing incorporates that straight into the explicit piece list, starts the chain at the actual head flange and removes the separate lead. No duplicate length is counted.

Older saved explicit piece chains are migrated on load by prepending the original nonzero inlet lead as an ordinary straight and setting the separate offset to zero, preserving every weld location and angle. Previously saved guide/loop/spline topologies retain their routing seeds and geometry until adopted for fabrication editing. Undo and JSON save/load continue to preserve the explicit geometry.

## Phase 3 — Increment 15: deliberate collector disconnection and straight clocking
- **Disconnect runner** freezes the selected runner's entire current fabrication chain (including any previously fitted automatic connector) and anchors it at the head flange. **Disconnect all** does this for each eligible runner. Locked runners are left alone. Detached runners stay visible, retain the selected collector socket, and are not automatically fitted or modified when the collector moves. Their orange end ring/dashed gap and detached status distinguish them from a fully fitted runner.
- Select any straight or elbow, set **Clock °**, and Apply. A straight's axis and length are unchanged by clocking; its downstream weld frame rotates about the straight axis, carrying every subsequent component with it. Elbow clocking continues to rotate the elbow and its downstream components. Detached stock pieces can be changed freely, without automatic closure.
- **Reconnect runner** attempts a fixed-end solution, preserving a selected piece's specifications; select the runner without a piece to allow the whole chain to adjust. **Reconnect all detached** attempts each unlocked detached runner independently. A failed attempt retains the geometry and detached state. Individual straight clock settings are retained by the closure solver, which adjusts other lengths, sweeps, elbow clocks and permitted mitres.
- Completed collector/head pose or mouth changes attempt to reclose attached, unlocked explicit runners with Keep both ends connected enabled. If local closure fails, the previous explicit pieces are retained and the normal connector search may still find a fit; otherwise the runner remains open. Detached runners do not participate in fitted clearance diagnostics. Detached geometry may overlap or violate the envelope while being positioned; validate clearance after reconnecting.
- JSON and undo/redo preserve detached state and straight clock values. Older straight specifications without a clock continue to use 0°.

## Phase 3 — Increment 16: stable numeric controls
All editable angles use integer-degree steps and bounded numeric input, including bend sweep, piece clocking and joint deviation, loop clocking, collector mouth pitch/azimuth, fixture rotations and the single-runner editor. The rotation gizmo snaps to 1°. Bend sweep is editable from 1° to 78° (the largest whole degree within the measured 78.317° stock). Straight length controls show one decimal place and step in 0.1 mm.

The fit solver and saved assembly still retain their full precision. Applying a change to one field does not round the original fitted parameters of other unchanged fields. Older saved exact values, including a full measured stock elbow, are preserved when merely displayed.

## Phase 3 — Increment 17: flexible hose shaping
Spline dragging now distributes motion over a broader arc-length neighbourhood and automatically redistributes very uneven Bézier fragments (including sub-8 mm fragments) to prevent artificial knots from locking the hose. Gross compression, extension and self-overlap limits remain; the desired shape can temporarily bend tighter than actual stock, with fabrication validity decided by Best Fit rather than the drag tool.

**Shorten hose** contracts excessive excursions towards the end-to-end span, retaining the two socket positions and tangent directions. Enter a target total length in mm, or leave it blank to shorten by roughly 10%. The nearest achievable shorter shape is retained within the flexible-hose safeguards. **Twist hose** rotates the body around either the head outlet axis or the line between endpoints, with compensation towards the fixed collector. Positive/negative whole-degree twists can be repeated. The full requested twist may be limited to avoid gross shape collapse. Both actions create undoable desired splines, clear the previous fabrication fit, and leave the stock-fitting rules unchanged.

## Phase 3 — Increment 18: routing-aware reconnect and manufacturing optimisation
**Reconnect · tweak route** is a worker-based repair for an open fabrication chain. It permits every piece to adjust (unlike the selected-piece-preserving Reconnect runner command), keeps both flange/socket poses fixed, incorporates the head-side and configured packaging envelope directly in the closure residual, and checks clearance to the other existing runner shapes. It must not materially worsen existing sampled clearance; pre-existing interference can remain and is reported. A failed repair leaves the original chain intact. Reconnection can require substantial local movement when the original route crosses the head clearance plane.

**Optimise paths** is a separate, undoable manufacturing cleanup of currently fitted, unlocked runners. It tries merging adjacent compatible pieces, dropping tiny sections, using full stock elbows and squaring joints. Candidate paths must remain within 10 mm maximum / 4 mm RMS ordered centreline deviation and 3% length of the original fitted path, respect stock and fixture constraints, and not materially worsen sampled clearance (0.5 mm sampling tolerance). Fewer pieces and welds are prioritised, followed by fewer estimated cuts, bends, tiny cuts and joint deviation. The cut estimate is a comparison proxy, not a toolpath or exact cut count. No global rerouting or shortest-path search is performed. Unfitted/locked runners are skipped; unchanged runners retain their original topology. Both searches run off the main UI thread and retain the original assembly on failure/cancellation.

### Head-flange joint allowance
Select the first component and set **Joint °** (0–10°, or the current lower joint limit) and **Joint clock °** to tilt its centreline in any direction. The tube face takes the full cut angle so it remains flush with the fixed flange. Later joints remain symmetric. Keep both ends connected attempts local closure while preserving the edited piece; detached runners can be freely articulated. Existing saved assemblies remain compatible. Flange clearance is a sampled approximation, not a verified solid weld fit.
