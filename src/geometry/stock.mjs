// Measured stock elbow: linear chords across the outer and inner edges,
// assuming concentric circular arcs, square end faces, and nominal 48.3 mm OD.
export const OD=48.3, OUTER_CHORD=106, INNER_CHORD=45;
const halfSine=(OUTER_CHORD-INNER_CHORD)/(2*OD);
export const CLR=(OUTER_CHORD+INNER_CHORD)/(4*halfSine);
export const STOCK_SWEEP=2*Math.asin(halfSine)*180/Math.PI;
