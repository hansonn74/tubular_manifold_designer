// UI-only quantisation. Never round the solver's stored geometry merely
// because it is displayed in a machining control.
export function angleInput(value,min=-180,max=180,fallback=0){
 const v=Number.isFinite(value)?value:fallback;
 return Math.max(Math.ceil(min),Math.min(Math.floor(max),Math.round(v)));
}
export function lengthInput(value,min=.1,max=2000,fallback=40){
 const v=Number.isFinite(value)?value:fallback;
 return Math.max(min,Math.min(max,Math.round(v*10)/10));
}
// Keep an untouched, more precise fitted value when applying a different
// field. Newly entered values are quantised by the supplied UI normaliser.
export function editedNumber(value,original,normalise){
 if(Number.isFinite(original)&&(!Number.isFinite(value)||value===normalise(original)))return original;
 return normalise(value);
}
// Collector presets may store azimuths such as 468°, equivalent to 108°.
export function azimuthInput(value){
 const v=Number.isFinite(value)?value:0;
 return angleInput(Math.abs(v)>360?v%360:v,-360,360);
}
