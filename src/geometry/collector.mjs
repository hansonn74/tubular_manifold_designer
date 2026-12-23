// Collector packaging prototypes. Coordinate system: outlet at local Z=0,
// flow towards -Z. Mouth angles refer to incoming flow, not outward normals.
// These envelopes are not fabricated collector solids or validated flow paths.
export const COLLECTOR_TYPES=['v10','v11','v12','v13','v14','v15'];
const rad=x=>x*Math.PI/180,deg=x=>x*180/Math.PI;
const add=(a,b)=>a.map((v,i)=>v+b[i]),sub=(a,b)=>a.map((v,i)=>v-b[i]),mul=(a,k)=>a.map(v=>v*k),dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],unit=a=>mul(a,1/Math.hypot(...a));
export const T3_DIMS={width:112,height:76,thickness:12,aperture:[60,43],transition:18};
export function rotateLocal(v,r){let [x,y,z]=v;const [a,b,c]=r.map(rad);[y,z]=[y*Math.cos(a)-z*Math.sin(a),y*Math.sin(a)+z*Math.cos(a)];[x,z]=[x*Math.cos(b)+z*Math.sin(b),-x*Math.sin(b)+z*Math.cos(b)];[x,y]=[x*Math.cos(c)-y*Math.sin(c),x*Math.sin(c)+y*Math.cos(c)];return [x,y,z];}
const port=(position,tilt,azimuth)=>({position,tilt,azimuth:azimuth||0});
const radial=(height,tilt)=>Array.from({length:5},(_,i)=>{const a=i*72;return port([46*Math.cos(rad(a)),46*Math.sin(rad(a)),height],tilt,a+180);});
const inward=(x,y,z,tilt)=>port([x,y,z],tilt,deg(Math.atan2(-y,-x)));
export function collectorPreset(type='v10'){
 if(!COLLECTOR_TYPES.includes(type))throw Error('Unknown collector');
 const ports=type==='v10'?radial(42,45):type==='v11'?radial(29,18):type==='v15'?radial(100*Math.cos(rad(15)),15):type==='v14'?[port([-55,-24,30],0),port([0,-24,30],0),port([55,-24,30],0),port([27.5,24,30],0),port([-27.5,24,30],0)]:type==='v12'?[inward(-55,-24,32,15),inward(0,-24,28,8),inward(55,-24,32,15),inward(27.5,24,36,12),inward(-27.5,24,36,12)]:[inward(-110,0,38,28),inward(-55,0,32,15),port([0,0,28],0,0),inward(55,0,32,15),inward(110,0,38,28)];
 return {type,ports,t3:{offset:[0,0,0],rotation:[0,0,0],transition:type==='v10'?18:0}};
}
export function specFor(pose){return pose?.collector??collectorPreset();}
export function inverseRotateLocal(v,r){return rotateLocal(rotateLocal(rotateLocal(v,[0,0,-r[2]]),[0,-r[1],0]),[-r[0],0,0]);}
export function worldToCollector(v,pose){return inverseRotateLocal(sub(v,pose.position),pose.rotation);}
export function endMode(i,pose){return specFor(pose).ports[i].endMode??'attached';}
export function localMouth(i,pose){const p=specFor(pose).ports[i];if(p.endMode==='fixed'&&p.anchor)return {position:worldToCollector(p.anchor.position,pose),direction:inverseRotateLocal(p.anchor.direction,pose.rotation)};const a=rad(p.azimuth),t=rad(p.tilt);return {position:[...p.position],direction:[Math.sin(t)*Math.cos(a),Math.sin(t)*Math.sin(a),-Math.cos(t)]};}
export function mouthWorld(i,pose){const raw=specFor(pose).ports[i];if(raw.endMode==='fixed'&&raw.anchor)return {position:[...raw.anchor.position],direction:[...raw.anchor.direction]};const p=localMouth(i,pose);return {position:add(pose.position,rotateLocal(p.position,pose.rotation)),direction:rotateLocal(p.direction,pose.rotation)};}
export function effectivePort(i,pose){const p=localMouth(i,pose);return {position:p.position,tilt:deg(Math.acos(Math.max(-1,Math.min(1,-p.direction[2])))),azimuth:deg(Math.atan2(p.direction[1],p.direction[0]))};}
// Explicit free end: unlocking retains the current world pose; fixing captures
// both position and tangent in world space, independent of later collector moves.
export function setEndMode(pose,i,mode){
 if(!['drag','fixed'].includes(mode))throw Error('Invalid end mode');
 const world=mouthWorld(i,pose),local=effectivePort(i,pose),spec=structuredClone(specFor(pose));
 if(spec.type==='v10')spec.type='v14'; // preserve mouths, switch off immutable STL
 const p=spec.ports[i];Object.assign(p,local,{endMode:mode});delete p.anchor;
 if(mode==='fixed')p.anchor=world;
 return {...pose,collector:spec};
}
export function moveEndWorld(pose,i,position){
 if(endMode(i,pose)!=='drag')throw Error('Collector end is fixed');
 const spec=structuredClone(specFor(pose));spec.ports[i].position=worldToCollector(position,pose);return {...pose,collector:spec};
}
export function mouthRing(i,pose,segments=48,od=48.3){const p=localMouth(i,pose),n=p.direction,u=unit(cross(n,Math.abs(n[0])<.9?[1,0,0]:[0,1,0])),v=cross(n,u);return Array.from({length:segments},(_,j)=>{const a=j*2*Math.PI/segments;return add(p.position,add(mul(u,od/2*Math.cos(a)),mul(v,od/2*Math.sin(a))));});}
export function mouthClearance(pose,od=48.3){let min=Infinity;const p=Array.from({length:5},(_,i)=>localMouth(i,pose));for(let i=0;i<5;i++)for(let j=i+1;j<5;j++)min=Math.min(min,Math.hypot(...sub(p[i].position,p[j].position))-od);return min;}
export function mouthSpan(pose){const p=Array.from({length:5},(_,i)=>localMouth(i,pose).position);return [0,1,2].map(k=>Math.max(...p.map(x=>x[k]))-Math.min(...p.map(x=>x[k])));}
// Equal inward inclination about the collector axis; preserve each mouth centre
// and socket assignment. Fixed world-space ends cannot be changed as a group.
export function radialInclination(spec,tilt){
 if(!Number.isFinite(tilt)||tilt<0||tilt>90)throw Error('Invalid radial inclination');
 if(spec.ports.some(p=>p.endMode==='fixed'))throw Error('Unlock fixed mouths before changing all angles');
 if(spec.type==='v10')spec.type='v14'; // immutable STL replaced by editable loft
 for(const p of spec.ports){
  const [x,y]=p.position;p.tilt=tilt;
  if(Math.hypot(x,y)>1e-8)p.azimuth=deg(Math.atan2(-y,-x));
 }
 return spec;
}
export function commonRadialInclination(spec){
 const tilt=spec.ports[0].tilt;
 return tilt<=90&&spec.ports.every(p=>Math.abs(p.tilt-tilt)<1e-6)?tilt:null;
}
export function resizeMouths(spec,axis,value){if(spec.type==='v10'||spec.ports.some(p=>p.endMode==='fixed'))throw Error('Fixed mouths cannot be resized');if(!Number.isFinite(value)||value<0||value>500)throw Error('Invalid span');const p=spec.ports.map(x=>x.position[axis]),lo=Math.min(...p),hi=Math.max(...p),mid=(lo+hi)/2;if(axis===2){const shift=value-hi;for(const q of spec.ports)q.position[2]+=shift;}else if(hi-lo>1e-8){for(const q of spec.ports)q.position[axis]=mid+(q.position[axis]-mid)*value/(hi-lo);}else if(value){for(let i=0;i<5;i++)spec.ports[i].position[axis]=mid+(i-2)*value/4;}return spec;}
export function t3Frame(pose){const t=specFor(pose).t3;return {position:add(t.offset,[0,0,-t.transition]),rotation:t.rotation};}
function rectPoints(w,h,z=0){return [-1,1].flatMap(x=>[-1,1].map(y=>[x*w/2,y*h/2,z]));}
export function t3Points(pose,aperture=false){const f=t3Frame(pose),d=T3_DIMS;return (aperture?rectPoints(d.aperture[0]+6,d.aperture[1]+6):[...rectPoints(d.width,d.height),...rectPoints(d.width,d.height,-d.thickness)]).map(p=>add(f.position,rotateLocal(p,f.rotation)));}
// Visual lofts of five open mouths into one assumed round outlet.
// Overlapping surfaces illustrate the merger; not a watertight union or flow model.
export const MERGE_OUTLET_RADIUS=38.1532575;
export function mergeRings(i,pose,steps=12,segments=32){
 const p=localMouth(i,pose),n=p.direction,axis=Math.abs(n[0])<.9?[1,0,0]:[0,1,0],end=[0,0,0];
 const lead=Math.max(5,Math.min(25,Math.abs(p.position[2])*.55)),a=add(p.position,mul(n,lead)),b=[0,0,Math.max(3,lead*.65)];
 return Array.from({length:steps+1},(_,k)=>{
  const t=k/steps,q=1-t,centre=add(add(mul(p.position,q*q*q),mul(a,3*q*q*t)),add(mul(b,3*q*t*t),mul(end,t*t*t)));
  const mix=add(mul(n,q),[0,0,-t]),normal=Math.hypot(...mix)>1e-8?unit(mix):n,u=unit(cross(normal,Math.abs(normal[0])<.9?[1,0,0]:[0,1,0])),v=cross(normal,u),f=t*t*(3-2*t),radius=24.15+(MERGE_OUTLET_RADIUS-24.15)*f;
  return Array.from({length:segments},(_,j)=>{const angle=j*2*Math.PI/segments;return add(centre,add(mul(u,radius*Math.cos(angle)),mul(v,radius*Math.sin(angle))));});
 });
}
export function bodyPoints(pose){if(specFor(pose).type==='v10'){return [-57.06376,63.11198].flatMap(x=>[-61.65858,61.65858].flatMap(y=>[0,59.11198].map(z=>[x,y,z])));}return Array.from({length:5},(_,i)=>mergeRings(i,pose)).flat(2);}
export function fixturePoints(pose){return bodyPoints(pose).map(p=>add(pose.position,rotateLocal(p,pose.rotation)));}
export function collectorDepth(state){const h=state.headPose,n=rotateLocal([0,1,0],h.rotation);return Math.max(...fixturePoints(state.pose).map(p=>dot(sub(p,h.position),n)));}
export function fixtureWithinEnvelope(state,settings){const h=state.headPose,axes=[[1,0,0],[0,1,0],[0,0,1]].map(v=>rotateLocal(v,h.rotation));return fixturePoints(state.pose).every(p=>{const [x,y,z]=axes.map(a=>dot(sub(p,h.position),a));return y>=-1e-6&&(!settings.maxDepth||y<=settings.maxDepth)&&(!settings.maxWidth||Math.abs(x)<=settings.maxWidth/2)&&(!settings.maxHeight||Math.abs(z)<=settings.maxHeight/2);});}
// Default: preserve collector outlet datum, independent of the provisional T3.
// Legacy callers can explicitly request preservation of the T3 mounting plane.
export function withCollectorPreset(pose,type,{preserveT3=false}={}){const old=t3Frame(pose),spec=collectorPreset(type);spec.t3.rotation=[...old.rotation];const next={...pose,collector:spec};if(preserveT3){const now=t3Frame(next);next.position=add(pose.position,rotateLocal(sub(old.position,now.position),pose.rotation));}return next;}
