// Freehand desired centreline, independent of fabrication geometry.
import {source,socket,add,sub,dist,sampleChain,stubChain,CLR,OD} from './manifold.mjs';
import {hasLoop,loopTemplate,topologyOf} from './topology.mjs';
const mul=(v,s)=>v.map(x=>x*s),norm=v=>Math.hypot(...v),unit=v=>{const n=norm(v);return n>1e-9?mul(v,1/n):[0,0,0];};
export const MAX_SPLINE_SEGMENTS=32;
export function splineControls(i,state){
 const r=state.runners[i],a=source(i,state),b=socket(r.socket,state.pose);
 if(r.splineSegments?.length){
  const c=structuredClone(r.splineSegments),first=c[0],last=c.at(-1);
  const l0=dist(first[0],first[1]),l1=dist(last[2],last[3]);
  first[0]=a.position;first[1]=add(a.position,a.direction,l0);
  last[3]=b.position;last[2]=add(b.position,b.direction,-l1);return c;
 }

 const pts=[a.position,...r.guides,b.position];
 const tangents=pts.map((p,j)=>j===0?mul(a.direction,Math.min(CLR,dist(p,pts[1]))):j===pts.length-1?mul(b.direction,Math.min(CLR,dist(p,pts[j-1]))):mul(unit(sub(pts[j+1],pts[j-1])),Math.min(dist(p,pts[j-1]),dist(p,pts[j+1]))));
 return pts.slice(0,-1).map((p,j)=>[p,add(p,tangents[j],1/3),add(pts[j+1],tangents[j+1],-1/3),pts[j+1]]);
}
// A cubic Bézier approximation of each existing stock segment; straight
// sections are exact and quarter-circle arcs have sub-0.02 mm radial error.
function partControls(p){const h=p.type==='elbow'?4*p.radius/3*Math.tan(p.sweep*Math.PI/720):p.length/3;return [[...p.start],add(p.start,p.startTangent,h),add(p.end,p.endTangent,-h),[...p.end]];}
export function seedSplineSegments(i,state,chain){
 const r=state.runners[i];
 // Converting an unfitted rigid loop must preserve the loop ghost, not seed
 // a direct curve. Cubic end connections are desired geometry only.
 if(!chain?.length&&hasLoop(r)&&r.loop){
  const body=loopTemplate(r.loop,topologyOf(r)),a=source(i,state),b=socket(r.socket,state.pose),first=body[0],last=body.at(-1);
  const connect=(p,u,q,v)=>{const h=Math.min(CLR,dist(p,q)/3);return [[...p],add(p,u,h),add(q,v,-h),[...q]];};
  const out=body.map(partControls);
  if(dist(a.position,first.start)>1e-6)out.unshift(connect(a.position,a.direction,first.start,first.startTangent));
  if(dist(last.end,b.position)>1e-6)out.push(connect(last.end,last.endTangent,b.position,b.direction));
  return out;
 }
 if(!chain?.length||chain.length>MAX_SPLINE_SEGMENTS){const copy=structuredClone(state);delete copy.runners[i].splineSegments;copy.runners[i].guides=seedSpline(i,state,chain);return splineControls(i,copy);}
 return chain.map(partControls);
}
const lerp=(a,b,t)=>add(a,sub(b,a),t);
export function splitSplineSegment(c,t){
 const [a,b,d,e]=c,p=lerp(a,b,t),q=lerp(b,d,t),r=lerp(d,e,t),u=lerp(p,q,t),v=lerp(q,r,t),w=lerp(u,v,t);
 return [[a,p,u,w],[w,v,r,e]];
}
export function nearestSplinePoint(controls,point){
 let best={distance:Infinity,segment:0,t:0,point:controls[0][0]};
 for(let k=0;k<controls.length;k++){
  let a=controls[k][0];
  for(let j=1;j<=32;j++){
   const b=splinePoint([controls[k]],j/32),v=sub(b,a),w=sub(point,a),d=v.reduce((s,x)=>s+x*x,0),f=d>1e-12?Math.max(0,Math.min(1,w.reduce((s,x,n)=>s+x*v[n],0)/d)):0;
   const t=(j-1+f)/32,p=splinePoint([controls[k]],t),gap=dist(point,p);
   if(gap<best.distance)best={distance:gap,segment:k,t,point:p};a=b;
  }
 }
 return best;
}
// Add a knot exactly on the existing curve; do not alter the curve until dragged.
export function grabSpline(controls,hit){
 const c=structuredClone(controls),k=hit.segment,t=hit.t;
 if(t<=.04&&k>0)return {controls:c,knot:k};
 if(t>=.96&&k<c.length-1)return {controls:c,knot:k+1};
 if(c.length>=MAX_SPLINE_SEGMENTS){
  const knots=c.slice(0,-1).map((p,j)=>({knot:j+1,d:dist(p[3],hit.point)})).sort((a,b)=>a.d-b.d);
  return {controls:c,knot:knots[0].knot};
 }
 // The two endpoints are fixed; move an adjacent interior point instead.
 const f=Math.max(.08,Math.min(.92,t));c.splice(k,1,...splitSplineSegment(c[k],f));return {controls:c,knot:k+1};
}
export function moveSplineKnot(controls,knot,delta){
 if(knot<1||knot>=controls.length)throw Error('Fixed spline endpoint');
 const c=structuredClone(controls);
 for(const j of [2,3])c[knot-1][j]=add(c[knot-1][j],delta);
 for(const j of [0,1])c[knot][j]=add(c[knot][j],delta);
 return c;
}
// Pull a neighbourhood along the tube, with smooth arc-length falloff.
// Shift precision uses moveSplineKnot instead. Fixed end knots and their
// tangent controls are never translated.
export function pullSpline(controls,knot,delta,radius=90){
 if(knot<1||knot>=controls.length)throw Error('Fixed spline endpoint');
 const s=[0];for(const c of controls)s.push(s.at(-1)+polylineLength(Array.from({length:13},(_,j)=>splinePoint([c],j/12))));
 let result=structuredClone(controls);
 for(let k=1;k<controls.length;k++){const x=Math.min(1,Math.abs(s[k]-s[knot])/radius),w=(1-x)**2*(1+2*x);if(w>0)result=moveSplineKnot(result,k,mul(delta,w));}
 return result;
}
export function splineGuideSummary(controls){
 const points=Array.from({length:Math.max(96,controls.length*16)+1},(_,j)=>splinePoint(controls,j/Math.max(96,controls.length*16)));
 return [.25,.5,.75].map(f=>along(points,f));
}
export function splinePoint(controls,t){
 const k=Math.max(0,Math.min(controls.length-1,Math.floor(t*controls.length))),u=Math.max(0,Math.min(1,t*controls.length-k)),q=1-u,[a,b,c,d]=controls[k];
 return a.map((v,j)=>v*q*q*q+3*b[j]*q*q*u+3*c[j]*q*u*u+d[j]*u*u*u);
}
export function splineSamples(i,state,count=96){const c=splineControls(i,state);count=Math.max(count,c.length*12);return Array.from({length:count+1},(_,j)=>splinePoint(c,j/count));}
export function polylineLength(points){return points.slice(1).reduce((s,p,j)=>s+dist(p,points[j]),0);}
function along(points,f){const target=polylineLength(points)*f;let s=0;for(let j=1;j<points.length;j++){const d=dist(points[j],points[j-1]);if(d>1e-9&&s+d>=target)return add(points[j-1],sub(points[j],points[j-1]),(target-s)/d);s+=d;}return [...points.at(-1)];}
export function seedSpline(i,state,chain){const a=source(i,state),b=socket(state.runners[i].socket,state.pose);if(chain?.length){const pts=sampleChain(chain,4);return [.25,.5,.75].map(f=>along(pts,f));}const span=dist(a.position,b.position),lead=Math.min(CLR,span/3),p=add(a.position,a.direction,lead),q=add(b.position,b.direction,-lead);return [p,mul(add(p,q),.5),q];}
function distanceToPolyline(p,line){let best=Infinity;for(let j=1;j<line.length;j++){const a=line[j-1],v=sub(line[j],a),w=sub(p,a),d=v.reduce((s,x)=>s+x*x,0),t=d>1e-12?Math.max(0,Math.min(1,w.reduce((s,x,k)=>s+x*v[k],0)/d)):0;best=Math.min(best,dist(p,add(a,v,t)));}return best;}
export function splineError(desired,actual){const a=desired.map(p=>distanceToPolyline(p,actual)),b=actual.map(p=>distanceToPolyline(p,desired));return {rms:Math.sqrt((a.reduce((s,x)=>s+x*x,0)/a.length+b.reduce((s,x)=>s+x*x,0)/b.length)/2),max:Math.max(...a,...b)};}
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
function resample(points,count){
 const lengths=points.slice(1).map((p,j)=>dist(p,points[j])),total=lengths.reduce((s,x)=>s+x,0);
 let k=0,base=0;return Array.from({length:count+1},(_,j)=>{
  const target=total*j/count;
  while(k<lengths.length-1&&base+lengths[k]<target){base+=lengths[k];k++;}
  return lengths[k]>1e-9?add(points[k],sub(points[k+1],points[k]),Math.max(0,Math.min(1,(target-base)/lengths[k]))):[...points[k]];
 });
}
// Arc-length ordered comparison: two paths can occupy the same space but travel
// in a different order. Never accept a shortcut simply because its endpoints match.
export function orderedSplineError(desired,actual){
 const n=Math.min(128,Math.max(32,Math.ceil(polylineLength(desired)/10))),a=resample(desired,n),b=resample(actual,n);
 const d=a.map((p,j)=>dist(p,b[j]));
 return {rms:Math.sqrt(d.reduce((s,x)=>s+x*x,0)/d.length),max:Math.max(...d)};
}
// Intersect successive local tangent lines (closest midpoint for skew lines).
// Circumscribed corners retain long arc sweeps, unlike points placed ON the arc.
function tangentCorner(p,u,q,v,edge){
 const d=sub(q,p),c=dot(u,v),den=1-c*c;
 if(den<1e-6)return c>0?add(p,d,.5):null;
 const a=(dot(d,u)-c*dot(d,v))/den,b=(c*dot(d,u)-dot(d,v))/den;
 if(a<-.5||b>.5||a>norm(d)*3||-b>norm(d)*3)return null;
 const x=add(p,u,a),y=add(q,v,b);
 return edge===0?x:edge===1?y:add(x,sub(y,x),.5);
}
export function splinePolygons(i,state,dense=splineSamples(i,state,192)){
 const length=polylineLength(dense),a=source(i,state),b=socket(state.runners[i].socket,state.pose),out=[];
 const base=Math.max(3,Math.min(24,Math.round(length/55)));
 const counts=[...new Set([3,4,5,6,8,10,12,base-2,base-1,base,base+1,base+2,base+4].filter(n=>n>=3&&n<=28))];
 for(const n of counts){
  const pts=resample(dense,n),t=pts.map((p,j)=>j===0?a.direction:j===n?b.direction:unit(sub(along(dense,Math.min(1,j/n+.002)),along(dense,Math.max(0,j/n-.002)))));
  const corners=pts.slice(0,-1).map((p,j)=>tangentCorner(p,t[j],pts[j+1],t[j+1],j===0?0:j===n-1?1:-1));
  if(corners.every(Boolean))out.push([a.position,...corners,b.position]);
  // Ordered interior samples with varied spacing and exact fixed endpoint leads.
  // This covers longer straights and compound sweeps where tangent intersection fails.
  for(const scale of [.5,1,1.5]){
   const lead=Math.min(115,length/n*scale);
   out.push([a.position,add(a.position,a.direction,lead),...pts.slice(1,-1),add(b.position,b.direction,-lead),b.position]);
  }
 }
 return out;
}
export function splineFitPolicy(i,state){
 const dense=splineSamples(i,state,192),length=polylineLength(dense),desired=resample(dense,Math.min(128,Math.max(32,Math.ceil(length/10))));
 // A stock bend cannot follow arbitrary freehand curvature. A rejected fit
 // leaves the desired spline visible, rather than replacing it with a shortcut.
 const extra=[[along(dense,.5)],[along(dense,.33),along(dense,.67)],[along(dense,.25),along(dense,.5),along(dense,.75)]];
 return {extra,polygons:splinePolygons(i,state,dense),accept:chain=>{
  const l=chain.reduce((s,p)=>s+p.length,0);
  return l>=length*.8&&l<=Math.min(Math.max(length*1.45,length+CLR),length*1.25+10);
 },score:chain=>{
  const samples=sampleChain(chain,5),ordered=orderedSplineError(desired,samples);
  if(ordered.max>40||ordered.rms>20)return null;
  const error=splineError(desired,samples),l=chain.reduce((s,p)=>s+p.length,0);
  if(error.max>30)return null;
  return {score:ordered.rms+error.rms+error.max*.2+Math.abs(l-length)*.03,splineError:error,orderedError:ordered};
 }};
}

// Flexible tube deformation. Work in arc-length space and distribute movement
// over a broad neighbourhood; retain the two end positions and tangent handles.
// Guard local shortening/stretch, sampled bend radius and nonlocal overlap.
// Already imperfect imported curves may be edited, but not made worse locally.
function dragMetrics(controls){
 const sampled=controls.map(c=>Array.from({length:13},(_,j)=>splinePoint([c],j/12)));
 const segLengths=sampled.map(polylineLength),dense=sampled.flat(),length=segLengths.reduce((s,x)=>s+x,0);
 const points=resample(dense,Math.max(12,Math.min(100,Math.ceil(length/10))));
 const radiusOf=(q,p,r)=>{
  const a=sub(p,q),b=sub(r,p),c=sub(r,q);
  const cross=[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],den=2*norm(cross);
  return den>1e-8?norm(a)*norm(b)*norm(c)/den:Infinity;
 };
 const radii=points.slice(1,-1).map((p,j)=>radiusOf(points[j],p,points[j+2]));
 const localRadii=sampled.map(seg=>Math.min(...seg.slice(1,-1).map((p,j)=>radiusOf(seg[j],p,seg[j+2]))));
 const step=length/(points.length-1);let gap=Infinity;
 for(let i=0;i<points.length;i++)for(let j=i+1;j<points.length;j++)if((j-i)*step>OD*1.5)gap=Math.min(gap,dist(points[i],points[j]));
 return {length,segLengths,radius:Math.min(...radii),localRadii,gap};
}
// Rebuild a smooth hose from equally spaced centreline samples. Small
// Bézier fragments created during dragging must not act as rigid links.
function hoseSamples(controls){
 return controls.flatMap((c,i)=>Array.from({length:25},(_,j)=>splinePoint([c],j/24)).slice(i?1:0));
}
function hoseFromPoints(pts,firstDir,lastDir){
 const tangents=pts.map((p,j)=>j===0?firstDir:j===pts.length-1?lastDir:unit(sub(pts[j+1],pts[j-1])));
 return pts.slice(0,-1).map((p,j)=>{
  const q=pts[j+1],h=dist(p,q)/3;
  return [[...p],add(p,tangents[j],h),add(q,tangents[j+1],-h),[...q]];
 });
}
const endDirections=c=>[unit(sub(c[0][1],c[0][0])),unit(sub(c.at(-1)[3],c.at(-1)[2]))];
export function regulariseHose(controls){
 const dense=hoseSamples(controls),length=polylineLength(dense),count=Math.max(4,Math.min(MAX_SPLINE_SEGMENTS,Math.round(length/35)));
 return hoseFromPoints(resample(dense,count),...endDirections(controls));
}
export function hoseShapeWarning(c){const m=dragMetrics(c);return m.radius<OD/2||m.gap<OD?'Desired shape has a tight bend or overlap; Best Fit must validate stock geometry.':'';}
function hoseSafe(c,base){
 const m=dragMetrics(c);
 // A rubber hose can bend more tightly than the stock elbow radius.
 // Guard gross collapse and nonlocal overlap, not each
 // artificial Bézier segment's radius or length. Desired curves may still
 // be temporarily tighter than the physical tube; Best Fit is authoritative.
 return m.radius>=Math.min(OD*.35,base.radius*.85)-.5&&m.gap>=Math.min(OD*.8,base.gap)-.5;
}
export function prepareTubeDrag(controls,knot,{precise=false}={}){
 if(knot<1||knot>=controls.length)throw Error('Fixed spline endpoint');
 let original=structuredClone(controls),baseline=dragMetrics(original),s=[0];
 for(const l of baseline.segLengths)s.push(s.at(-1)+l);
 // Preserve the grab location but distribute very uneven tiny fragments
 // across a new, arc-length spaced chain before applying a deformation.
 if(Math.min(...baseline.segLengths)<8&&Math.max(...baseline.segLengths)>40){
  const f=s[knot]/s.at(-1);original=regulariseHose(original);baseline=dragMetrics(original);s=[0];
  for(const l of baseline.segLengths)s.push(s.at(-1)+l);
  knot=Math.max(1,Math.min(original.length-1,Math.round(f*original.length)));
 }
 return {original,baseline,s,knot,precise};
}
export function bendTubeDrag(prepared,delta){
 const {original,baseline,s,knot,precise}=prepared,anchor=s[knot];
 const width=CLR*(precise?2.5:5),smooth=x=>{x=Math.max(0,Math.min(1,x));return x*x*(3-2*x);};
 function deform(factor){
  return original.map((seg,i)=>seg.map((p,j)=>{
   if(i===0&&j<2||i===original.length-1&&j>1)return [...p];
   const pos=s[i]+(s[i+1]-s[i])*j/3,d=Math.abs(pos-anchor);
   const fade=smooth(pos/Math.max(1,Math.min(anchor,width/2)))*smooth((s.at(-1)-pos)/Math.max(1,Math.min(s.at(-1)-anchor,width/2)));
   const w=smooth(1-d/width)*fade;
   return add(p,delta,w*factor);
  }));
 }
 function acceptable(c){
  const m=dragMetrics(c);
  if(m.length<baseline.length*.78||m.length>baseline.length*1.25)return false;
  // Straight sections resist concertina compression; curved hose can
  // redistribute considerably more slack as the user bends it.
  const straight=baseline.radius>CLR*10;
  if(m.segLengths.some((l,i)=>baseline.segLengths[i]>15&&(l<baseline.segLengths[i]*(straight?.7:.35)||l>baseline.segLengths[i]*1.8)))return false;
  return hoseSafe(c,baseline);
 }
 let candidate=deform(1);if(acceptable(candidate))return {controls:candidate,fraction:1};
 let lo=0,hi=1,best=original;
 for(let j=0;j<12;j++){const mid=(lo+hi)/2,c=deform(mid);if(acceptable(c)){lo=mid;best=c;}else hi=mid;}
 return {controls:best,fraction:lo};
}
// Rotate the hose body around the head outlet or the line between its
// sockets, tapering near the collector. End positions and tangent axes stay fixed.
export function twistHose(controls,degrees,axisMode='head'){
 const dense=hoseSamples(controls),base=dragMetrics(controls),count=Math.max(4,Math.min(MAX_SPLINE_SEGMENTS,Math.round(base.length/35))),pts=resample(dense,count);
 const a=pts[0],b=pts.at(-1),dirs=endDirections(controls),axis=axisMode==='span'?unit(sub(b,a)):dirs[0];
 const angle=Math.max(-180,Math.min(180,degrees))*Math.PI/180;
 const cross=(u,v)=>[u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]];
 const rotate=(p,t)=>{const v=sub(p,a);return add(a,add(add(mul(v,Math.cos(t)),cross(axis,v),Math.sin(t)),axis,dot(axis,v)*(1-Math.cos(t))));};
 function candidate(f,mode){
  const t=angle*f,correction=sub(b,rotate(b,t));
  return hoseFromPoints(pts.map((p,j)=>{
   if(j===0||j===count)return p;
   const u=j/count;
   if(mode===0){const ease=u*u*(3-2*u);return add(rotate(p,t),correction,ease);}
   const x=Math.min(1,(1-u)/.5),fade=x*x*(3-2*x);
   return rotate(p,t*fade);
  }),...dirs);
 }
 if(!Number.isFinite(angle)||Math.abs(angle)<1e-8||norm(axis)<.5)return {controls,fraction:0};
 // Try a full twist first, then smaller steps. A deliberate hose edit
 // may redistribute slack but may not collapse the tube through itself.
 for(const f of [1,.875,.75,.625,.5,.375,.25,.125,.0625]){
  for(const mode of [0,1]){const c=candidate(f,mode);const length=dragMetrics(c).length;if(hoseSafe(c,base)&&length>=base.length*.78&&length<base.length*1.3)return {controls:c,fraction:f};}
 }
 return {controls,fraction:0};
}
// Shorten by contracting the hose's excess excursion towards the socket
// chord, preserving the shape's order and both fixture tangent axes.
export function shortenHose(controls,targetLength){
 const base=dragMetrics(controls),pts=resample(hoseSamples(controls),Math.max(4,Math.min(MAX_SPLINE_SEGMENTS,Math.round(base.length/35)))),a=pts[0],b=pts.at(-1),dirs=endDirections(controls),count=pts.length-1;
 if(!Number.isFinite(targetLength)||targetLength>=base.length-1)return {controls,length:base.length};
 const target=Math.max(dist(a,b),targetLength);
 let best=controls,length=base.length;
 // Scan continuously rather than assuming the shape/collision constraints
 // are monotone. Keep the closest feasible shorter result to the request.
 for(let k=1;k<=100;k++){
  const f=k/100,c=hoseFromPoints(pts.map((p,j)=>lerp(p,lerp(a,b,j/count),f)),...dirs),m=dragMetrics(c);
  if(m.length>=length||!hoseSafe(c,base))continue;
  if(m.length<target&&Math.abs(m.length-target)>Math.abs(length-target))continue;
  best=c;length=m.length;
  if(length<=target)break;
 }
 return {controls:best,length};
}

// A stub change translates the attached section rather than changing only
// the first Bézier endpoint. Displacement fades towards the unchanged outlet.
export function shiftSplineStart(controls,delta){
 const lengths=controls.map(c=>polylineLength(Array.from({length:13},(_,j)=>splinePoint([c],j/12)))),s=[0];
 for(const l of lengths)s.push(s.at(-1)+l);
 const full=Math.min(lengths[0],s.at(-1)*.35),end=Math.min(s.at(-1),full+CLR*2.5);
 return controls.map((c,i)=>c.map((p,j)=>{
  if(i===0&&j<2)return add(p,delta);
  if(i===controls.length-1&&j>1)return [...p];
  const at=s[i]+lengths[i]*j/3,x=Math.max(0,Math.min(1,(at-full)/Math.max(1e-8,end-full))),w=1-x*x*(3-2*x);
  return add(p,delta,w);
 }));
}
