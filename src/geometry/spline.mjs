// Freehand desired centreline, independent of fabrication geometry.
import {source,socket,add,sub,dist,sampleChain,stubChain,CLR} from './manifold.mjs';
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
export function seedSplineSegments(i,state,chain){
 if(!chain?.length||chain.length>MAX_SPLINE_SEGMENTS){const copy=structuredClone(state);delete copy.runners[i].splineSegments;copy.runners[i].guides=seedSpline(i,state,chain);return splineControls(i,copy);}
 return chain.map(p=>{const h=p.type==='elbow'?4*p.radius/3*Math.tan(p.sweep*Math.PI/720):p.length/3;return [[...p.start],add(p.start,p.startTangent,h),add(p.end,p.endTangent,-h),[...p.end]];});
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
export function seedSpline(i,state,chain){const a=source(i,state),b=socket(state.runners[i].socket,state.pose);if(chain?.length){const pts=sampleChain(chain,4);return [.25,.5,.75].map(f=>along(pts,f));}const span=dist(a.position,b.position),lead=Math.min(57,span/3),p=add(a.position,a.direction,lead),q=add(b.position,b.direction,-lead);return [p,mul(add(p,q),.5),q];}
function distanceToPolyline(p,line){let best=Infinity;for(let j=1;j<line.length;j++){const a=line[j-1],v=sub(line[j],a),w=sub(p,a),d=v.reduce((s,x)=>s+x*x,0),t=d>1e-12?Math.max(0,Math.min(1,w.reduce((s,x,k)=>s+x*v[k],0)/d)):0;best=Math.min(best,dist(p,add(a,v,t)));}return best;}
export function splineError(desired,actual){const a=desired.map(p=>distanceToPolyline(p,actual)),b=actual.map(p=>distanceToPolyline(p,desired));return {rms:Math.sqrt((a.reduce((s,x)=>s+x*x,0)/a.length+b.reduce((s,x)=>s+x*x,0)/b.length)/2),max:Math.max(...a,...b)};}
export function splineFitPolicy(i,state){
 const dense=splineSamples(i,state,64),length=polylineLength(dense),desired=Array.from({length:33},(_,j)=>along(dense,j/32));
 const extra=[[along(dense,.5)],[along(dense,.33),along(dense,.67)],[along(dense,.25),along(dense,.5),along(dense,.75)]];
 return {extra,accept:chain=>chain.reduce((s,p)=>s+p.length,0)<=Math.max(length*1.45,length+CLR),
 score:chain=>{const samples=sampleChain(chain,8),error=splineError(desired,samples);return {score:error.rms+error.max*.2+chain.length*.1,splineError:error};}};
}
