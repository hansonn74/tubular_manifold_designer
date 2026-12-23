// Freehand desired centreline, independent of fabrication geometry.
import {source,socket,add,sub,dist,sampleChain,stubChain,CLR} from './manifold.mjs';
const mul=(v,s)=>v.map(x=>x*s),norm=v=>Math.hypot(...v),unit=v=>{const n=norm(v);return n>1e-9?mul(v,1/n):[0,0,0];};
export function splineControls(i,state){
 const a=source(i,state),b=socket(state.runners[i].socket,state.pose),pts=[a.position,...state.runners[i].guides,b.position];
 const tangents=pts.map((p,j)=>j===0?mul(a.direction,Math.min(CLR,dist(p,pts[1]))):j===pts.length-1?mul(b.direction,Math.min(CLR,dist(p,pts[j-1]))):mul(unit(sub(pts[j+1],pts[j-1])),Math.min(dist(p,pts[j-1]),dist(p,pts[j+1]))));
 return pts.slice(0,-1).map((p,j)=>[p,add(p,tangents[j],1/3),add(pts[j+1],tangents[j+1],-1/3),pts[j+1]]);
}
export function splinePoint(controls,t){
 const k=Math.max(0,Math.min(controls.length-1,Math.floor(t*controls.length))),u=Math.max(0,Math.min(1,t*controls.length-k)),q=1-u,[a,b,c,d]=controls[k];
 return a.map((v,j)=>v*q*q*q+3*b[j]*q*q*u+3*c[j]*q*u*u+d[j]*u*u*u);
}
export function splineSamples(i,state,count=96){const c=splineControls(i,state);return Array.from({length:count+1},(_,j)=>splinePoint(c,j/count));}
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
