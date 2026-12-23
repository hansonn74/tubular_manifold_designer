// Editable fabrication chain expressed in each weld's local frame. A joint
// is translated by its upstream part; direction is transported, not detached.
import {straight,elbow} from './fabrication.mjs';
import {CLR,STOCK_SWEEP,source,stubLength,rotate,add,sub,dist} from './manifold.mjs';
const dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0),mul=(a,k)=>a.map(v=>v*k),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],unit=a=>mul(a,1/Math.hypot(...a)),rad=x=>x*Math.PI/180,deg=x=>x*180/Math.PI;
export const MAX_PIECES=65;
export const newPiece=(type='straight')=>type==='straight'?{type,length:40,mitre:0,mitreRoll:0}:{type:'elbow',sweep:STOCK_SWEEP,roll:0,mitre:0,mitreRoll:0};
function initial(i,state){const a=source(i,state);return {p:a.position,t:a.direction,n:rotate([1,0,0],state.headPose.rotation)};}
function clock(t,n,a){return add(mul(n,Math.cos(rad(a))),cross(t,n),Math.sin(rad(a)));}
function polar(t,n,d){return deg(Math.atan2(dot(d,cross(t,n)),dot(d,n)));}
function rotateAxis(v,k,a){const c=Math.cos(a),s=Math.sin(a);return add(add(mul(v,c),cross(k,v),s),k,dot(k,v)*(1-c));}
function jointTurn(t,n,angle,az){
 if(Math.abs(angle)<1e-9)return [t,n];
 const d=clock(t,n,az),k=unit(cross(t,d)),a=rad(angle);return [rotateAxis(t,k,a),rotateAxis(n,k,a)];
}
function advance(frame,spec){
 let {p,t,n}=frame;[t,n]=jointTurn(t,n,spec.mitre??0,spec.mitreRoll??0);let part;
 if(spec.type==='straight'){part=straight(p,add(p,t,spec.length));n=clock(t,n,spec.roll??0);}
 else if(spec.type==='elbow'){n=clock(t,n,spec.roll??0);part=elbow(p,t,n,CLR,spec.sweep);n=add(mul(n,Math.cos(rad(spec.sweep))),t,-Math.sin(rad(spec.sweep)));}
 else throw Error('Unknown piece type');
 return {part,frame:{p:part.end,t:part.endTangent,n}};
}
export function buildPieceChain(i,state,specs=state.runners[i].pieces??[]){
 let f=initial(i,state),out=[];for(const spec of specs){const v=advance(f,spec);out.push(v.part);f=v.frame;}return out;
}
// Adopt an existing fitted route without altering its position, sweep, clock
// or permitted mitre. The collector closure can later be re-solved separately.
export function encodePieces(i,state,chain,prefix=[]){
 if(chain.length>MAX_PIECES)throw Error('Too many pieces to edit');
 let f=initial(i,state),out=[];
 for(const [j,p] of chain.entries()){
  if(j<prefix.length){
   const spec=structuredClone(prefix[j]),v=advance(f,spec);
   if(v.part.type!==p.type||dist(v.part.start,p.start)>.01||dist(v.part.end,p.end)>.01||dist(v.part.startTangent,p.startTangent)>1e-5||dist(v.part.endTangent,p.endTangent)>1e-5)throw Error('Explicit piece geometry changed');
   f=v.frame;out.push(spec);continue;
  }
  if(dist(p.start,f.p)>.01)throw Error('Disconnected piece chain');
  const d=p.startTangent,a=deg(Math.atan2(Math.hypot(...cross(f.t,d)),dot(f.t,d))),mitre=a<1e-7?0:a;
  if(mitre>10+1e-6)throw Error('Piece joint exceeds 10°');
  const spec={type:p.type,mitre:Math.min(10,mitre),mitreRoll:mitre?polar(f.t,f.n,d):0};
  const [t,n]=jointTurn(f.t,f.n,spec.mitre,spec.mitreRoll);
  if(p.type==='straight')spec.length=p.length;
  else {if(Math.abs(p.radius-CLR)>1e-6||p.sweep>STOCK_SWEEP+1e-6)throw Error('Piece is not measured stock');spec.sweep=Math.min(STOCK_SWEEP,p.sweep);spec.roll=polar(t,n,p.endTangent);}
  const v=advance(f,spec);if(dist(v.part.end,p.end)>.02)throw Error('Piece reconstruction error');f=v.frame;out.push(spec);
 }
 return out;
}

// Automatic routes and older files may contain an implicit inlet lead.
// When adopting the fabrication chain, represent it as a normal first
// straight and use a zero-offset flange source for all explicit pieces.
export function materialisePieces(i,state,body=null){
 const r=state.runners[i],length=stubLength(i,state);
 const parts=body===null?structuredClone(r.pieces??[]):encodePieces(i,state,body,r.topology==='pieces'?r.pieces:[]);
 if(length>1e-7)parts.unshift({...newPiece(),length});
 if(parts.length>MAX_PIECES)throw Error('Too many pieces to edit');
 return parts;
}

// Disconnect the real current chain, not the shorter explicit prefix that
// may have had an automatic connector appended. No geometry is re-fitted.
export function detachRunner(i,state,body=null){
 const r=state.runners[i];if(r.locked)return null;
 if(!body?.length&&r.topology!=='pieces')return null;
 const pieces=materialisePieces(i,state,body?.length?body:null);
 if(!pieces.length)return null;
 return {...r,stub:0,topology:'pieces',candidate:0,splineFitted:false,collectorDetached:true,pieces};
}
