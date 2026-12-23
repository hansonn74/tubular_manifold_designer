// Explicit topology: a rigid stock-elbow loop cannot be simplified by the solver.
import {straight,elbow,validateRunner} from './fabrication.mjs';
import {OD,CLR,STOCK_SWEEP,source,socket,rotate,add,sub,dist,splitElbows,sampleChain,stubChain,guideError} from './manifold.mjs';
const dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0),mul=(a,s)=>a.map(v=>v*s),norm=a=>Math.hypot(...a),unit=a=>{const l=norm(a);if(l<1e-9)throw Error('Degenerate vector');return mul(a,1/l);};
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],clamp=x=>Math.max(-1,Math.min(1,x)),rad=x=>x*Math.PI/180,deg=x=>x*180/Math.PI;
const ang=(a,b)=>Math.acos(clamp(dot(a,b)));
export const topologyOf=r=>r.topology??'direct';
export const hasLoop=r=>['u_turn','loop'].includes(topologyOf(r));
function euler(t,n){const z=cross(t,n),pitch=Math.asin(clamp(-t[2]));if(Math.abs(Math.cos(pitch))<1e-8)return [0,deg(pitch),deg(Math.atan2(-n[0],n[1]))];return [deg(Math.atan2(n[2],z[2])),deg(pitch),deg(Math.atan2(t[1],t[0]))];}
// Each elbow is clocked around its own inlet tangent, not a world axis.
// Transport the bend frame through each arc so subsequent rolls are relative
// to the newly oriented upstream weld. Zero rolls reproduce legacy loops.
export function loopTemplate(config,kind){
 if(!config||!['u_turn','loop'].includes(kind)||!Number.isFinite(config.span)||config.span<0||config.span>250)throw Error('Invalid loop');
 const count=kind==='u_turn'?2:3,rolls=config.rolls??Array(count).fill(0);
 if(!Array.isArray(rolls)||rolls.length!==count||rolls.some(r=>!Number.isFinite(r)||Math.abs(r)>180))throw Error('Invalid bend clocking');
 let p=config.position,t=rotate([1,0,0],config.rotation),n=rotate([0,1,0],config.rotation),out=[];
 for(let j=0;j<count;j++){
  const r=rad(rolls[j]);n=add(mul(n,Math.cos(r)),cross(t,n),Math.sin(r));
  const part=elbow(p,t,n,CLR,STOCK_SWEEP);out.push(part);p=part.end;
  [t,n]=[part.endTangent,add(mul(n,Math.cos(rad(STOCK_SWEEP))),t,-Math.sin(rad(STOCK_SWEEP)))];
  if(j===0&&config.span>1e-7){const end=add(p,t,config.span);out.push(straight(p,end));p=end;}
 }
 return out;
}
export function loopSeed(i,state,kind,roll=0,span=0,lead=0,flip=1,planar=false){const a=source(i,state),head=state.headPose.rotation,theta=rad(roll),n=rotate([Math.cos(theta),0,Math.sin(theta)],head),t=a.direction;if(kind==='u_turn'&&!planar)return {position:add(a.position,t,lead),rotation:euler(t,n),span};const side=mul(unit(cross(t,n)),flip);return {position:add(add(add(a.position,t,CLR),n,CLR),n,lead),rotation:euler(n,side),span};}
function appendStraight(arr,p,q){if(dist(p,q)>1e-6)arr.push(straight(p,q));}
function arc(p,t,v){const a=ang(t,v);if(a<1e-7)return null;if(a>Math.PI-1e-6)throw Error('Reversal');return elbow(p,t,v,CLR,deg(a));}
function solve3(a,b,c,v){const d=dot(a,cross(b,c));if(Math.abs(d)<1e-7)return null;return [dot(v,cross(b,c))/d,dot(a,cross(v,c))/d,dot(a,cross(b,v))/d];}
// Analytic fixed-radius two-arc connector. Sample a middle tangent, then solve
// the three straight lengths from the residual displacement. Closure is exact.
export function bridgeRoutes(a,b,settings,fitCompact,limit=7){const out=[],seen=new Set(),span=dist(a.position,b.position);
 function save(parts){const chain=splitElbows(parts);if(!chain.length){if(span<1e-5&&ang(a.direction,b.direction)<1e-6)out.push({chain:[],length:0});return;}
 if(dist(chain[0].start,a.position)>1e-5||dist(chain.at(-1).end,b.position)>1e-5||ang(chain[0].startTangent,a.direction)>1e-6||ang(chain.at(-1).endTangent,b.direction)>1e-6||!validateRunner(chain,{maxDeviation:settings.maxDeviation,minStraight:0}).valid)return;
 const key=chain.map(p=>[p.type,...p.end.map(v=>Math.round(v)),Math.round(p.sweep??0)]).join('|');if(seen.has(key))return;seen.add(key);out.push({chain,length:chain.reduce((s,p)=>s+p.length,0)});}
 if(span<1e-5){if(ang(a.direction,b.direction)<1e-6)save([]);return out;}
 const delta=sub(b.position,a.position),u=a.direction,v=b.direction;
 if(ang(u,v)<1e-6&&ang(unit(delta),u)<1e-6)save([straight(a.position,b.position)]);
 // Exact single bend with optional endpoint straights (also handles coplanar endpoints).
 try{const g=arc([0,0,0],u,v);if(g){const r=sub(delta,g.end),d=dot(u,v),den=1-d*d;if(den>1e-9){const l=(dot(r,u)-d*dot(r,v))/den,k=(dot(r,v)-d*dot(r,u))/den;if(l>=-1e-6&&k>=-1e-6&&norm(sub(r,add(mul(u,l),v,k)))<1e-5){const p=add(a.position,u,Math.max(0,l)),part=arc(p,u,v),parts=[];appendStraight(parts,a.position,p);parts.push(part);appendStraight(parts,part.end,b.position);save(parts);}}}}catch{}
 const directions=[];for(let k=0;k<140;k++){const z=1-2*(k+.5)/140,r=Math.sqrt(1-z*z),theta=k*2.399963229728653;directions.push([r*Math.cos(theta),r*Math.sin(theta),z]);}
 try{directions.push(unit(delta));}catch{}
 for(const m of directions)try{const g=arc([0,0,0],u,m),h=arc([0,0,0],m,v);if(!g||!h)continue;const residual=sub(delta,add(g.end,h.end)),l=solve3(u,m,v,residual);if(!l||l.some(x=>x< -1e-6||x>1000))continue;const parts=[],p=add(a.position,u,Math.max(0,l[0])),g1=arc(p,u,m),q=add(g1.end,m,Math.max(0,l[1])),h1=arc(q,m,v);appendStraight(parts,a.position,p);parts.push(g1);appendStraight(parts,g1.end,q);parts.push(h1);appendStraight(parts,h1.end,b.position);save(parts);}catch{}
 const leads=[8,20,40,57,80,110,150,span*.5,span,span*1.5].filter(x=>x>0);
 for(const l of leads)for(const r of leads)for(const f of [...new Set([0,settings.maxDeviation/2])])try{save(fitCompact([a.position,add(a.position,u,l),add(b.position,v,-r),b.position],{maxDeviation:settings.maxDeviation,faceAngle:f}));}catch{}
 // Keep different bridge shapes, rather than only very similar shortest paths.
 out.sort((a,b)=>(a.length+4*a.chain.length)-(b.length+4*b.chain.length));const selected=[];for(const c of out){if(selected.length>=limit)break;const samples=sampleChain(c.chain,15);if(!c.chain.length||selected.every(x=>!x.chain.length||samples.some(p=>x.samples.every(q=>dist(p,q)>8))))selected.push({...c,samples});}
 return selected;
}
// Screen non-neighbouring parts of the same tube. Local adjacent arc samples
// naturally lie within one diameter, so exclude nearby arc-length neighbours.
export function selfClear(chain){const samples=[];let s=0;for(const g of chain){const n=Math.max(1,Math.ceil(g.length/4));for(let j=0;j<=n;j++){const f=j/n;samples.push({p:g.type==='elbow'?g.point(f):add(g.start,sub(g.end,g.start),f),s:s+g.length*f});}s+=g.length;}for(let i=0;i<samples.length;i++)for(let j=i+1;j<samples.length;j++)if(samples[j].s-samples[i].s>OD*1.5&&(samples[i].p[0]-samples[j].p[0])**2+(samples[i].p[1]-samples[j].p[1])**2+(samples[i].p[2]-samples[j].p[2])**2<(OD+.12)**2)return false;return true;}
export function honoursGuides(chain,guides,tolerance=10){const samples=sampleChain(chain,2);let k=0;for(const g of guides){let found=false;for(;k<samples.length;k++)if(dist(samples[k],g)<=tolerance){found=true;k++;break;}if(!found)return false;}return true;}
export function topologyRoutes(i,state,settings,limit,fitCompact,depthOf,withinEnvelope){const r=state.runners[i],kind=topologyOf(r),a=source(i,state),b=socket(r.socket,state.pose);if(!hasLoop(r)||!r.loop)return [];
 let body;try{body=loopTemplate(r.loop,kind);}catch{return [];}
 if(!withinEnvelope(body,state,settings))return [];
 const p={position:body[0].start,direction:body[0].startTangent},q={position:body.at(-1).end,direction:body.at(-1).endTangent};
 const before=bridgeRoutes(a,p,settings,fitCompact,12).filter(c=>withinEnvelope(c.chain,state,settings)),after=bridgeRoutes(q,b,settings,fitCompact,18).filter(c=>withinEnvelope(c.chain,state,settings)),out=[];
 for(const x of before)for(const y of after){const chain=[...x.chain,...body,...y.chain];if(!withinEnvelope(chain,state,settings)||!selfClear([...stubChain(i,state),...chain])||!validateRunner(chain,{maxDeviation:settings.maxDeviation,minStraight:0}).valid)continue;const depth=depthOf(chain,state),length=chain.reduce((s,p)=>s+p.length,0),error=guideError(chain,r.guides);out.push({chain,depth,length,error,score:depth*3+length*.15+chain.length*2,loopStart:x.chain.length,loopCount:body.length});}
 return out.sort((a,b)=>a.score-b.score).slice(0,limit);
}
export function autoPlaceLoop(i,state,settings,fitCompact,depthOf,withinEnvelope){const kind=topologyOf(state.runners[i]);let best=null;for(const planar of kind==='u_turn'?[true,false]:[true])for(const roll of [0,90,180,270,45,135,225,315])for(const lead of [0,45,90])for(const flip of planar?[1,-1]:[1]){const config=loopSeed(i,state,kind,roll,state.runners[i].loop?.span??(kind==='loop'?35:0),lead,flip,planar),s=structuredClone(state);if(state.runners[i].loop?.rolls)config.rolls=[...state.runners[i].loop.rolls];s.runners[i].loop=config;const result=topologyRoutes(i,s,settings,1,fitCompact,depthOf,withinEnvelope)[0];if(result&&(!best||result.score<best.score))best={config,...result};}return best;}
