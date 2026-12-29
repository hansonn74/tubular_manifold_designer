import {solvePieceClosure} from './piece_closure.mjs';
import {buildPieceChain} from './pieces.mjs';
// Exact fixed-radius arc centres and bounded assembly search. No CAD dependencies.
import {straight,elbow,validateRunner,joint} from './fabrication.mjs';
import {OD,CLR,STUB,stubChain,stubLength,source,socket,splitElbows,sampleChain,samplesWithTail,rotate,add,sub,dist,guideError,fitRunner,makeState} from './manifold.mjs';
import {topologyOf,hasLoop,topologyRoutes,honoursGuides,autoPlaceLoop,bridgeRoutes,selfClear} from './topology.mjs';
import {splineFitPolicy,splineControls,splineGuideSummary} from './spline.mjs';
import {collectorDepth,fixtureWithinEnvelope,mouthClearance,collectorPreset,withCollectorPreset,COLLECTOR_TYPES} from './collector.mjs';
const dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0),mul=(a,s)=>a.map(v=>v*s),norm=a=>Math.hypot(...a),unit=a=>{const n=norm(a);if(n<1e-8)throw Error('Degenerate segment');return mul(a,1/n);};
const rad=x=>x*Math.PI/180,deg=x=>x*180/Math.PI;
const angle=(a,b)=>Math.acos(Math.max(-1,Math.min(1,dot(a,b))));
export const compactDefaults={enabled:false,maxDeviation:10,clearance:5,maxDepth:0,maxWidth:0,maxHeight:0};
// A circular arc with a chord on the original corner: rotating each tangent
// towards the chord by faceAngle changes sweep and trim, not the chord endpoints.
export function fitCompactRoute(points,{radius=CLR,maxDeviation=10,faceAngle=maxDeviation/2,minStraight=0}={}){
 if(!(radius>OD/2&&maxDeviation>=0&&maxDeviation<=10&&faceAngle>=0&&faceAngle<=maxDeviation/2&&minStraight>=0))throw Error('Invalid compact constraints');
 const corners=[];
 for(let i=1;i<points.length-1;i++){
  const u=unit(sub(points[i],points[i-1])),v=unit(sub(points[i+1],points[i])),a=angle(u,v);
  if(a<1e-7){corners.push({trim:0});continue;}
  if(a>Math.PI-1e-5)throw Error('Reversal');
  const f=Math.min(rad(faceAngle),a/4),sweep=a-2*f,trim=radius*Math.sin(sweep/2)/Math.cos(a/2);
  const n=unit(add(v,u,-dot(v,u))),t=add(mul(u,Math.cos(f)),n,Math.sin(f)),bn=add(mul(n,Math.cos(f)),u,-Math.sin(f));
  const entry=add(points[i],u,-trim),part=elbow(entry,t,bn,radius,deg(sweep));
  if(dist(part.end,add(points[i],v,trim))>1e-6)throw Error('Arc closure');
  corners.push({trim,part});
 }
 const gaps=points.slice(1).map((p,i)=>dist(p,points[i])-(corners[i-1]?.trim||0)-(corners[i]?.trim||0));
 // Small nonzero straights are permitted but exposed in cut list. Exact zero is omitted.
 if(gaps.some(x=>x< -1e-6||(x>1e-6&&x<minStraight)))throw Error('Overlapping trims');
 const chain=[];let p=points[0];
 for(const c of corners){if(!c.part)continue;if(dist(p,c.part.start)>1e-6)chain.push(straight(p,c.part.start));chain.push(c.part);p=c.part.end;}
 if(dist(p,points.at(-1))>1e-6)chain.push(straight(p,points.at(-1)));
 const parts=splitElbows(chain),check=validateRunner(parts,{maxDeviation,minStraight:0,minRadius:OD/2});
 if(!check.valid)throw Error('Invalid joint');return parts;
}

export function routeDepth(chain,state){const pose=state.headPose,normal=rotate([0,1,0],pose.rotation);return Math.max(...sampleChain(chain,4).map(p=>dot(sub(p,pose.position),normal)))+OD/2;}
function tangentAt(g,f){if(g.type==='straight')return g.startTangent;const a=rad(g.sweep),s=Math.sin(a);if(Math.abs(s)<1e-7)return unit(add(mul(g.startTangent,1-f),g.endTangent,f));const n=mul(add(g.endTangent,g.startTangent,-Math.cos(a)),1/s);return unit(add(mul(g.startTangent,Math.cos(a*f)),n,Math.sin(a*f)));}
// First component may meet the head at the configured angle. Unlike a tube-to-tube
// joint the flange is not mitred: the entire cut angle belongs to the tube.
export function flangeJoint(i,state,part,settings=state.compact??compactDefaults){
 const a=source(i,state),j=joint({end:add(a.position,a.direction,-stubLength(i,state)),endTangent:a.direction},part,{maxDeviation:settings.maxDeviation});
 return {...j,mitreEach:j.deviation,planeNormal:a.direction};
}
export function inletJoint(i,state,part,settings=state.compact??compactDefaults){
 const lead=stubChain(i,state);
 return lead.length?joint(lead[0],part,{maxDeviation:settings.maxDeviation}):flangeJoint(i,state,part,settings);
}
// The entrance ring is bevel-cut into the flange plane. Permit its local
// untrimmed shell overhang only near the inlet, not downstream incursions.
function headCutRelief(g,index,f,y,t,pose,normal,settings){
 if(index!==0||f>=1||Math.abs(dot(sub(g.start,pose.position),normal))>1e-6)return false;
 const limit=rad(settings.maxDeviation??10);
 return angle(g.startTangent,normal)<=limit+1e-8&&g.length*f<=OD*Math.tan(limit)+1e-6&&dot(t,normal)>0&&y>=-1e-6;
}
export function envelope(chain,state,settings){
 const pose=state.headPose,normal=rotate([0,1,0],pose.rotation),across=rotate([1,0,0],pose.rotation),up=rotate([0,0,1],pose.rotation);
 for(const [index,g] of chain.entries()){const n=Math.max(1,Math.ceil(g.length/4));for(let j=0;j<=n;j++){
  const f=j/n,p=sub(g.type==='elbow'?g.point(f):add(g.start,sub(g.end,g.start),f),pose.position),t=tangentAt(g,f),y=dot(p,normal),axialRadius=OD/2*Math.sqrt(Math.max(0,1-dot(t,normal)**2));
  if(y-axialRadius<-.05&&!headCutRelief(g,index,f,y,t,pose,normal,settings)||settings.maxDepth&&y+OD/2>settings.maxDepth||settings.maxWidth&&Math.abs(dot(p,across))+OD/2>settings.maxWidth/2||settings.maxHeight&&Math.abs(dot(p,up))+OD/2>settings.maxHeight/2)return false;
 }}return true;
}
export function placeLoop(i,state,settings=state.compact??compactDefaults){return autoPlaceLoop(i,state,settings,fitCompactRoute,routeDepth,envelope);}
// Both fixture ends are fixed. Preserve the selected piece exactly and solve
// the remaining explicit stock dimensions instead of appending a connector.
// Penalise envelope incursions *during* the inverse-kinematics solve,
// rather than finding an endpoint closure and rejecting it afterwards.
export function envelopeResidual(chain,state,settings){
 const pose=state.headPose,normal=rotate([0,1,0],pose.rotation),across=rotate([1,0,0],pose.rotation),up=rotate([0,0,1],pose.rotation);
 return chain.map((g,index)=>{
  let worst=0;const n=24;
  for(let j=0;j<=n;j++){const f=j/n,p=sub(g.type==='elbow'?g.point(f):add(g.start,sub(g.end,g.start),f),pose.position),t=tangentAt(g,f),y=dot(p,normal),axialRadius=OD/2*Math.sqrt(Math.max(0,1-dot(t,normal)**2));
   worst=Math.max(worst,headCutRelief(g,index,f,y,t,pose,normal,settings)?0:axialRadius-y,settings.maxDepth?y+OD/2-settings.maxDepth:0,settings.maxWidth?Math.abs(dot(p,across))+OD/2-settings.maxWidth/2:0,settings.maxHeight?Math.abs(dot(p,up))+OD/2-settings.maxHeight/2:0);
  }
  return worst*2;
 });
}
export function reconnectPieces(i,state,pieces,lockedIndex=-1,settings=state.compact??compactDefaults){
 const accept=chain=>inletJoint(i,state,chain[0],settings).valid&&envelope(chain,state,settings)&&selfClear([...stubChain(i,state),...chain])&&validateRunner(chain,{maxDeviation:settings.maxDeviation,minStraight:0}).valid;
 const direct=solvePieceClosure(i,state,pieces,{lockedIndex,settings,accept});
 if(direct||!pieces.length||envelope(buildPieceChain(i,state,pieces),state,settings))return direct;
 return solvePieceClosure(i,state,pieces,{lockedIndex,settings,accept,penalty:chain=>envelopeResidual(chain,state,settings),seeds:8});
}
// A moved fixture can reclose an attached piece chain. An intentionally
// detached runner must never be altered by movement of the collector.
export function followMovedFixture(i,state,settings=state.compact??compactDefaults){
 const r=state.runners[i];
 if(r.locked||r.collectorDetached||r.keepEndsConnected===false||topologyOf(r)!=='pieces')return null;
 return reconnectPieces(i,state,r.pieces,-1,settings);
}
// Open editing preserves explicit pieces; only a downstream connector is searched.
export function pieceRoutes(i,state,settings,limit=16){
 if(state.runners[i].collectorDetached)return [];
 const body=buildPieceChain(i,state),a=source(i,state),b=socket(state.runners[i].socket,state.pose);
 if(body.length&&(!inletJoint(i,state,body[0],settings).valid||!envelope(body,state,settings)||!selfClear([...stubChain(i,state),...body])||!validateRunner(body,{maxDeviation:settings.maxDeviation,minStraight:0}).valid))return [];
 const end=body.length?{position:body.at(-1).end,direction:body.at(-1).endTangent}:a;
 const tails=dist(end.position,b.position)<1e-6&&angle(end.direction,b.direction)<1e-6?[{chain:[]}]:bridgeRoutes(end,b,settings,fitCompactRoute,limit);
 const out=[];
 for(const tail of tails){const chain=[...body,...tail.chain];if(!chain.length||!envelope(chain,state,settings)||!selfClear([...stubChain(i,state),...chain])||!validateRunner(chain,{maxDeviation:settings.maxDeviation,minStraight:0}).valid)continue;
 const length=chain.reduce((s,p)=>s+p.length,0),depth=routeDepth(chain,state);out.push({chain,length,depth,error:0,score:tail.chain.reduce((s,p)=>s+p.length,0),explicitCount:body.length});}
 return out.sort((a,b)=>a.score-b.score).slice(0,limit);
}
export function compactRoutes(i,state,settings=state.compact??compactDefaults,limit=16,policy=null){
 if(topologyOf(state.runners[i])==='pieces')return pieceRoutes(i,state,settings,limit);
 const topology=topologyOf(state.runners[i]);if(hasLoop(state.runners[i]))return topologyRoutes(i,state,settings,limit,fitCompactRoute,routeDepth,envelope);
 const a=source(i,state),b=socket(state.runners[i].socket,state.pose),guides=state.runners[i].guides,span=dist(a.position,b.position),out=[],seen=new Set();
 const leads=[6,12,20,30,45,57,72,90,115,145,180,span*.5,span*.8,span*1.2].filter(x=>x>0);

 function addCandidate(chain,points,f){try{
 // Do not mitre at either fixed interface: require the end tangent to remain coaxial.
 if(angle(chain[0].startTangent,a.direction)>1e-6||angle(chain.at(-1).endTangent,b.direction)>1e-6)return;
 if(policy&&!policy.accept(chain))return;
 if(!envelope(chain,state,settings)||topology==='custom'&&!honoursGuides(chain,guides,state.runners[i].guideTolerance??10))return;
 const shape=policy?policy.score(chain):{};if(!shape)return;
 if(policy&&!selfClear([...stubChain(i,state),...chain]))return;
 const depth=routeDepth(chain,state),length=chain.reduce((s,p)=>s+p.length,0),error=guideError(chain,guides);
 const key=chain.map(p=>[p.type,...p.end.map(v=>Math.round(v*2)),Math.round(p.sweep??0)]).join('|');
 if(seen.has(key))return;seen.add(key);
 const score=depth*3+length*.12+chain.length*2+(state.runners[i].locked?error*15:error*.6);
 out.push({chain,score,length,depth,error,points,f,...shape});}catch{}}
 function attempt(points,f){try{addCandidate(fitCompactRoute(points,{maxDeviation:settings.maxDeviation,faceAngle:f}),points,f);}catch{}}
 const polys=(l,r,g)=>[a.position,add(a.position,a.direction,l),...g,add(b.position,b.direction,-r),b.position];
 const mids=topology==='custom'?[guides]:[[],...guides.map(g=>[g]),...guides.slice(0,-1).map((g,j)=>[g,guides[j+1]]),guides];
 if(policy){
  mids.push(...policy.extra);
  for(const f of [...new Set([settings.maxDeviation/2,0])])for(const points of policy.polygons)attempt(points,f);
  // Recover an existing exact measured-radius path from its cubic segments, including
  // consecutive bends with no intervening straight and any number of welds.
  const exact=policy.exact;if(exact)addCandidate(exact,null,0);
 }
 if(!policy&&topology!=='custom'&&!state.runners[i].locked){const midpoint=mul(add(a.position,b.position),.5);const side=rotate([0,0,1],state.headPose.rotation);for(const d of [-180,-120,-65,65,120,180])mids.push([add(midpoint,side,d)]);const across=rotate([1,0,0],state.headPose.rotation);for(const d of [-100,100])mids.push([add(midpoint,across,d)]);for(const d of [-100,100])mids.push([add(add(a.position,sub(b.position,a.position),.25),side,d),add(add(a.position,sub(b.position,a.position),.75),side,d)]);}
 for(const f of [...new Set([settings.maxDeviation/2,0])])for(const l of leads)for(const r of leads){for(const g of mids){attempt(polys(l,r,g),f);}}
 // Locate direct elbow-to-elbow opportunities by solving the middle gap.
 // For two-corner routes the available middle length is continuous in a lead.
 function middleGap(l,r,f){const p=polys(l,r,[]);try{const u=unit(sub(p[1],p[0])),v=unit(sub(p[2],p[1])),w=unit(sub(p[3],p[2]));const trim=(x)=>CLR*Math.sin((x-2*Math.min(rad(f),x/4))/2)/Math.cos(x/2);return dist(p[1],p[2])-trim(angle(u,v))-trim(angle(v,w));}catch{return NaN;}}
 for(const f of [...new Set([settings.maxDeviation/2,0])])for(const l of leads){let lo=6,prev=middleGap(l,lo,f);for(const hi of [...leads].sort((x,y)=>x-y)){let next=middleGap(l,hi,f);if(Number.isFinite(prev)&&Number.isFinite(next)&&prev*next<0){let x=lo,y=hi;for(let j=0;j<42;j++){const m=(x+y)/2;if(middleGap(l,m,f)*prev>0)x=m;else y=m;}attempt(polys(l,(x+y)/2,[]),f);}lo=hi;prev=next;}}
 // Analytic fixed-radius two-arc solution family; broadens tight direct routing.
 if(topology==='direct')for(const c of bridgeRoutes(a,b,settings,fitCompactRoute,16)){
  if(policy){addCandidate(c.chain,c.points,c.f);continue;}
  if(!c.chain.length||!envelope(c.chain,state,settings)||!selfClear([...stubChain(i,state),...c.chain]))continue;const depth=routeDepth(c.chain,state),error=guideError(c.chain,guides);out.push({...c,depth,error,score:depth*3+c.length*.12+c.chain.length*2+error*(state.runners[i].locked?15:.6)});
 }
 // Keep diverse routes, not only the same narrow family. Include candidates from legacy fit if within bounds.
 for(const c of fitRunner(i,state)){
  if(policy){addCandidate(c.chain,c.points,c.f);continue;}
  if(!envelope(c.chain,state,settings)||topology==='custom'&&!honoursGuides(c.chain,guides,state.runners[i].guideTolerance??10))continue;const depth=routeDepth(c.chain,state),error=guideError(c.chain,guides);out.push({...c,depth,error,score:depth*3+c.length*.12+c.chain.length*2+error*(state.runners[i].locked?15:.6)});
 }
 out.sort((a,b)=>a.score-b.score);
 const chosen=[];for(const c of out){if(chosen.length>=limit)break;const mid=sampleChain(c.chain,10),distinct=chosen.every(q=>{const v=sampleChain(q.chain,10);return Math.max(...mid.map(p=>Math.min(...v.map(x=>dist(p,x)))))>8||Math.max(...v.map(p=>Math.min(...mid.map(x=>dist(p,x)))))>8;});if(distinct||chosen.length===0)chosen.push(c);}
 if(policy)return chosen;
 const direct=out.find(c=>c.chain.some((p,j)=>j&&p.type==='elbow'&&c.chain[j-1].type==='elbow'&&dist(c.chain[j-1].end,p.start)<1e-6));if(direct&&!chosen.some(c=>c===direct)&&chosen.length>=limit)chosen[limit-1]=direct;else if(direct&&!chosen.includes(direct))chosen.push(direct);return chosen;
}
// Ranked by the whole desired spline, not just three guide positions or depth.
function recoverSplineChain(i,state,settings){
 try{
  const parts=[];
  for(const c of splineControls(i,state)){
   const [a,b,d,e]=c,u=unit(sub(b,a)),v=unit(sub(e,d)),sweep=angle(u,v);
   let part;
   if(sweep<1e-6){part=straight(a,e);if(angle(part.startTangent,u)>1e-6)return null;}
   else{part=elbow(a,u,sub(v,mul(u,dot(v,u))),CLR,deg(sweep));if(dist(part.end,e)>1e-6)return null;}
   // Reject looping/warped cubics whose endpoint geometry merely matches an arc.
   for(const t of [.25,.5,.75]){
    const q=1-t,p=a.map((x,j)=>x*q*q*q+3*b[j]*q*q*t+3*d[j]*q*t*t+e[j]*t*t*t);
    if(dist(p,part.type==='elbow'?part.point(t):add(a,sub(e,a),t))>1)return null;
   }
   parts.push(part);
  }
  const chain=splitElbows(parts);return validateRunner(chain,{maxDeviation:settings.maxDeviation,minStraight:0,minRadius:OD/2}).valid?chain:null;
 }catch{return null;}
}
export function bestSplineRoutes(i,state,settings=state.compact??compactDefaults,limit=16){
 const policy=splineFitPolicy(i,state),s=structuredClone(state);policy.exact=recoverSplineChain(i,state,settings);
 s.runners[i].guides=state.runners[i].splineSegments?splineGuideSummary(splineControls(i,state)):s.runners[i].guides;s.runners[i].topology='direct';return compactRoutes(i,s,settings,limit,policy);
}
// Closest distance of two finite segments; robust for parallel segments.
function segDist(p,q,r,s){const u=sub(q,p),v=sub(s,r),w=sub(p,r),a=dot(u,u),b=dot(u,v),c=dot(v,v),d=dot(u,w),e=dot(v,w),D=a*c-b*b;let x=D>1e-12?Math.max(0,Math.min(1,(b*e-c*d)/D)):0;let y=c>1e-12?(b*x+e)/c:0;if(y<0||y>1){y=Math.max(0,Math.min(1,y));x=a>1e-12?Math.max(0,Math.min(1,(b*y-d)/a)):0;}return norm(add(add(w,u,x),v,-y));}
export function sampledClearance(a,b,min=5){let d=Infinity;for(const p of a)for(const q of b)d=Math.min(d,dist(p,q));if(d>OD+min+5)return d-OD;for(let i=1;i<a.length;i++)for(let j=1;j<b.length;j++){if(dist(a[i-1],b[j-1])>d+10)continue;d=Math.min(d,segDist(a[i-1],a[i],b[j-1],b[j]));}return d-OD-.12;}
// Fixed fixture poses; choose a distinct socket per runner and one candidate per socket.
// Search is bounded and never returns a known colliding or incomplete assembly.
export function meetsClearance(a,b,min,zone=0,at=[],bt=[]){
 const threshold=OD+min+.12, threshold2=threshold*threshold,near=(threshold+10)**2;
 for(let i=0;i<a.length;i++)for(let j=0;j<b.length;j++){
  const p=a[i],q=b[j],d=(p[0]-q[0])**2+(p[1]-q[1])**2+(p[2]-q[2])**2;
  const merge=zone>0&&at[i]<=zone&&bt[j]<=zone;
  if(!merge&&d<threshold2)return false;
  const mergeSegment=merge&&at[i-1]<=zone&&bt[j-1]<=zone;
  if(!mergeSegment&&i&&j&&d<near&&segDist(a[i-1],p,b[j-1],q)<threshold)return false;
 }
 return true;
}
export async function compactAssembly(state,settings=state.compact??compactDefaults,{progress=()=>{},maxNodes=120000,limit=12}={}){
 if(!(state.mergeZone>0)&&mouthClearance(state.pose)<-1e-6)return {ok:false,nodes:0,reason:'Collector mouth centres too close for tube OD'};if(!fixtureWithinEnvelope(state,settings))return {ok:false,nodes:0,reason:'Collector envelope outside packaging limits'};
 const pools=[];for(let i=0;i<5;i++){const row=[];for(let j=0;j<5;j++){if((state.runners[i].locked||state.pose.collector?.ports.some(p=>p.endMode))&&j!==state.runners[i].socket)continue;const s=structuredClone(state);s.runners[i].socket=j;const opts=compactRoutes(i,s,settings,16);opts.forEach((c,k)=>{if(k>=limit&&!(k===opts.length-1&&c.chain.some((p,j)=>j&&p.type==='elbow'&&c.chain[j-1].type==='elbow')))return;row.push({...c,i,j,k,...samplesWithTail([...stubChain(i,s),...c.chain],5),id:i+':'+j+':'+k});});await new Promise(r=>setTimeout(r,0));}row.sort((a,b)=>a.depth-b.depth||a.length-b.length);pools.push(row);progress(i+1,5);}
 if(pools.some(p=>!p.length))return {ok:false,reason:'At least one runner has no candidate within constraints',nodes:0};
 const order=[0,1,2,3,4].sort((a,b)=>pools[a].length-pools[b].length),cache=new Map();let best=null,nodes=0;
 function compatible(a,b){const key=[a.id,b.id].sort().join('|');if(!cache.has(key))cache.set(key,meetsClearance(a.points,b.points,settings.clearance,state.mergeZone??0,a.tail,b.tail));return cache.get(key);}
 function visit(chosen,used,depth,length,pieces){if(nodes++>=maxNodes)return;if(best&&(depth>best.depth+1e-6||depth===best.depth&&length>=best.length))return;if(chosen.length===5){const score=[depth,length,pieces];if(!best||depth<best.depth-1e-6||Math.abs(depth-best.depth)<1e-6&&(length<best.length||length===best.length&&pieces<best.pieces))best={depth,length,pieces,chosen:[...chosen]};return;}
  for(const c of pools[order[chosen.length]]){if(nodes>=maxNodes)break;if(used.has(c.j)||chosen.some(q=>!compatible(q,c)))continue;used.add(c.j);visit([...chosen,c],used,Math.max(depth,c.depth),length+c.length,pieces+c.chain.length);used.delete(c.j);}}
 visit([],new Set(),collectorDepth(state),0,0);
 return best?{ok:true,nodes,depth:best.depth,length:best.length,assignments:best.chosen.sort((a,b)=>a.i-b.i).map(c=>({socket:c.j,candidate:c.k}))}:{ok:false,nodes,reason:nodes>=maxNodes?'Search budget exhausted; no compatible assembly found':'No compatible assembly found for these poses'};
}
export function maxJointDeviation(chain,inlet=null){return chain.slice(1).reduce((m,p,i)=>Math.max(m,joint(chain[i],p).deviation),inlet?.deviation??0);}

// Compare fixed collector outlet datum, fixture orientation, guides, loop poses and clearance.
export async function compareCollectors(state,settings,{progress=()=>{},maxNodes=120000}={}){const results=[];for(const type of COLLECTOR_TYPES){const s=structuredClone(state);s.pose=withCollectorPreset(s.pose,type);const r=await compactAssembly(s,settings,{maxNodes,progress:(done,total)=>progress(type,done,total)});results.push({type,...r,fixtureDepth:collectorDepth(s)});progress(type,5,5);}return results;}

// Reproducible controlled trial; storing assignments preserves the exact chosen
// candidates, rather than forcing users to rerun the full comparison.
export function v12Trial(){const s=makeState([0,270,70],[3,2,4,1,0],'v10');s.pose.position[1]=200;s.pose=withCollectorPreset(s.pose,'v12',{preserveT3:true});s.compact={...compactDefaults,enabled:true};const mapping=[4,0,1,2,3],candidates=[3,0,0,0,1];s.runners.forEach((r,i)=>Object.assign(r,{stub:0,socket:mapping[i],candidate:candidates[i]}));return s;}
