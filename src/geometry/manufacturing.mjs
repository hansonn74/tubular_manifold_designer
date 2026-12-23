// Local fabrication cleanup. The complete current fitted centreline is the
// immutable shape reference for every pass, not a new shortest-route target.
import {buildPieceChain} from './pieces.mjs';
import {solvePieceClosure} from './piece_closure.mjs';
import {envelope,compactDefaults,envelopeResidual,reconnectPieces,inletJoint} from './compact.mjs';
import {selfClear} from './topology.mjs';
import {validateRunner} from './fabrication.mjs';
import {sampleChain,samplesWithTail,clearance,STOCK_SWEEP,OD,dist,source,socket} from './manifold.mjs';
import {orderedSplineError} from './spline.mjs';
const wrap=x=>((x+180)%360+360)%360-180;
const length=chain=>chain.reduce((sum,p)=>sum+p.length,0);
export const tidyLimits={maxDeviation:20,rmsDeviation:9,lengthFraction:.12,clearanceTolerance:.5};
export function fabricationCost(parts){
 const bends=parts.filter(p=>p.type==='elbow').length,straights=parts.length-bends;
 const trimmed=parts.filter(p=>p.type==='elbow'&&p.sweep<STOCK_SWEEP-.5).length;
 const angled=parts.filter((p,i)=>i>0&&p.mitre>.5).length;
 return {pieces:parts.length,bends,welds:Math.max(0,parts.length-1),cuts:straights*2+trimmed+angled*2+(parts[0]?.mitre>.5?1:0),short:parts.filter(p=>p.type==='straight'&&p.length<10).length,mitre:parts.reduce((sum,p)=>sum+(p.mitre??0),0)};
}
function compare(a,b){
 for(const k of ['pieces','cuts','bends','short'])if(a[k]!==b[k])return a[k]-b[k];
 return Math.abs(a.mitre-b.mitre)>.5?a.mitre-b.mitre:0;
}
function proposals(parts){
 const out=[],emit=(p,lock=-1)=>{if(!p.length)return;out.push({parts:p,lock});};
 // Replace contiguous windows with fewer stock pieces, retaining approximate sweep and length.
 for(let n=Math.min(5,parts.length);n>=2;n--)for(let j=0;j+n<=parts.length;j++){
  const w=parts.slice(j,j+n), bends=w.filter(p=>p.type==='elbow'), straightLength=w.filter(p=>p.type==='straight').reduce((s,p)=>s+p.length,0);
  if(!bends.length)continue;
  const sweep=bends.reduce((s,p)=>s+p.sweep,0), first=bends[0];
  for(const count of [...new Set([Math.ceil(sweep/STOCK_SWEEP),Math.max(1,Math.ceil(sweep/STOCK_SWEEP)-1)])]){
   if(count>=n)continue;
   const arcs=Array.from({length:count},(_,k)=>({...first,sweep:Math.min(STOCK_SWEEP,sweep/count),roll:k?0:(first.roll??0),mitre:k?0:(w[0].mitre??0),mitreRoll:k?0:(w[0].mitreRoll??0)}));
   const lead={type:'straight',length:Math.max(.1,straightLength),mitre:w[0].mitre??0,mitreRoll:w[0].mitreRoll??0};
   const variants=[arcs];if(straightLength>1&&count+1<n)variants.push([lead,...arcs],[...arcs,lead]);
   for(const replacement of variants){const p=structuredClone(parts);p.splice(j,n,...structuredClone(replacement));emit(p);}
  }
 }
 for(let j=0;j<parts.length-1;j++){
  const a=parts[j],b=parts[j+1];if(a.type!==b.type)continue;
  if(a.type==='straight'&&a.length+b.length<=2000){const p=structuredClone(parts);p.splice(j,2,{...a,length:a.length+b.length,roll:wrap((a.roll??0)+(b.roll??0))});emit(p);}
  if(a.type==='elbow'&&a.sweep+b.sweep<=STOCK_SWEEP){const p=structuredClone(parts);p.splice(j,2,{...a,sweep:a.sweep+b.sweep});emit(p);}
 }
 for(const j of parts.map((p,j)=>({j,size:p.type==='straight'?p.length:p.sweep*1.043})).filter(p=>p.size<45).sort((a,b)=>a.size-b.size).map(p=>p.j)){const p=structuredClone(parts);p.splice(j,1);emit(p);}
 // Square welds and full stock elbows are cheaper to fabricate.
 if(parts.some(p=>p.mitre>.5)){const p=structuredClone(parts);p.forEach(x=>x.mitre=0);emit(p);}
 for(let j=0;j<parts.length;j++){const a=parts[j];if(a.type==='elbow'&&a.sweep>=STOCK_SWEEP-6&&a.sweep<STOCK_SWEEP-.5){const p=structuredClone(parts);p[j].sweep=STOCK_SWEEP;emit(p,j);}}
 return out;
}
function preservesClearance(i,state,chains,candidate,baseline,settings){
 const next=[...chains];next[i]=candidate;
 const pairs=clearance(next,state).filter(p=>p.a===i||p.b===i);
 return pairs.every(p=>{
  if(p.clearance===null)return true;
  const old=baseline.find(x=>x.a===p.a&&x.b===p.b)?.clearance;
  return old===null||old===undefined||p.clearance>=Math.min(old,settings.clearance)-tidyLimits.clearanceTolerance;
 });
}
export function optimiseRunner(i,state,chains,settings=state.compact??compactDefaults){
 const r=state.runners[i],original=chains[i];if(!original?.length||r.locked||r.collectorDetached)return null;
 const reference=sampleChain(original,4),originalLength=length(original),baseline=clearance(chains,state),before=fabricationCost(r.pieces);
 let best={pieces:r.pieces,chain:original,cost:before,shape:{max:0,rms:0}};
 function accepted(chain){
  if(!inletJoint(i,state,chain[0],settings).valid||!envelope(chain,state,settings)||!selfClear(chain)||!validateRunner(chain,{maxDeviation:settings.maxDeviation,minStraight:0}).valid)return false;
  if(Math.abs(length(chain)-originalLength)>originalLength*tidyLimits.lengthFraction)return false;
  const error=orderedSplineError(reference,sampleChain(chain,4));
  return error.max<=tidyLimits.maxDeviation&&error.rms<=tidyLimits.rmsDeviation&&preservesClearance(i,state,chains,chain,baseline,settings);
 }
 for(let pass=0;pass<6;pass++){
  let improved=null;
  const candidates=proposals(best.pieces).sort((a,b)=>a.parts.length-b.parts.length);
  const seen=new Set();let attempts=0;
  for(const candidate of candidates){
   const key=JSON.stringify(candidate);if(seen.has(key))continue;seen.add(key);
   if(improved&&candidate.parts.length>improved.cost.pieces)break;
   if(attempts++>=80)break;
   const prospective=fabricationCost(candidate.parts);
   if(prospective.pieces>best.cost.pieces)continue;
   const solved=solvePieceClosure(i,state,candidate.parts,{lockedIndex:candidate.lock,settings,accept:accepted,seeds:4});
   if(!solved)continue;
   const cost=fabricationCost(solved.pieces),shape=orderedSplineError(reference,sampleChain(solved.chain,4));
   if(compare(cost,best.cost)<0&&(!improved||compare(cost,improved.cost)<0||compare(cost,improved.cost)===0&&shape.rms<improved.shape.rms))improved={...solved,cost,shape};
  }
  if(!improved)break;best=improved;
 }
 return compare(best.cost,before)<0?{...best,before}:null;
}
// Every input chain includes the normal first straight; UI materialises
// existing fitted routes before calling this worker. Unfitted paths are skipped.
export function optimisePaths(state,entries,settings=state.compact??compactDefaults,progress=()=>{},only=null){
 const trial=structuredClone(state),chains=entries.map((parts,i)=>{
  if(!parts?.length)return null;
  const r=trial.runners[i];r.stub=0;r.topology='pieces';r.pieces=parts;
  return buildPieceChain(i,trial);
 });
 const changes=[];
 for(let i=0;i<5;i++){
  const result=only===null||only===i?optimiseRunner(i,trial,chains,settings):null;
  if(result){chains[i]=result.chain;trial.runners[i].pieces=result.pieces;changes.push({i,pieces:result.pieces,before:result.before,after:result.cost,shape:result.shape});}
  progress(i+1,5);
 }
 return changes;
}

// Reconnect an open fabrication chain while considering nearby runners.
// All fixture positions remain fixed; existing overlaps may remain, but
// the repair should not materially worsen sampled clearances.
export function reconnectRouting(i,state,entries,settings=state.compact??compactDefaults){
 const trial=structuredClone(state),chains=entries.map((parts,j)=>{
  if(!parts?.length)return null;const r=trial.runners[j];r.stub=0;r.topology='pieces';r.pieces=parts;return buildPieceChain(j,trial);
 });
 const r=trial.runners[i],original=chains[i];if(!original?.length||r.locked)return null;
 const baseline=clearance(chains,trial),reference=sampleChain(original,4),zone=trial.mergeZone??0;
 const accept=c=>inletJoint(i,trial,c[0],settings).valid&&envelope(c,trial,settings)&&selfClear(c)&&validateRunner(c,{maxDeviation:settings.maxDeviation,minStraight:0}).valid&&preservesClearance(i,trial,chains,c,baseline,settings);
 const direct=reconnectPieces(i,trial,r.pieces,-1,settings);
 let result=direct&&accept(direct.chain)?direct:null;
 if(!result){
  const obstacles=chains.flatMap((chain,j)=>j!==i&&chain?.length?[{j,samples:samplesWithTail(chain,6)}]:[]);
  function gaps(chain){
   const p=samplesWithTail(chain,6);
   return obstacles.map(({samples:q})=>{let best=Infinity;
    for(let a=0;a<p.points.length;a++)for(let b=0;b<q.points.length;b++){
     if(zone&&p.tail[a]<=zone&&q.tail[b]<=zone)continue;
     const x=p.points[a],y=q.points[b],d=(x[0]-y[0])**2+(x[1]-y[1])**2+(x[2]-y[2])**2;best=Math.min(best,d);
    }
    return Math.sqrt(best)-OD;
   });
  }
  const floors=gaps(original).map(v=>Math.min(v,settings.clearance)-.15);
  result=solvePieceClosure(i,trial,r.pieces,{settings,accept,seeds:6,penalty:chain=>[...envelopeResidual(chain,trial,settings),...gaps(chain).map((gap,j)=>Math.max(0,floors[j]-gap)*2)]});
 }
 if(!result)return null;
 const next=[...chains];next[i]=result.chain;
 const pairs=clearance(next,trial).filter(p=>p.a===i||p.b===i);
 return {pieces:result.pieces,gap:result.gap,shape:orderedSplineError(reference,sampleChain(result.chain,4)),minClearance:Math.min(...pairs.map(p=>p.clearance??Infinity))};
}
