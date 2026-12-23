import {MAX_PIECES,materialisePieces,buildPieceChain} from './pieces.mjs';
// Versioned, data-only assembly interchange. Solver results are evidence, not inputs.
import {compactDefaults,inletJoint,flangeJoint,maxJointDeviation,routeDepth} from './compact.mjs';
import {COLLECTOR_TYPES,collectorPreset} from './collector.mjs';
import {clearance,guideError,stubChain,stubLength,OD,CLR,STOCK_SWEEP} from './manifold.mjs';
import {joint} from './fabrication.mjs';
import {splineSamples,polylineLength,MAX_SPLINE_SEGMENTS} from './spline.mjs';

export const ASSEMBLY_FORMAT='tubular_manifold_designer';
export const ASSEMBLY_VERSION=1;
export const MAX_FILE_BYTES=2*1024*1024;
const fail=path=>{throw new Error('Invalid assembly: '+path);};
function object(v,p){if(!v||typeof v!=='object'||Array.isArray(v))fail(p);return v;}
function num(v,p,min=-100000,max=100000){if(!Number.isFinite(v)||v<min||v>max)fail(p);return v;}
function integer(v,p,min,max){num(v,p,min,max);if(!Number.isInteger(v))fail(p);return v;}
function bool(v,p){if(typeof v!=='boolean')fail(p);return v;}
function array(v,p,n){if(!Array.isArray(v)||v.length!==n)fail(p);return v;}
const vec=(v,p)=>array(v,p,3).map((x,i)=>num(x,p+'.'+i));
function pose(v,p){object(v,p);return {position:vec(v.position,p+'.position'),rotation:vec(v.rotation,p+'.rotation')};}
function validateCollector(v,p){
 object(v,p);if(!COLLECTOR_TYPES.includes(v.type))fail(p+'.type');
 const ports=array(v.ports,p+'.ports',5).map((x,i)=>{const q=p+'.ports.'+i;object(x,q);const port={position:vec(x.position,q+'.position'),tilt:num(x.tilt,q+'.tilt',0,180),azimuth:num(x.azimuth,q+'.azimuth',-360,540)};
 if(x.endMode!==undefined){if(!['drag','fixed'].includes(x.endMode))fail(q+'.endMode');port.endMode=x.endMode;if(x.endMode==='fixed'){const a=object(x.anchor,q+'.anchor');port.anchor={position:vec(a.position,q+'.anchor.position'),direction:vec(a.direction,q+'.anchor.direction')};if(Math.abs(Math.hypot(...port.anchor.direction)-1)>1e-6)fail(q+'.anchor.direction');}}return port;});
 if(v.type==='v10'&&JSON.stringify(ports)!==JSON.stringify(collectorPreset('v10').ports))fail(p+'.ports (V10 mouths fixed)');
 const t=object(v.t3,p+'.t3');return {type:v.type,ports,t3:{offset:vec(t.offset,p+'.t3.offset'),rotation:vec(t.rotation,p+'.t3.rotation'),transition:num(t.transition,p+'.t3.transition',0,150)}};
}
export function validateState(v){
 object(v,'state');const headPose=pose(v.headPose,'headPose'),p=pose(v.pose,'pose');
 if(v.pose.collector!==undefined)p.collector=validateCollector(v.pose.collector,'pose.collector');
 const runners=array(v.runners,'runners',5).map((x,i)=>{const q='runners.'+i;object(x,q);const r={socket:integer(x.socket,q+'.socket',0,4),guides:array(x.guides,q+'.guides',3).map((g,j)=>vec(g,q+'.guides.'+j)),locked:bool(x.locked,q+'.locked'),candidate:integer(x.candidate,q+'.candidate',0,10000)};
 if(x.splineSegments!==undefined){
  if(!Array.isArray(x.splineSegments)||x.splineSegments.length<1||x.splineSegments.length>MAX_SPLINE_SEGMENTS)fail(q+'.splineSegments');
  r.splineSegments=x.splineSegments.map((seg,j)=>array(seg,q+'.splineSegments.'+j,4).map((pt,k)=>vec(pt,q+'.splineSegments.'+j+'.'+k)));
  for(let j=1;j<r.splineSegments.length;j++)if(Math.hypot(...r.splineSegments[j][0].map((v,k)=>v-r.splineSegments[j-1][3][k]))>1e-6)fail(q+'.splineSegments disconnected');
 }
 if(x.splineFitted!==undefined)r.splineFitted=bool(x.splineFitted,q+'.splineFitted');
 if(x.collectorDetached!==undefined)r.collectorDetached=bool(x.collectorDetached,q+'.collectorDetached');
 if(x.keepEndsConnected!==undefined)r.keepEndsConnected=bool(x.keepEndsConnected,q+'.keepEndsConnected');
 if(x.stub!==undefined)r.stub=num(x.stub,q+'.stub',0,100);
 if(x.topology!==undefined){if(!['direct','u_turn','loop','custom','spline','pieces'].includes(x.topology))fail(q+'.topology');r.topology=x.topology;}
 if(x.loop!==undefined&&x.loop!==null){
  r.loop={...pose(x.loop,q+'.loop'),span:num(x.loop.span,q+'.loop.span',0,250)};
  if(x.loop.rolls!==undefined){const a=x.loop.rolls,count=r.topology==='u_turn'?2:r.topology==='loop'?3:a?.length;
   if(count!==2&&count!==3)fail(q+'.loop.rolls');
   r.loop.rolls=array(a,q+'.loop.rolls',count).map((v,j)=>num(v,q+'.loop.rolls.'+j,-180,180));
  }
 }
 if(['u_turn','loop'].includes(r.topology)&&!r.loop)fail(q+'.loop required');
 if(x.pieces!==undefined){
  if(!Array.isArray(x.pieces)||x.pieces.length>MAX_PIECES)fail(q+'.pieces');
  r.pieces=x.pieces.map((x,j)=>{const p=q+'.pieces.'+j;object(x,p);if(!['straight','elbow'].includes(x.type))fail(p+'.type');
   const spec={type:x.type,mitre:num(x.mitre,p+'.mitre',0,10),mitreRoll:num(x.mitreRoll,p+'.mitreRoll',-180,180)};
   if(x.type==='straight'){spec.length=num(x.length,p+'.length',.000001,2000);if(x.roll!==undefined)spec.roll=num(x.roll,p+'.roll',-180,180);}
   else{spec.sweep=num(x.sweep,p+'.sweep',.000001,STOCK_SWEEP);spec.roll=num(x.roll,p+'.roll',-180,180);}
   return spec;
  });
 }
 if(r.collectorDetached&&r.topology!=='pieces')fail(q+'.collectorDetached requires pieces');
 if(r.topology==='pieces'&&!r.pieces)fail(q+'.pieces required');
 if(x.guideTolerance!==undefined)r.guideTolerance=num(x.guideTolerance,q+'.guideTolerance',1,50);
 return r;});
 if(new Set(runners.map(r=>r.socket)).size!==5)fail('duplicate sockets');
 const c=object(v.compact??compactDefaults,'compact'),compact={enabled:bool(c.enabled,'compact.enabled'),maxDeviation:num(c.maxDeviation,'compact.maxDeviation',0,10),clearance:num(c.clearance,'compact.clearance',0,30),maxDepth:num(c.maxDepth,'compact.maxDepth',0,2000),maxWidth:num(c.maxWidth,'compact.maxWidth',0,2000),maxHeight:num(c.maxHeight,'compact.maxHeight',0,2000)};
 return {pose:p,headPose,runners,compact,...(v.mergeZone===undefined?{}:{mergeZone:num(v.mergeZone,'mergeZone',0,200)})};
}
function validateView(v){
 if(v===undefined)return null;object(v,'view');const cam=object(v.camera,'view.camera');
 const camera={position:vec(cam.position,'camera.position'),target:vec(cam.target,'camera.target'),up:vec(cam.up,'camera.up')};
 if(Math.hypot(...camera.up)<1e-6||Math.hypot(...camera.position.map((x,i)=>x-camera.target[i]))<1e-6)fail('camera');
 return {selected:integer(v.selected,'view.selected',0,4),mouthSelected:integer(v.mouthSelected,'view.mouthSelected',0,4),isolate:bool(v.isolate,'view.isolate'),welds:bool(v.welds,'view.welds'),...(v.showMerge===undefined?{}:{showMerge:bool(v.showMerge,'view.showMerge')}),camera};
}
export function fitDiagnostics(state,fits){
 const runners=state.runners.map((r,i)=>{const f=fits[i],chain=f.chain,parts=[...stubChain(i,state),...(chain??(r.collectorDetached?buildPieceChain(i,state):[]))];return {runner:i,socket:r.socket,candidate:r.candidate,candidateCount:f.options.length,...(r.topology==='spline'?{desiredSplineLength:polylineLength(splineSamples(i,state))+stubLength(i,state),splineError:f.options[r.candidate]?.splineError??null}:{}),status:r.collectorDetached?'detached':f.stale?'previous_fit':chain?'fitted':'no_fit',length:chain?parts.reduce((s,p)=>s+p.length,0):null,stubLength:stubLength(i,state),guideError:chain?guideError(chain,r.guides):null,maxJointDeviation:chain?maxJointDeviation(chain,inletJoint(i,state,chain[0])):null,depth:chain?routeDepth(chain,state):null,parts:parts.map(({type,start,end,startTangent,endTangent,length,radius,sweep})=>({type,start,end,startTangent,endTangent,length,...(type==='elbow'?{radius,sweep}:{})})),headJoint:parts.length?flangeJoint(i,state,parts[0]):null,joints:parts.slice(1).map((p,j)=>joint(parts[j],p))};});
 return {runners,clearance:clearance(fits.map(f=>f.chain),state),fitted:runners.filter(r=>r.status==='fitted').length};
}
export function exportAssembly(state,fits,{view,assetLoaded=false,status={},recentAttempts=[]}={}){
 return JSON.stringify({format:ASSEMBLY_FORMAT,version:ASSEMBLY_VERSION,exportedAt:new Date().toISOString(),solverRevision:'phase_03_increment_18',units:{length:'mm',angle:'degrees'},tube:{od:OD,clr:CLR,stockSweep:STOCK_SWEEP},state:validateState(state),...(view?{view:validateView(view)}:{}),assets:{v10CollectorLoaded:assetLoaded},diagnostics:{...fitDiagnostics(state,fits),status},recentAttempts:recentAttempts.slice(-20)},null,2);
}
export function parseAssembly(text){
 if(typeof text!=='string'||text.length>MAX_FILE_BYTES)throw Error('Assembly file too large');
 let data;try{data=JSON.parse(text);}catch{throw Error('Invalid assembly JSON');}
 object(data,'file');if(data.format!==ASSEMBLY_FORMAT)throw Error('Not a manifold assembly file');
 if(data.version!==ASSEMBLY_VERSION)throw Error('Unsupported assembly version: '+String(data.version));
 const state=validateState(data.state);
 // Legacy explicit runners start after a separate inlet lead. Preserve
 // every weld and pose by folding that lead into the piece list on load.
 if(!['phase_03_increment_14','phase_03_increment_15','phase_03_increment_16','phase_03_increment_17','phase_03_increment_18'].includes(data.solverRevision))state.runners.forEach((r,i)=>{
  if(r.topology==='pieces'&&stubLength(i,state)>1e-7){r.pieces=materialisePieces(i,state);r.stub=0;r.candidate=0;}
 });
 return {state,view:validateView(data.view)};
}
