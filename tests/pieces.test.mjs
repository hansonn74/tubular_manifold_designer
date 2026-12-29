import test from 'node:test';
import assert from 'node:assert/strict';
import {makeState,source,socket,dist,CLR,STOCK_SWEEP,history,stubChain,stubLength} from '../src/geometry/manifold.mjs';
import {compactRoutes,compactDefaults,v12Trial,reconnectPieces,followMovedFixture,inletJoint,envelope} from '../src/geometry/compact.mjs';
import {buildPieceChain,encodePieces,materialisePieces,detachRunner,newPiece} from '../src/geometry/pieces.mjs';
import {collectorPreset} from '../src/geometry/collector.mjs';
import {exportAssembly,parseAssembly} from '../src/geometry/assembly_io.mjs';
const near=(a,b)=>assert.ok(dist(a,b)<1e-5);
test('adopting a fitted runner reproduces every stock piece, bend and joint',()=>{
 const s=v12Trial(),c=compactRoutes(0,s,s.compact)[s.runners[0].candidate];assert.ok(c);
 const parts=encodePieces(0,s,c.chain),rebuilt=buildPieceChain(0,s,parts);assert.equal(rebuilt.length,c.chain.length);
 for(let j=0;j<rebuilt.length;j++){near(rebuilt[j].start,c.chain[j].start);near(rebuilt[j].end,c.chain[j].end);near(rebuilt[j].startTangent,c.chain[j].startTangent);near(rebuilt[j].endTangent,c.chain[j].endTangent);}
 s.runners[0].topology='pieces';s.runners[0].pieces=parts;
 const opts=compactRoutes(0,s,s.compact);assert.ok(opts.length);assert.equal(opts[0].explicitCount,parts.length);near(opts[0].chain.at(-1).end,socket(s.runners[0].socket,s.pose).position);
});
test('insert, delete, resize and clock pieces propagate downstream; connector never changes explicit parts',()=>{
 const s=makeState(),r=s.runners[0],a=source(0,s);s.pose.collector=collectorPreset('v14');s.pose.collector.ports[r.socket]={position:[0,0,0],tilt:90,azimuth:90};s.pose.position=[a.position[0],a.position[1]+230,a.position[2]];
 r.topology='pieces';r.pieces=[{...newPiece(),length:50},{...newPiece(),length:70}];let chain=buildPieceChain(0,s);
 r.pieces[0].length=60;let resized=buildPieceChain(0,s);assert.ok(Math.abs(dist(chain[1].start,resized[1].start)-10)<1e-7);
 let options=compactRoutes(0,s,compactDefaults);assert.ok(options.length);assert.equal(options[0].explicitCount,2);near(options[0].chain[1].end,resized[1].end);near(options[0].chain.at(-1).end,s.pose.position);
 r.pieces.splice(1,0,{...newPiece('elbow'),sweep:STOCK_SWEEP/2,roll:60});let inserted=buildPieceChain(0,s);assert.equal(inserted.length,3);near(inserted[0].end,resized[0].end);assert.ok(dist(inserted[2].end,resized[1].end)>10);near(inserted[1].end,inserted[2].start);
 r.pieces.splice(1,1);near(buildPieceChain(0,s).at(-1).end,resized.at(-1).end);
 r.pieces[0].length=1000;assert.equal(compactRoutes(0,s,{...compactDefaults,maxDepth:300}).length,0);assert.equal(buildPieceChain(0,s)[0].length,1000);
});
test('piece chain save/load and undo preserve exact edit specifications; unsupported sweep rejected',()=>{
 const s={...makeState(),compact:{...compactDefaults}},h=history(s),r=s.runners[0];r.topology='pieces';r.pieces=[newPiece(),newPiece('elbow')];h.record(s);
 const f=Array.from({length:5},()=>({options:[],chain:null,stale:false})),loaded=parseAssembly(exportAssembly(s,f)).state;
 assert.deepEqual(loaded,s);assert.equal(h.undo().runners[0].topology,undefined);assert.deepEqual(h.redo(),s);
 r.pieces[1].sweep=90;assert.throws(()=>exportAssembly(s,f),/sweep/);
});

test('connected editing keeps selected length exact and closes at both fixtures',()=>{
 const s=makeState(),r=s.runners[0],a=source(0,s);
 s.pose.collector=collectorPreset('v14');s.pose.collector.ports[r.socket]={position:[0,0,0],tilt:90,azimuth:90};s.pose.position=[a.position[0],a.position[1]+120,a.position[2]];
 r.topology='pieces';r.pieces=[{...newPiece(),length:60},{...newPiece(),length:70}];
 const before=structuredClone(s),sol=reconnectPieces(0,s,r.pieces,0,compactDefaults);assert.ok(sol);
 assert.deepEqual(sol.pieces[0],r.pieces[0]);assert.ok(Math.abs(sol.pieces[1].length-60)<1e-6);
 near(sol.chain[0].start,a.position);near(sol.chain.at(-1).end,s.pose.position);near(sol.chain.at(-1).endTangent,socket(r.socket,s.pose).direction);
 assert.deepEqual(s,before);assert.equal(reconnectPieces(0,s,[r.pieces[0]],0,compactDefaults),null);
});
function legacyGreen(){
 const s=makeState();s.pose.position=[50.367139801453135, 112.9424019523824, -21.236648039288];s.pose.rotation=[0,0,25];s.pose.collector=collectorPreset('v15');
 s.compact={...compactDefaults,enabled:true};const r=s.runners[2];r.socket=1;r.topology='pieces';r.pieces=[{"type":"straight","mitre":0,"mitreRoll":0,"length":28.1},{"type":"elbow","mitre":5,"mitreRoll":-180,"sweep":47.480769065945225,"roll":-134},{"type":"straight","mitre":4.999999999999987,"mitreRoll":-5.245836029234752e-14,"length":83.98503168675646},{"type":"elbow","mitre":5.000000000000004,"mitreRoll":18.579481959537624,"sweep":76.02941961265796,"roll":86},{"type":"elbow","mitre":0,"mitreRoll":0,"sweep":76.02941961265796,"roll":17},{"type":"elbow","mitre":4.999999999999098,"mitreRoll":15.099131121736479,"sweep":49,"roll":9},{"type":"straight","mitre":4.999999999999997,"mitreRoll":1.7105987051852486e-14,"length":67.57001962283472}];
 return s;
}
test('green runner regression: close supplied open chain without changing selected bend or adding pieces',()=>{
 const s=legacyGreen(),r=s.runners[2];
 const target=socket(r.socket,s.pose),original=buildPieceChain(2,s);
 assert.ok(Math.abs(dist(original.at(-1).end,target.position)-23.141)<.01);
 for(const lockedIndex of [5,-1,0,6]){
  const sol=reconnectPieces(2,s,r.pieces,lockedIndex);assert.ok(sol);assert.equal(sol.pieces.length,r.pieces.length);
  if(lockedIndex>=0)assert.deepEqual(sol.pieces[lockedIndex],r.pieces[lockedIndex]);
  near(sol.chain[0].start,source(2,s).position);near(sol.chain.at(-1).end,target.position);near(sol.chain.at(-1).endTangent,target.direction);
  const trial=structuredClone(s);trial.runners[2].pieces=sol.pieces;const opts=compactRoutes(2,trial);assert.equal(opts[0].chain.length,r.pieces.length);
 }
});
test('keep ends preference survives assembly interchange, older files remain compatible',()=>{
 const s={...makeState(),compact:{...compactDefaults}},f=Array.from({length:5},()=>({options:[],chain:null,stale:false}));
 s.runners[0].keepEndsConnected=false;s.runners[1].keepEndsConnected=true;
 const result=parseAssembly(exportAssembly(s,f)).state;assert.deepEqual(result,s);
 s.runners[0].keepEndsConnected='false';assert.throws(()=>exportAssembly(s,f),/keepEndsConnected/);
});

test('legacy explicit head lead becomes editable piece 1 without moving any weld',()=>{
 const s=legacyGreen(),r=s.runners[2],before=[...stubChain(2,s),...buildPieceChain(2,s)];
 const f=Array.from({length:5},()=>({options:[],chain:null,stale:false}));
 const old=JSON.parse(exportAssembly(s,f));old.solverRevision='phase_03_increment_13';
 const migrated=parseAssembly(JSON.stringify(old)).state,runner=migrated.runners[2];
 assert.equal(stubLength(2,migrated),0);assert.equal(runner.pieces.length,r.pieces.length+1);
 assert.deepEqual(runner.pieces[0],{...newPiece(),length:22.5});
 const after=buildPieceChain(2,migrated);
 for(let i=0;i<before.length;i++){near(before[i].start,after[i].start);near(before[i].end,after[i].end);near(before[i].startTangent,after[i].startTangent);near(before[i].endTangent,after[i].endTangent);}
 const repaired=reconnectPieces(2,migrated,runner.pieces,6);assert.ok(repaired);runner.pieces=repaired.pieces;
 for(const length of [5,12,35]){
  const parts=structuredClone(runner.pieces);parts[0].length=length;
  const sol=reconnectPieces(2,migrated,parts,0);assert.ok(sol);assert.deepEqual(sol.pieces[0],parts[0]);
  near(sol.chain[0].start,source(2,migrated).position);near(sol.chain.at(-1).end,socket(runner.socket,migrated.pose).position);
  near(sol.chain.at(-1).endTangent,socket(runner.socket,migrated.pose).direction);
 }
 const removed=reconnectPieces(2,migrated,runner.pieces.slice(1));assert.ok(removed);assert.equal(removed.pieces.length,runner.pieces.length-1);
 near(removed.chain.at(-1).end,socket(runner.socket,migrated.pose).position);
 assert.deepEqual(parseAssembly(exportAssembly(migrated,f)).state,migrated);
});
test('adopting an automatic route includes its first straight, with no duplicate flange lead',()=>{
 const s=makeState([0,270,70],[3,2,4,1,0],'v10');const chain=compactRoutes(0,s,compactDefaults)[0].chain;
 const original=[...stubChain(0,s),...chain],parts=materialisePieces(0,s,chain);assert.equal(parts.length,original.length);
 const r=s.runners[0];r.stub=0;r.topology='pieces';r.pieces=parts;const rebuilt=buildPieceChain(0,s);
 for(let i=0;i<original.length;i++){near(rebuilt[i].start,original[i].start);near(rebuilt[i].end,original[i].end);}
 assert.equal(stubChain(0,s).length,0);assert.ok(compactRoutes(0,s,compactDefaults).length);
});

test('clocking a straight rotates all downstream geometry rigidly without changing the upstream pieces',()=>{
 const s=makeState(),r=s.runners[0];r.stub=0;r.topology='pieces';
 r.pieces=[{...newPiece(),length:40},{...newPiece(),length:50},{...newPiece('elbow'),sweep:65,roll:0},{...newPiece(),length:80},{...newPiece('elbow'),sweep:30,roll:20}];
 const a=buildPieceChain(0,s);r.pieces[1].roll=90;const b=buildPieceChain(0,s);
 const pivot=a[1].end;const rot=p=>{const [x,y,z]=p.map((v,j)=>v-pivot[j]);return [pivot[0]+z,pivot[1]+y,pivot[2]-x];};
 for(let j=0;j<2;j++){near(a[j].start,b[j].start);near(a[j].end,b[j].end);}
 for(let j=2;j<a.length;j++){near(rot(a[j].start),b[j].start);near(rot(a[j].end),b[j].end);assert.ok(Math.abs(a[j].length-b[j].length)<1e-7);}
 assert.deepEqual(materialisePieces(0,s,b),r.pieces);
});
test('detach preserves the complete route including a previously fitted downstream connector',()=>{
 const s=makeState(),r=s.runners[0],a=source(0,s);s.pose.collector=collectorPreset('v14');s.pose.collector.ports[r.socket]={position:[0,0,0],tilt:90,azimuth:90};s.pose.position=[a.position[0],a.position[1]+170,a.position[2]];
 r.topology='pieces';r.pieces=[{...newPiece(),length:40,roll:75},{...newPiece(),length:50}];
 const fitted=compactRoutes(0,s,compactDefaults)[0].chain;assert.ok(fitted.length>r.pieces.length);
 const original=[...stubChain(0,s),...fitted];const next=detachRunner(0,s,fitted);assert.ok(next.collectorDetached);assert.equal(next.pieces[1].roll,75);
 s.runners[0]=next;const detached=buildPieceChain(0,s);
 assert.equal(detached.length,original.length);for(let j=0;j<original.length;j++){near(detached[j].start,original[j].start);near(detached[j].end,original[j].end);}
 assert.deepEqual(compactRoutes(0,s,compactDefaults),[]);s.pose.position[1]+=20;assert.equal(followMovedFixture(0,s,compactDefaults),null);
 assert.deepEqual(buildPieceChain(0,s).map(x=>x.end),detached.map(x=>x.end));
 const sol=reconnectPieces(0,s,next.pieces,1,compactDefaults);assert.ok(sol);assert.equal(sol.pieces[1].roll,75);delete next.collectorDetached;next.pieces=sol.pieces;
 assert.ok(compactRoutes(0,s,compactDefaults).length);
});
test('moved collector recloses attached green runner, while explicit detached clock and state round-trip',()=>{
 const s=legacyGreen();const r=s.runners[2];const parts=materialisePieces(2,s);r.stub=0;r.pieces=parts;
 let sol=reconnectPieces(2,s,r.pieces,6);assert.ok(sol);r.pieces=sol.pieces;
 s.pose.position[1]+=5;sol=followMovedFixture(2,s);assert.ok(sol);r.pieces=sol.pieces;near(sol.chain.at(-1).end,socket(r.socket,s.pose).position);
 const open=detachRunner(2,s,sol.chain);s.runners[2]=open;open.pieces[0].roll=10;
 const geometry=buildPieceChain(2,s);s.pose.position[0]+=3;assert.equal(followMovedFixture(2,s),null);assert.deepEqual(buildPieceChain(2,s).map(x=>x.end),geometry.map(x=>x.end));
 assert.deepEqual(compactRoutes(2,s),[]);const f=Array.from({length:5},()=>({options:[],chain:null,stale:false}));
 const json=exportAssembly(s,f),loaded=parseAssembly(json).state;assert.deepEqual(loaded,s);
 assert.equal(JSON.parse(json).diagnostics.runners[2].status,'detached');
 assert.equal(JSON.parse(json).diagnostics.runners[2].parts.length,open.pieces.length);
 const closure=reconnectPieces(2,loaded,loaded.runners[2].pieces,0);assert.ok(closure);assert.equal(closure.pieces[0].roll,10);
 near(closure.chain.at(-1).end,socket(r.socket,s.pose).position);
 const h=history(s);delete s.runners[2].collectorDetached;h.record(s);assert.ok(h.undo().runners[2].collectorDetached);assert.equal(h.redo().runners[2].collectorDetached,undefined);
});

test('head flange accepts full 10 degree cut for either first-piece type at a rotated flange',()=>{
 for(const type of ['straight','elbow']){
  const s={...makeState(),compact:{...compactDefaults}},r=s.runners[0];
  s.headPose={position:[30,40,50],rotation:[15,-20,35]};r.stub=0;r.topology='pieces';
  r.pieces=[{...newPiece(type),mitre:10,mitreRoll:73,...(type==='elbow'?{roll:40,sweep:35}:{length:50})}];
  const chain=buildPieceChain(0,s),a=source(0,s),end=chain.at(-1);
  s.pose.collector.ports[r.socket]={...s.pose.collector.ports[r.socket],endMode:'fixed',anchor:{position:end.end,direction:end.endTangent}};
  const j=inletJoint(0,s,chain[0]);assert.ok(j.valid);assert.ok(Math.abs(j.deviation-10)<1e-6);assert.ok(Math.abs(j.mitreEach-10)<1e-6);near(j.planeNormal,a.direction);near(chain[0].start,a.position);
  assert.ok(envelope(chain,s,s.compact));assert.ok(compactRoutes(0,s).length);assert.ok(reconnectPieces(0,s,r.pieces,0));
  assert.equal(compactRoutes(0,s,{...s.compact,maxDeviation:9}).length,0);assert.equal(reconnectPieces(0,s,r.pieces,0,{...s.compact,maxDeviation:9}),null);
  const encoded=encodePieces(0,s,chain);assert.ok(Math.abs(encoded[0].mitre-10)<1e-6);near(buildPieceChain(0,s,encoded)[0].end,end.end);
  const f=Array.from({length:5},()=>({options:[],chain:null,stale:false}));assert.deepEqual(parseAssembly(exportAssembly(s,f)).state.runners[0].pieces,r.pieces);
 }
});
test('head joint remains fixed while reconnect adjusts downstream piece length',()=>{
 const s={...makeState(),compact:{...compactDefaults}},r=s.runners[0];
 r.stub=0;r.topology='pieces';r.pieces=[{...newPiece(),length:50,mitre:8,mitreRoll:90},{...newPiece(),length:80}];
 const final=buildPieceChain(0,s).at(-1);
 s.pose.collector.ports[r.socket]={...s.pose.collector.ports[r.socket],endMode:'fixed',anchor:{position:final.end,direction:final.endTangent}};
 r.pieces[0].length=60;
 const result=reconnectPieces(0,s,r.pieces,0);assert.ok(result);
 assert.deepEqual(result.pieces[0],r.pieces[0]);assert.ok(Math.abs(result.pieces[1].length-70)<1e-6);near(result.chain.at(-1).end,final.end);
});
