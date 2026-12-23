import test from 'node:test';
import assert from 'node:assert/strict';
import {makeState,history} from '../src/geometry/manifold.mjs';
import {compactDefaults,compactRoutes,v12Trial} from '../src/geometry/compact.mjs';
import {collectorPreset} from '../src/geometry/collector.mjs';
import {loopSeed} from '../src/geometry/topology.mjs';
import {exportAssembly,parseAssembly,validateState,MAX_FILE_BYTES} from '../src/geometry/assembly_io.mjs';
const empty=()=>Array.from({length:5},()=>({options:[],chain:null,stale:false}));
const state=()=>({...makeState(),compact:{...compactDefaults}});
const view={selected:3,mouthSelected:2,isolate:true,welds:false,showMerge:false,camera:{position:[480,-560,470],target:[0,135,50],up:[0,0,1]}};
test('round trip all editable assembly fields, camera and zero-fit layout',()=>{
 const s=v12Trial();s.headPose={position:[10,-20,33],rotation:[1,2,3]};s.pose.collector.ports[2].position=[12,15,23];s.pose.collector.ports[2].tilt=8;s.pose.collector.t3={offset:[4,5,6],rotation:[6,9,12],transition:7};s.compact.maxDepth=180;s.compact.maxDeviation=8;
 Object.assign(s.runners[0],{locked:true,topology:'u_turn',loop:loopSeed(0,s,'u_turn',30,13),guideTolerance:4});
 s.runners[1].topology='custom';s.runners[1].guides[0]=[3,5,7];
 const json=exportAssembly(s,empty(),{view,status:{compact:'No compatible fit'},recentAttempts:Array.from({length:25},(_,i)=>({i}))}),p=JSON.parse(json),loaded=parseAssembly(json);
 assert.deepEqual(loaded.state,s);assert.deepEqual(loaded.view,view);assert.equal(p.diagnostics.fitted,0);assert.ok(p.diagnostics.runners.every(r=>r.status==='no_fit'));assert.equal(p.recentAttempts.length,20);assert.equal(p.diagnostics.status.compact,'No compatible fit');
});
test('all collector presets round trip including original fixed geometry',()=>{for(const type of ['v10','v11','v12','v13','v14','v15']){const s=state();s.pose.collector=collectorPreset(type);assert.deepEqual(parseAssembly(exportAssembly(s,empty())).state,s);}});
test('actual selected V12 candidate reproduced with serialisable fabrication data',()=>{
 const s=v12Trial(),options=compactRoutes(0,s,s.compact),chain=options[s.runners[0].candidate].chain,f=empty();f[0]={options,chain,stale:false};f[1]={options:[],chain,stale:true};
 const json=exportAssembly(s,f),data=JSON.parse(json),loaded=parseAssembly(json).state,again=compactRoutes(0,loaded,loaded.compact)[loaded.runners[0].candidate].chain;
 assert.deepEqual(again.map(p=>p.end),chain.map(p=>p.end));assert.equal(data.diagnostics.fitted,1);assert.equal(data.diagnostics.runners[1].status,'previous_fit');assert.ok(data.diagnostics.runners[0].parts.some(p=>p.type==='elbow'&&Math.abs(p.radius-59.7811475409836)<1e-8));assert.ok(data.diagnostics.runners[0].parts.every(p=>!('point' in p)));
});
test('rejects corrupted and unsupported files, duplicate sockets, nonfinite or missing geometry',()=>{
 const good=JSON.parse(exportAssembly(state(),empty(),{view}));
 for(const mutate of [d=>d.version=2,d=>d.format='other',d=>d.state.runners[1].socket=d.state.runners[0].socket,d=>d.state.pose.position=[0,1],d=>d.state.runners[0].guides[0][1]=null,d=>d.state.compact.maxDeviation=11,d=>d.state.runners[0].topology='loop',d=>d.view.camera.up=[0,0,0],d=>{d.state.pose.collector=collectorPreset('v10');d.state.pose.collector.ports[0].position[0]+=1;}]){const d=structuredClone(good);mutate(d);assert.throws(()=>parseAssembly(JSON.stringify(d)));}
 assert.throws(()=>parseAssembly('{'));assert.throws(()=>parseAssembly(' '.repeat(MAX_FILE_BYTES+1)));
});
test('diagnostics and unexpected properties are not solver inputs; imported state is undoable',()=>{
 const original=state(),d=JSON.parse(exportAssembly(v12Trial(),empty()));d.state.runners[0].unexpected='<script>';d.diagnostics={runners:[{chain:'garbage'}]};
 const loaded=parseAssembly(JSON.stringify(d)).state;assert.deepEqual(loaded,v12Trial());assert.ok(!('unexpected' in loaded.runners[0]));
 const h=history(original);h.record(loaded);assert.deepEqual(h.undo(),original);assert.deepEqual(h.redo(),loaded);
});
test('free and world-fixed collector ends and allowance zone survive JSON interchange',async()=>{
 const {setEndMode,moveEndWorld,mouthWorld}=await import('../src/geometry/collector.mjs');
 const s=state();s.pose=setEndMode(s.pose,0,'drag');s.pose=moveEndWorld(s.pose,0,[10,100,-30]);s.pose=setEndMode(s.pose,0,'fixed');s.pose=setEndMode(s.pose,1,'drag');s.mergeZone=75;
 const loaded=parseAssembly(exportAssembly(s,empty())).state;assert.deepEqual(loaded,s);loaded.pose.position[0]+=100;assert.deepEqual(mouthWorld(0,loaded.pose),mouthWorld(0,s.pose));
});

test('articulated loop clocking survives JSON round trip and undo; legacy loops need no clock fields',()=>{
 const s=state(),r=s.runners[0];r.topology='loop';r.loop=loopSeed(0,s,'loop',45,35);const before=structuredClone(s),h=history(s);
 r.loop.rolls=[0,60,-25];h.record(s);
 assert.deepEqual(parseAssembly(exportAssembly(s,empty())).state,s);assert.deepEqual(h.undo(),before);assert.deepEqual(h.redo(),s);
 assert.deepEqual(parseAssembly(exportAssembly(before,empty())).state,before);
 for(const rolls of [[0,15],[0,0,181],[0,'20',0]]){const bad=structuredClone(s);bad.runners[0].loop.rolls=rolls;assert.throws(()=>exportAssembly(bad,empty()),/rolls/);}
});
