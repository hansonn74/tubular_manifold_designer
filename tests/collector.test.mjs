import test from 'node:test';
import assert from 'node:assert/strict';
import {COLLECTOR_TYPES,collectorPreset,mouthWorld,localMouth,mouthClearance,mouthSpan,resizeMouths,t3Frame,bodyPoints,fixturePoints,collectorDepth,fixtureWithinEnvelope,withCollectorPreset,rotateLocal} from '../src/geometry/collector.mjs';
import {makeState,socket,source,dist,history,add} from '../src/geometry/manifold.mjs';
import {compactRoutes,compactDefaults,compareCollectors} from '../src/geometry/compact.mjs';
const near=(a,b)=>assert.ok(dist(a,b)<1e-6);
test('V10 socket coordinates and inclinations retain original source data',()=>{const pose={position:[0,0,0],rotation:[0,0,0]};for(let i=0;i<5;i++){const a=i*2*Math.PI/5,p=socket(i,pose);near(p.position,[46*Math.cos(a),46*Math.sin(a),42]);near(p.direction,[-Math.cos(a)*Math.SQRT1_2,-Math.sin(a)*Math.SQRT1_2,-Math.SQRT1_2]);}});
test('all presets have five distinct 48.3 mm mouths and unit direction vectors',()=>{for(const type of COLLECTOR_TYPES){const pose={position:[0,0,0],rotation:[10,20,30],collector:collectorPreset(type)};assert.ok(mouthClearance(pose)>=5);for(let i=0;i<5;i++)assert.ok(Math.abs(Math.hypot(...mouthWorld(i,pose).direction)-1)<1e-8);assert.ok(bodyPoints(pose).length>=8);}});
test('V12 and V13 reduce transverse fixture depth relative to V10',()=>{const s=makeState([0,270,70],[3,2,4,1,0],'v10'),original=collectorDepth(s);for(const type of ['v12','v13']){s.pose.collector=collectorPreset(type);assert.ok(collectorDepth(s)<original);}});
test('mouth dimensions and independent moves affect exact endpoint poses',()=>{const s=makeState([0,270,70],[3,2,4,1,0],'v10');s.pose.collector=collectorPreset('v12');resizeMouths(s.pose.collector,0,140);assert.ok(Math.abs(mouthSpan(s.pose)[0]-140)<1e-6);const p=s.pose.collector.ports[2];p.position=[12,34,56];p.tilt=30;p.azimuth=0;near(localMouth(2,s.pose).direction,[.5,0,-Math.sqrt(3)/2]);near(socket(2,s.pose).position,add(s.pose.position,[12,34,56]));assert.throws(()=>resizeMouths(collectorPreset('v10'),0,100));});
test('preset switch preserves T3 world mounting centroid and orientation',()=>{const s=makeState([0,270,70],[3,2,4,1,0],'v10');s.pose.rotation=[25,15,48];s.pose.collector=collectorPreset('v10');s.pose.collector.t3.offset=[10,-20,12];s.pose.collector.t3.rotation=[5,6,7];const p=s.pose,f=t3Frame(p),world=add(p.position,rotateLocal(f.position,p.rotation));for(const type of COLLECTOR_TYPES){const q=withCollectorPreset(p,type,{preserveT3:true}),g=t3Frame(q);near(add(q.position,rotateLocal(g.position,q.rotation)),world);near(g.rotation,f.rotation);}});
test('new collector ports constrain fitted route position and direction',()=>{const s=makeState([0,270,70],[3,2,4,1,0],'v10');s.pose.collector=collectorPreset('v12');const c=compactRoutes(0,s,compactDefaults)[0];assert.ok(c);near(c.chain[0].start,source(0,s).position);near(c.chain.at(-1).end,socket(s.runners[0].socket,s.pose).position);near(c.chain.at(-1).endTangent,socket(s.runners[0].socket,s.pose).direction);});
test('comparison respects complete fixture depth limit and never mutates input',async()=>{const s=makeState([0,270,70],[3,2,4,1,0],'v10'),before=JSON.stringify(s);const results=await compareCollectors(s,{...compactDefaults,maxDepth:100});assert.equal(results.length,COLLECTOR_TYPES.length);assert.ok(results.every(r=>!r.ok&&r.reason.includes('envelope')));assert.equal(JSON.stringify(s),before);});
test('collector parameters and T3 pose are undoable',()=>{const s=makeState([0,270,70],[3,2,4,1,0],'v10'),h=history(s);s.pose=withCollectorPreset(s.pose,'v13');s.pose.collector.ports[0].position[1]=12;s.pose.collector.t3.offset=[10,5,0];h.record(s);assert.equal(h.undo().pose.collector,undefined);assert.deepEqual(h.redo(),s);});
test('envelope handles very short nonzero arcs without numerical tangent failure',async()=>{const {elbow}=await import('../src/geometry/fabrication.mjs');const {envelope}=await import('../src/geometry/compact.mjs');assert.ok(envelope([elbow([0,35,0],[0,1,0],[1,0,0],57,0.00001)],makeState([0,270,70],[3,2,4,1,0],'v10'),compactDefaults));});
test('reproducible V12 trial fits all five routes, with sampled clearance and depth under 250 mm',async()=>{const {v12Trial,routeDepth}=await import('../src/geometry/compact.mjs');const {clearance}=await import('../src/geometry/manifold.mjs');const s=v12Trial(),chains=s.runners.map((r,i)=>compactRoutes(i,s,s.compact)[r.candidate]?.chain);assert.ok(chains.every(Boolean));assert.ok(Math.max(collectorDepth(s),...chains.map(c=>routeDepth(c,s)))<250);assert.ok(clearance(chains,s).every(p=>p.clearance>=5));});
test('V14 starts compact and parallel, with independent mouth poses and a shared outlet datum',async()=>{
 const {mergeRings,MERGE_OUTLET_RADIUS}=await import('../src/geometry/collector.mjs');
 const s=makeState([0,270,70],[3,2,4,1,0],'v10');s.pose.collector=collectorPreset('v14');
 assert.ok(mouthClearance(s.pose)>=5);assert.ok(s.pose.collector.ports.every(p=>p.tilt===0));
 for(let i=0;i<5;i++){const rings=mergeRings(i,s.pose),p=localMouth(i,s.pose);assert.ok(rings.flat().flat().every(Number.isFinite));for(const v of rings[0]){assert.ok(Math.abs(dist(v,p.position)-24.15)<1e-8);assert.ok(Math.abs(v[2]-p.position[2])<1e-8);}for(const v of rings.at(-1)){assert.ok(Math.abs(v[2])<1e-8);assert.ok(Math.abs(Math.hypot(v[0],v[1])-MERGE_OUTLET_RADIUS)<1e-8);}}
 const other=socket(1,s.pose);s.pose.collector.ports[0].position[0]-=15;s.pose.collector.ports[0].tilt=25;assert.deepEqual(socket(1,s.pose),other);assert.notEqual(socket(0,s.pose).direction[2],-1);
 const next=withCollectorPreset(s.pose,'v12');assert.deepEqual(next.position,s.pose.position);assert.deepEqual(next.rotation,s.pose.rotation);
});
test('unknown T3 orientation does not influence collector packaging',()=>{
 const s=makeState([0,270,70],[3,2,4,1,0],'v10');s.pose.collector=collectorPreset('v14');const before=collectorDepth(s),pts=fixturePoints(s.pose);
 s.pose.collector.t3.offset=[200,-300,450];s.pose.collector.t3.rotation=[90,36,28];s.pose.collector.t3.transition=150;
 assert.equal(collectorDepth(s),before);assert.deepEqual(fixturePoints(s.pose),pts);
});
test('free collector end moves independently and world lock survives fixture translation and rotation',async()=>{
 const {setEndMode,moveEndWorld,endMode,effectivePort,mouthWorld}=await import('../src/geometry/collector.mjs');
 let pose={position:[50,113,-82],rotation:[0,0,0],collector:collectorPreset('v14')};
 const other=mouthWorld(1,pose),before=mouthWorld(0,pose);pose=setEndMode(pose,0,'drag');assert.equal(endMode(0,pose),'drag');near(mouthWorld(0,pose).position,before.position);
 const target=[12,93,-42];pose=moveEndWorld(pose,0,target);near(mouthWorld(0,pose).position,target);assert.deepEqual(mouthWorld(1,pose),other);
 pose=setEndMode(pose,0,'fixed');const anchor=mouthWorld(0,pose);assert.throws(()=>moveEndWorld(pose,0,[0,0,0]));
 pose.position=[100,140,0];pose.rotation=[31,22,140];assert.deepEqual(mouthWorld(0,pose),anchor);
 pose=setEndMode(pose,0,'drag');near(mouthWorld(0,pose).position,anchor.position);near(mouthWorld(0,pose).direction,anchor.direction);
});
test('unlocking original V10 retains its inlet geometry but makes it an editable collector',async()=>{
 const {setEndMode,mouthWorld}=await import('../src/geometry/collector.mjs');
 const p={position:[10,20,30],rotation:[3,4,5]},before=Array.from({length:5},(_,i)=>mouthWorld(i,p)),q=setEndMode(p,2,'drag');
 assert.equal(q.collector.type,'v14');for(let i=0;i<5;i++){near(mouthWorld(i,q).position,before[i].position);near(mouthWorld(i,q).direction,before[i].direction);}
});
test('overlap exemption applies only when both samples are in the terminal merge zone',async()=>{
 const {clearance,samplesWithTail}=await import('../src/geometry/manifold.mjs');const {meetsClearance}=await import('../src/geometry/compact.mjs');const {straight}=await import('../src/geometry/fabrication.mjs');
 const s=makeState();s.runners.forEach(r=>r.stub=0);
 const a=[straight([0,0,0],[0,150,0])],b=[straight([100,0,0],[100,100,0]),straight([100,100,0],[5,150,0])];
 const x=samplesWithTail(a),y=samplesWithTail(b);assert.equal(meetsClearance(x.points,y.points,5),false);
 // A generous terminal zone permits the intended junction but not upstream parallel interference.
 s.mergeZone=100;assert.equal(meetsClearance(x.points,y.points,5,s.mergeZone,x.tail,y.tail),true);
 const p=clearance([a,b,null,null,null],s)[0];assert.ok(p.mergeClearance<0);assert.ok(p.clearance>=5);
 const c=[straight([5,0,0],[5,150,0])],z=samplesWithTail(c);assert.equal(meetsClearance(x.points,z.points,5,100,x.tail,z.tail),false);
 assert.ok(clearance([a,c,null,null,null],s)[0].clearance<0);
});
test('one radial inclination adjusts all five mouth directions without shifting centres or changing socket assignment',async()=>{
 const {radialInclination,commonRadialInclination,setEndMode}=await import('../src/geometry/collector.mjs');
 const s=makeState(),mapping=s.runners.map(r=>r.socket),p=collectorPreset('v10'),before=p.ports.map(q=>[...q.position]);
 radialInclination(p,17);assert.equal(p.type,'v14');assert.equal(commonRadialInclination(p),17);assert.deepEqual(p.ports.map(q=>q.position),before);s.pose.collector=p;
 for(let j=0;j<5;j++){const m=localMouth(j,s.pose);assert.ok(Math.abs(m.direction[2]+Math.cos(17*Math.PI/180))<1e-9);assert.ok(m.position[0]*m.direction[0]+m.position[1]*m.direction[1]<0);}
 assert.deepEqual(s.runners.map(r=>r.socket),mapping);radialInclination(p,0);for(let j=0;j<5;j++)near(localMouth(j,s.pose).direction,[0,0,-1]);
 const fixed=setEndMode(s.pose,1,'fixed');assert.throws(()=>radialInclination(fixed.collector,20),/Unlock/);
});
