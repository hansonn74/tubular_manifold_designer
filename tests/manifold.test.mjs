import test from 'node:test';
import assert from 'node:assert/strict';
import {elbow,validateRunner} from '../src/geometry/fabrication.mjs';
import {makeState,fitRunner,source,socket,splitElbows,clearance,dist,rotate,history,changeSocket,OD,STUB,CLR,STOCK_SWEEP} from '../src/geometry/manifold.mjs';
const close=(a,b)=>assert.ok(dist(a,b)<1e-6,`${a} != ${b}`);
test('original five sockets on radius 46, height 42 with 45° incoming directions',()=>{for(let i=0;i<5;i++){const p=socket(i,{position:[0,0,0],rotation:[0,0,0]});assert.ok(Math.abs(Math.hypot(...p.position.slice(0,2))-46)<1e-8);assert.equal(p.position[2],42);assert.ok(Math.abs(p.direction[2]+Math.SQRT1_2)<1e-8);}});
test('collector rigid transformation preserves all intersocket distances and axes',()=>{const a={position:[0,0,0],rotation:[0,0,0]},b={position:[40,230,90],rotation:[20,15,-39]};for(let i=0;i<5;i++){const p=socket(i,a),q=socket(i,b);close(q.direction,rotate(p.direction,b.rotation));assert.ok(Math.abs(dist(p.position,socket((i+1)%5,a).position)-dist(q.position,socket((i+1)%5,b).position))<1e-6);}});
test('145° and 180° bends split without changing curve, end tangent or length',()=>{for(const sweep of [90,145,180]){const g=elbow([1,2,3],[1,0,0],[0,1,0],57,sweep),p=splitElbows([g]);assert.ok(p.every(x=>x.sweep<=STOCK_SWEEP+1e-7));close(p.at(-1).end,g.end);close(p.at(-1).endTangent,g.endTangent);assert.ok(Math.abs(p.reduce((s,x)=>s+x.length,0)-g.length)<1e-6);assert.equal(validateRunner(p).valid,true);}});
test('five initial routes meet socket and head poses with 5 mm sampled clearance',()=>{const s=makeState([0,270,70],[3,2,4,1,0],'v10');const candidates=[3,0,0,0,0],chains=s.runners.map((r,i)=>{const c=fitRunner(i,s)[candidates[i]];assert.ok(c);const a=source(i),b=socket(r.socket,s.pose);close(c.chain[0].start,a.position);close(c.chain[0].startTangent,a.direction);close(c.chain.at(-1).end,b.position);close(c.chain.at(-1).endTangent,b.direction);assert.ok(c.chain.every(p=>p.type==='straight'||p.sweep<=STOCK_SWEEP+1e-7));assert.ok(validateRunner(c.chain,{maxDeviation:.001,minStraight:9.999999,minRadius:OD/2}).valid);return c.chain;});assert.ok(clearance(chains).every(p=>p.clearance>=5));});
test('collector movement refits all five current poses',()=>{const s=makeState([0,270,70],[3,2,4,1,0],'v10');s.pose.position[1]+=30;s.pose.rotation[2]+=15;for(let i=0;i<5;i++){const c=fitRunner(i,s)[0];assert.ok(c);close(c.chain.at(-1).end,socket(s.runners[i].socket,s.pose).position);close(c.chain.at(-1).endTangent,socket(s.runners[i].socket,s.pose).direction);}});
test('socket remapping preserves assignment uniqueness; undo/redo restores all geometry',()=>{const s=makeState([0,270,70],[3,2,4,1,0],'v10'),h=history(s),initial=structuredClone(s);changeSocket(s,0,s.runners[1].socket);assert.equal(new Set(s.runners.map(r=>r.socket)).size,5);s.pose.rotation[0]=25;s.runners[1].guides[0][2]=200;s.runners[1].locked=true;h.record(s);assert.deepEqual(h.undo(),initial);assert.deepEqual(h.redo(),s);});
test('sampled interference reports overlap',()=>{const s=makeState([0,270,70],[3,2,4,1,0],'v10'),c=fitRunner(0,s)[0].chain;assert.ok(clearance([c,c,null,null,null])[0].clearance<0);});
test('head flange freehand translation and rotation refit all five start poses',()=>{const s=makeState([0,270,70],[3,2,4,1,0],'v10');s.headPose.position=[12,-25,8];s.headPose.rotation=[4,8,3];for(let i=0;i<5;i++){const c=fitRunner(i,s)[0];assert.ok(c);const a=source(i,s);close(c.chain[0].start,a.position);close(c.chain[0].startTangent,a.direction);close(c.chain.at(-1).end,socket(s.runners[i].socket,s.pose).position);}});

test('new assembly collector defaults to the saved user outlet datum, independently per model',()=>{
 const s=makeState(),t=makeState();
 assert.deepEqual(s.pose.position,[50.367139801453135,112.9424019523824,-81.68530638283204]);
 assert.deepEqual(s.pose.rotation,[0,0,0]);
 s.pose.position[0]=0;assert.equal(t.pose.position[0],50.367139801453135);
});

test('new assembly preserves the user-selected colour-to-socket layout without copying splines',()=>{
 const s=makeState(),t=makeState();assert.deepEqual(s.runners.map(r=>r.socket),[2,3,1,4,0]);
 assert.ok(s.runners.every(r=>!r.topology&&!r.splineSegments&&!r.splineFitted&&!r.locked));
 changeSocket(s,0,0);assert.deepEqual(t.runners.map(r=>r.socket),[2,3,1,4,0]);
});

test('new collector has five equally spaced 15-degree branches with nominal 100 mm axial length',()=>{
 const s=makeState(),t=makeState(),spec=s.pose.collector;
 assert.equal(spec.type,'v15');
 for(let i=0;i<5;i++){
  const p=spec.ports[i],a=i*72*Math.PI/180,world=socket(i,s.pose);
  assert.equal(p.tilt,15);close(p.position,[46*Math.cos(a),46*Math.sin(a),100*Math.cos(Math.PI/12)]);
  close(world.direction,[-Math.cos(a)*Math.sin(Math.PI/12),-Math.sin(a)*Math.sin(Math.PI/12),-Math.cos(Math.PI/12)]);
  assert.ok(Math.abs(p.position[2]/-world.direction[2]-100)<1e-8);
 }
 spec.ports[0].position[2]=0;assert.ok(t.pose.collector.ports[0].position[2]>96);
 assert.deepEqual(t.runners.map(r=>r.socket),[2,3,1,4,0]);
 assert.ok(t.runners.every(r=>r.stub===undefined));
});

test('measured inner and outer linear chords reproduce stock elbow geometry',()=>{
 const a=STOCK_SWEEP*Math.PI/360;
 assert.ok(Math.abs(2*(CLR+OD/2)*Math.sin(a)-106)<1e-8);
 assert.ok(Math.abs(2*(CLR-OD/2)*Math.sin(a)-45)<1e-8);
 assert.ok(STOCK_SWEEP>78&&STOCK_SWEEP<79);
 const parts=splitElbows([elbow([0,0,0],[1,0,0],[0,1,0],CLR,2*STOCK_SWEEP)]);
 assert.equal(parts.length,2);assert.ok(parts.every(p=>Math.abs(p.sweep-STOCK_SWEEP)<1e-7));
});
