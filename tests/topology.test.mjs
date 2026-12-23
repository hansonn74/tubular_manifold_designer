import test from 'node:test';
import assert from 'node:assert/strict';
import {makeState,source,socket,stubLength,stubChain,dist,sampleChain,history,CLR,STOCK_SWEEP} from '../src/geometry/manifold.mjs';
import {fitCompactRoute,compactRoutes,compactDefaults,envelope,routeDepth} from '../src/geometry/compact.mjs';
import {loopSeed,loopTemplate,bridgeRoutes,selfClear,honoursGuides} from '../src/geometry/topology.mjs';
import {straight,validateRunner} from '../src/geometry/fabrication.mjs';
const near=(a,b)=>assert.ok(dist(a,b)<1e-5);
test('zero head stub preserves fixture pose and emits no degenerate straight',()=>{const s=makeState([0,270,70],[3,2,4,1,0],'v10');s.runners[0].stub=0;assert.equal(stubLength(0,s),0);near(source(0,s).position,[-182,0,0]);assert.deepEqual(stubChain(0,s),[]);});
test('Two- and three-stock bend bodies preserve exact stock radius and sweep with extension',()=>{for(const [type,count] of [['u_turn',2],['loop',3]]){const p={position:[10,70,10],rotation:[15,30,60],span:35},chain=loopTemplate(p,type);assert.equal(chain.filter(g=>g.type==='elbow').length,count);assert.ok(chain.filter(g=>g.type==='elbow').every(g=>g.radius===CLR&&g.sweep===STOCK_SWEEP));near(chain[0].start,p.position);assert.ok(validateRunner(chain,{minStraight:0,maxDeviation:.001}).valid);assert.ok(Math.abs(chain.filter(g=>g.type==='straight')[0].length-35)<1e-6);}});
test('bridge connects a perpendicular endpoint with split stock elbows',()=>{const a={position:[0,0,0],direction:[0,1,0]},b={position:[CLR,CLR,0],direction:[1,0,0]};const c=bridgeRoutes(a,b,compactDefaults,fitCompactRoute)[0];assert.ok(c);assert.equal(c.chain.length,2);near(c.chain.at(-1).end,b.position);near(c.chain.at(-1).endTangent,b.direction);});
test('explicit 180 degree loop retained at much tighter collector pose',()=>{const s=makeState([0,270,70],[3,2,4,1,0],'v10');s.pose.position[1]=190;s.runners[0].stub=0;s.runners[0].topology='u_turn';s.runners[0].loop={position:[-182,90,0],rotation:[180,0,90],span:0};const candidates=compactRoutes(0,s,compactDefaults);assert.ok(candidates.length);const body=loopTemplate(s.runners[0].loop,'u_turn');for(const c of candidates){assert.equal(c.loopCount,2);near(c.chain[c.loopStart].start,body[0].start);near(c.chain[c.loopStart+1].end,body[1].end);near(c.chain[0].start,source(0,s).position);near(c.chain.at(-1).end,socket(s.runners[0].socket,s.pose).position);near(c.chain.at(-1).endTangent,socket(s.runners[0].socket,s.pose).direction);assert.ok(selfClear(c.chain));}assert.ok(candidates.some(c=>routeDepth(c.chain,s)<200));});
test('explicit 270 degree loop retained at tighter collector pose',()=>{const s=makeState([0,270,70],[3,2,4,1,0],'v10');s.pose.position[1]=190;s.runners[0].stub=0;s.runners[0].topology='loop';s.runners[0].loop={position:[-284,57,0],rotation:[90,0,180],span:35};const candidates=compactRoutes(0,s,compactDefaults);assert.ok(candidates.length);assert.ok(candidates.every(c=>c.loopCount===4&&c.chain.slice(c.loopStart,c.loopStart+c.loopCount).filter(p=>p.type==='elbow').length===3));assert.ok(candidates.some(c=>routeDepth(c.chain,s)<200));});
test('required guides must be visited in order within tolerance',()=>{const c=[straight([0,0,0],[100,0,0])];assert.ok(honoursGuides(c,[[20,2,0],[80,2,0]],3));assert.equal(honoursGuides(c,[[80,0,0],[20,0,0]],3),false);assert.equal(honoursGuides(c,[[50,20,0]],3),false);});
test('invalid loop placement never silently falls back to direct',()=>{const s=makeState([0,270,70],[3,2,4,1,0],'v10');s.runners[0].topology='u_turn';s.runners[0].loop={position:[0,-500,0],rotation:[0,0,0],span:0};assert.deepEqual(compactRoutes(0,s,compactDefaults),[]);});
test('undo retains topology, anchor position, rotation and stub length',()=>{const s=makeState([0,270,70],[3,2,4,1,0],'v10'),h=history(s);s.runners[0].stub=0;s.runners[0].topology='loop';s.runners[0].loop=loopSeed(0,s,'loop',90,35);h.record(s);assert.equal(h.undo().runners[0].topology,undefined);assert.deepEqual(h.redo(),s);});

test('clocking each elbow produces a spatial loop without moving upstream bends or opening welds',()=>{
 const config={position:[0,0,0],rotation:[0,0,0],span:25},flat=loopTemplate(config,'loop');
 const tilted=loopTemplate({...config,rolls:[0,65,-40]},'loop');
 for(let j=0;j<2;j++){near(tilted[j].start,flat[j].start);near(tilted[j].end,flat[j].end);}
 assert.ok(Math.abs(tilted[2].end[2])>20);
 const lastOnly=loopTemplate({...config,rolls:[0,65,0]},'loop');
 near(lastOnly[2].end,tilted[2].end);assert.ok(dist(lastOnly.at(-1).end,tilted.at(-1).end)>10);
 assert.ok(tilted.filter(g=>g.type==='elbow').every(g=>g.radius===CLR&&g.sweep===STOCK_SWEEP));
 assert.ok(validateRunner(tilted,{minStraight:0,maxDeviation:.0001}).valid);
 for(let j=1;j<tilted.length;j++){near(tilted[j-1].end,tilted[j].start);near(tilted[j-1].endTangent,tilted[j].startTangent);}
 const zero=loopTemplate({...config,rolls:[0,0,0]},'loop');for(let j=0;j<flat.length;j++)near(zero[j].end,flat[j].end);
 assert.throws(()=>loopTemplate({...config,rolls:[0,20]},'loop'),/clocking/);
 assert.throws(()=>loopTemplate({...config,rolls:[0,181,0]},'loop'),/clocking/);
});
test('articulated return is preserved in fitted route, including its exact three-dimensional welds',()=>{
 const s=makeState([0,270,70],[3,2,4,1,0],'v10');s.pose.position[1]=190;s.runners[0].stub=0;s.runners[0].topology='u_turn';
 s.runners[0].loop={position:[-182,90,0],rotation:[180,0,90],span:0,rolls:[0,20]};
 const body=loopTemplate(s.runners[0].loop,'u_turn'),candidates=compactRoutes(0,s,compactDefaults);
 assert.ok(candidates.length);
 for(const c of candidates){assert.equal(c.loopCount,body.length);for(let j=0;j<body.length;j++){near(c.chain[c.loopStart+j].start,body[j].start);near(c.chain[c.loopStart+j].end,body[j].end);}near(c.chain.at(-1).end,socket(s.runners[0].socket,s.pose).position);assert.ok(selfClear(c.chain));}
});
