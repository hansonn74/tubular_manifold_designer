import test from 'node:test';
import assert from 'node:assert/strict';
import {makeState,source,socket,dist,CLR,STOCK_SWEEP,history} from '../src/geometry/manifold.mjs';
import {compactRoutes,compactDefaults,v12Trial} from '../src/geometry/compact.mjs';
import {buildPieceChain,encodePieces,newPiece} from '../src/geometry/pieces.mjs';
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
