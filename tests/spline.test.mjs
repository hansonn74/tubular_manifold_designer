import test from 'node:test';
import assert from 'node:assert/strict';
import {makeState,source,socket,dist,stubChain,history} from '../src/geometry/manifold.mjs';
import {splineControls,splinePoint,splineSamples,splineError,seedSpline,polylineLength} from '../src/geometry/spline.mjs';
import {bestSplineRoutes,compactRoutes,compactDefaults,envelope,maxJointDeviation} from '../src/geometry/compact.mjs';
import {selfClear} from '../src/geometry/topology.mjs';
import {exportAssembly,parseAssembly} from '../src/geometry/assembly_io.mjs';
const near=(a,b)=>assert.ok(dist(a,b)<1e-7);
const unit=v=>v.map(x=>x/Math.hypot(...v));
test('freehand spline interpolates handles and follows fixed endpoint tangents',()=>{
 const s=makeState(),r=s.runners[0],c=splineControls(0,s),a=source(0,s),b=socket(r.socket,s.pose);
 near(splinePoint(c,0),a.position);near(splinePoint(c,1),b.position);
 for(let j=0;j<3;j++)near(splinePoint(c,(j+1)/4),r.guides[j]);
 near(unit(c[0][1].map((x,k)=>x-c[0][0][k])),a.direction);near(unit(c.at(-1)[3].map((x,k)=>x-c.at(-1)[2][k])),b.direction);
 const before=splineSamples(0,s);r.guides[1][2]+=25;const after=splineSamples(0,s);assert.notDeepEqual(before,after);near(after[0],before[0]);near(after.at(-1),before.at(-1));
});
test('spline distance evaluates both shortcut and detour deviations',()=>{
 const a=[[0,0,0],[50,50,0],[100,0,0]],b=[[0,0,0],[100,0,0]];
 assert.equal(splineError(a,a).rms,0);assert.ok(splineError(a,b).max>=50);assert.deepEqual(splineError(a,b),splineError(b,a));
});
test('Best Fit ranks fixed 57 mm parts by whole-spline agreement and respects envelope',()=>{
 const s=makeState();s.compact={...compactDefaults};const seed=compactRoutes(0,s,s.compact)[0];assert.ok(seed);
 s.runners[0].guides=seedSpline(0,s,seed.chain);s.runners[0].topology='spline';const before=JSON.stringify(s),opts=bestSplineRoutes(0,s);
 assert.ok(opts.length);assert.equal(JSON.stringify(s),before);const len=polylineLength(splineSamples(0,s));assert.ok(opts[0].splineError.rms<10);
 for(let i=0;i<opts.length;i++){const c=opts[i];if(i)assert.ok(c.score>=opts[i-1].score);assert.ok(c.chain.every(p=>p.type==='straight'||p.radius===57&&p.sweep<=90+1e-7));assert.ok(envelope(c.chain,s,s.compact));assert.ok(selfClear([...stubChain(0,s),...c.chain]));assert.ok(maxJointDeviation(c.chain)<=10+1e-7);assert.ok(c.length<=Math.max(len*1.45,len+57)+1e-5);near(c.chain[0].start,source(0,s).position);near(c.chain.at(-1).end,socket(s.runners[0].socket,s.pose).position);}
 assert.equal(bestSplineRoutes(0,s,{...s.compact,maxDepth:10}).length,0);
});
test('unfitted and fitted spline edit state round trip, preserve original guides and undo',()=>{
 const s={...makeState(),compact:{...compactDefaults}},h=history(s);
 s.runners[0].topology='spline';s.runners[0].splineFitted=false;s.runners[0].guides=seedSpline(0,s,null);h.record(s);const unfitted=structuredClone(s);
 s.runners[0].splineFitted=true;h.record(s);
 const f=Array.from({length:5},()=>({options:[],chain:null,stale:false}));const d=JSON.parse(exportAssembly(s,f));assert.ok(d.diagnostics.runners[0].desiredSplineLength>0);assert.deepEqual(parseAssembly(JSON.stringify(d)).state,s);
 assert.deepEqual(h.undo(),unfitted);assert.equal(h.redo().runners[0].splineFitted,true);
});
