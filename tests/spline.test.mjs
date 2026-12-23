import test from 'node:test';
import assert from 'node:assert/strict';
import {makeState,source,socket,dist,stubChain,history,CLR,STOCK_SWEEP} from '../src/geometry/manifold.mjs';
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
test('Best Fit ranks measured stock parts by whole-spline agreement and respects envelope',()=>{
 const s=makeState();s.compact={...compactDefaults};const seed=compactRoutes(0,s,s.compact)[0];assert.ok(seed);
 s.runners[0].guides=seedSpline(0,s,seed.chain);s.runners[0].topology='spline';const before=JSON.stringify(s),opts=bestSplineRoutes(0,s);
 assert.ok(opts.length);assert.equal(JSON.stringify(s),before);const len=polylineLength(splineSamples(0,s));assert.ok(opts[0].splineError.rms<10);
 for(let i=0;i<opts.length;i++){const c=opts[i];if(i)assert.ok(c.score>=opts[i-1].score);assert.ok(c.chain.every(p=>p.type==='straight'||p.radius===CLR&&p.sweep<=STOCK_SWEEP+1e-7));assert.ok(envelope(c.chain,s,s.compact));assert.ok(selfClear([...stubChain(0,s),...c.chain]));assert.ok(maxJointDeviation(c.chain)<=10+1e-7);assert.ok(c.length<=Math.max(len*1.45,len+57)+1e-5);near(c.chain[0].start,source(0,s).position);near(c.chain.at(-1).end,socket(s.runners[0].socket,s.pose).position);}
 assert.equal(bestSplineRoutes(0,s,{...s.compact,maxDepth:10}).length,0);
});
test('unfitted and fitted spline edit state round trip, preserve original guides and undo',()=>{
 const s={...makeState(),compact:{...compactDefaults}},h=history(s);
 s.runners[0].topology='spline';s.runners[0].splineFitted=false;s.runners[0].guides=seedSpline(0,s,null);h.record(s);const unfitted=structuredClone(s);
 s.runners[0].splineFitted=true;h.record(s);
 const f=Array.from({length:5},()=>({options:[],chain:null,stale:false}));const d=JSON.parse(exportAssembly(s,f));assert.ok(d.diagnostics.runners[0].desiredSplineLength>0);assert.deepEqual(parseAssembly(JSON.stringify(d)).state,s);
 assert.deepEqual(h.undo(),unfitted);assert.equal(h.redo().runners[0].splineFitted,true);
});
test('arbitrary tube grab splits cubic exactly before movement, with fixed end tangents',async()=>{
 const {grabSpline,nearestSplinePoint,pullSpline,moveSplineKnot,splitSplineSegment}=await import('../src/geometry/spline.mjs');
 const s=makeState(),controls=splineControls(0,s),seg=controls[1],t=.42,target=splinePoint([seg],t);
 const hit=nearestSplinePoint(controls,target);assert.equal(hit.segment,1);assert.ok(dist(hit.point,target)<.1);
 const grab=grabSpline(controls,{segment:1,t,point:target});
 assert.equal(grab.controls.length,controls.length+1);assert.deepEqual(grab.controls[0],controls[0]);
 for(let i=0;i<=20;i++){const u=i/20;const actual=u<t?splinePoint([grab.controls[1]],u/t):splinePoint([grab.controls[2]],(u-t)/(1-t));near(actual,splinePoint([seg],u));}
 const delta=[12,6,-18],p=grab.controls[grab.knot-1][3],moved=pullSpline(grab.controls,grab.knot,delta),precise=moveSplineKnot(grab.controls,grab.knot,delta);
 near(moved[grab.knot-1][3],p.map((x,i)=>x+delta[i]));assert.deepEqual(moved[0].slice(0,2),controls[0].slice(0,2));assert.deepEqual(moved.at(-1).slice(2),controls.at(-1).slice(2));
 assert.deepEqual(precise[0],grab.controls[0]);for(let i=1;i<moved.length;i++)near(moved[i-1][3],moved[i][0]);
 assert.throws(()=>moveSplineKnot(controls,0,delta));
});
test('grabbed spline shape survives save/load and fixture changes maintain endpoints',async()=>{
 const {grabSpline,pullSpline,splineGuideSummary,seedSplineSegments}=await import('../src/geometry/spline.mjs');
 const s={...makeState(),compact:{...compactDefaults}},r=s.runners[0],c=compactRoutes(0,s,s.compact)[0];assert.ok(c);
 const path=seedSplineSegments(0,s,c.chain);assert.equal(path.length,c.chain.length);
 for(let j=0;j<path.length;j++)for(let k=0;k<=10;k++){const t=k/10,part=c.chain[j],q=part.type==='elbow'?part.point(t):part.start.map((x,i)=>x+(part.end[i]-x)*t);assert.ok(dist(splinePoint([path[j]],t),q)<.6);}
 const target=splinePoint([path[0]],.5),grab=grabSpline(path,{segment:0,t:.5,point:target});
 Object.assign(r,{topology:'spline',splineFitted:false,splineSegments:pullSpline(grab.controls,grab.knot,[0,10,5])});r.guides=splineGuideSummary(r.splineSegments);
 const empty=Array.from({length:5},()=>({options:[],chain:null,stale:false}));
 const loaded=parseAssembly(exportAssembly(s,empty)).state;assert.deepEqual(loaded,s);assert.deepEqual(splineSamples(0,loaded),splineSamples(0,s));
 loaded.pose.position[1]+=10;const shifted=splineControls(0,loaded);near(shifted.at(-1)[3],socket(r.socket,loaded.pose).position);near(shifted[0][0],source(0,loaded).position);
 loaded.runners[0].splineSegments[1][0][0]+=1;assert.throws(()=>exportAssembly(loaded,empty),/disconnected/);
});

test('Best Fit preserves a deliberate 270-degree sweep rather than flattening to a shortcut',async()=>{
 const {straight,elbow}=await import('../src/geometry/fabrication.mjs');
 const {seedSplineSegments,orderedSplineError,splineFitPolicy,splineGuideSummary}=await import('../src/geometry/spline.mjs');
 const {collectorPreset}=await import('../src/geometry/collector.mjs');
 const {add,sampleChain}=await import('../src/geometry/manifold.mjs');
 const s={...makeState(),compact:{...compactDefaults}},r=s.runners[0],a=source(0,s),parts=[straight(a.position,add(a.position,a.direction,110))];
 let p=parts[0].end,t=a.direction,n=[1,0,0];
 for(let j=0;j<3;j++){const g=elbow(p,t,n,CLR,90);parts.push(g);p=g.end;n=t.map(x=>-x);t=g.endTangent;}
 parts.push(straight(p,add(p,t,5)));
 s.pose.collector=collectorPreset('v14');const port=s.pose.collector.ports[r.socket];port.position=[0,0,0];port.tilt=90;port.azimuth=180;s.pose.position=parts.at(-1).end;
 r.splineSegments=seedSplineSegments(0,s,parts);r.guides=splineGuideSummary(r.splineSegments);r.topology='spline';
 const opts=bestSplineRoutes(0,s);assert.ok(opts.length,'exact three-quarter sweep must fit');
 assert.ok(opts[0].chain.filter(g=>g.type==='elbow').reduce((sum,g)=>sum+g.sweep,0)>260);
 assert.ok(opts[0].splineError.rms<1);assert.ok(opts[0].orderedError.max<1);
 const len=polylineLength(splineSamples(0,s));assert.ok(opts.every(c=>c.length>=len*.8&&c.orderedError.max<=40));
 assert.equal(splineFitPolicy(0,s).accept([straight(a.position,parts.at(-1).end)]),false);
 // Same spatial curve in reverse order is not an acceptable fit.
 const pts=sampleChain(parts,5);assert.ok(orderedSplineError(pts,[...pts].reverse()).max>40);
});
test('Best Fit approximates an oversized freehand 270-degree sweep with stock bends',async()=>{
 const {straight,elbow}=await import('../src/geometry/fabrication.mjs');
 const {seedSplineSegments,orderedSplineError,splineFitPolicy,splineGuideSummary}=await import('../src/geometry/spline.mjs');
 const {collectorPreset}=await import('../src/geometry/collector.mjs');
 const {add,sampleChain}=await import('../src/geometry/manifold.mjs');
 const s={...makeState(),compact:{...compactDefaults}},r=s.runners[0],a=source(0,s),parts=[straight(a.position,add(a.position,a.direction,110))];
 let p=parts[0].end,t=a.direction,n=[1,0,0];
 for(let j=0;j<3;j++){const g=elbow(p,t,n,75,90);parts.push(g);p=g.end;n=t.map(x=>-x);t=g.endTangent;}
 parts.push(straight(p,add(p,t,5)));
 s.pose.collector=collectorPreset('v14');const port=s.pose.collector.ports[r.socket];port.position=[0,0,0];port.tilt=90;port.azimuth=180;s.pose.position=parts.at(-1).end;
 r.splineSegments=seedSplineSegments(0,s,parts);r.guides=splineGuideSummary(r.splineSegments);r.topology='spline';
 const opts=bestSplineRoutes(0,s);assert.ok(opts.length,'oversized three-quarter sweep must fit');
 assert.ok(opts[0].chain.filter(g=>g.type==='elbow').reduce((sum,g)=>sum+g.sweep,0)>230);
 assert.ok(opts[0].splineError.rms<15);assert.ok(opts[0].chain.every(g=>g.type==='straight'||g.radius===CLR));

});
test('converting an unfitted articulated loop to spline keeps the entire spatial loop ghost',async()=>{
 const {seedSplineSegments}=await import('../src/geometry/spline.mjs');
 const {loopSeed,loopTemplate}=await import('../src/geometry/topology.mjs');
 const s=makeState(),r=s.runners[0];r.topology='loop';r.loop=loopSeed(0,s,'loop',45,35,15,1,true);r.loop.rolls=[0,55,-35];
 const body=loopTemplate(r.loop,'loop'),c=seedSplineSegments(0,s,null);
 assert.equal(c.length,body.length+2);
 near(c[0][0],source(0,s).position);near(c.at(-1)[3],socket(r.socket,s.pose).position);
 for(let j=0;j<body.length;j++){near(c[j+1][0],body[j].start);near(c[j+1][3],body[j].end);}
});

test('flexible drag distributes movement and limits concertina deformation while fixing ends',async()=>{
 const {prepareTubeDrag,bendTubeDrag}=await import('../src/geometry/spline.mjs');
 const controls=Array.from({length:6},(_,i)=>Array.from({length:4},(_,j)=>[60*i+20*j,0,0]));
 const d=prepareTubeDrag(controls,3),soft=bendTubeDrag(d,[0,20,0]),fold=bendTubeDrag(d,[-180,0,0]);
 assert.equal(soft.fraction,1);assert.ok(soft.controls[1][3][1]>0);assert.ok(soft.controls[2][3][1]>soft.controls[1][3][1]);
 assert.deepEqual(soft.controls[0].slice(0,2),controls[0].slice(0,2));assert.deepEqual(soft.controls.at(-1).slice(2),controls.at(-1).slice(2));
 assert.ok(fold.fraction<.5);assert.ok(fold.controls.every((c,i)=>c[3][0]-c[0][0]>=42-1e-6));
 const precise=bendTubeDrag(prepareTubeDrag(controls,3,{precise:true}),[0,200,0]);assert.ok(precise.fraction<1);
 for(const result of [soft,fold,precise])for(let j=1;j<result.controls.length;j++)near(result.controls[j-1][3],result.controls[j][0]);
});

test('changing the head stub translates the attached section and leaves the collector end fixed',async()=>{
 const {shiftSplineStart}=await import('../src/geometry/spline.mjs');
 const c=Array.from({length:5},(_,i)=>Array.from({length:4},(_,j)=>[0,60*i+20*j,0]));
 const m=shiftSplineStart(c,[0,-20,0]);
 assert.deepEqual(m[0],c[0].map(p=>[p[0],p[1]-20,p[2]]));
 assert.deepEqual(m.at(-1).slice(2),c.at(-1).slice(2));
 for(let j=1;j<m.length;j++)near(m[j-1][3],m[j][0]);
 assert.ok(m[2][0][1]<c[2][0][1]);assert.ok(m[2][0][1]>c[2][0][1]-20);
});

test('exported green hose can be shortened and twisted upward without moving either endpoint',async()=>{
 const {prepareTubeDrag,bendTubeDrag,shortenHose,twistHose}=await import('../src/geometry/spline.mjs');
 const s=makeState();s.pose={"position":[60.59312070161661,112.9424019523824,-40.05203094372777],"rotation":[0,0,25],"collector":{"type":"v15","ports":[{"position":[46,0,96.59258262890683],"tilt":15,"azimuth":180},{"position":[14.214781741247581,43.74859974957706,96.59258262890683],"tilt":14.999999999999996,"azimuth":-108.00000000000001,"endMode":"fixed","anchor":{"position":[44.76115000481635,158.5995249278832,75.35593458961883],"direction":[0.03154210708739141,-0.2568898471879887,-0.9659258262890683]}},{"position":[-37.21478174124758,27.03812160545377,96.59258262890683],"tilt":15,"azimuth":324},{"position":[-37.214781741247585,-27.03812160545376,96.59258262890683],"tilt":15,"azimuth":396},{"position":[14.214781741247572,-43.74859974957707,96.59258262890683],"tilt":15,"azimuth":468}],"t3":{"offset":[0,0,0],"rotation":[0,0,0],"transition":0}}};s.headPose={"position":[0,0,0],"rotation":[0,0,0]};const r=s.runners[2];r.socket=1;r.stub=0;r.topology='spline';r.splineSegments=[[[0,0,0],[0,12.609344702033475,0],[-26.97322587797541,58.28614744879195,-9.94086302740808],[-56.563028748419995,94.35381392350217,-12.002183439733692]],[[-56.563028748419995,94.35381392350217,-12.002183439733686],[-59.29493388816205,97.40679705340233,-12.470172664042366],[-62.04295536855518,100.38735453979771,-12.854397633377157],[-64.78683527155755,103.26985384409743,-13.131667021842238]],[[-64.78683527155755,103.26985384409743,-13.131667021842238],[-73.28730482321167,112.11306353885395,-14.09783637981994],[-81.76208449985202,120.0691177222031,-14.033436180558976],[-89.60333252350968,126.40525588187884,-12.211905855784572]],[[-89.60333252350968,126.40525588187884,-12.211905855784572],[-95.22871469571025,131.69997526843085,-11.524682756051769],[-100.56116909739376,136.16836704972263,-9.908980802492907],[-105.39172956577492,139.4508870888477,-7.023529448289251]],[[-105.39172956577492,139.4508870888477,-7.023529448289251],[-109.53858354434998,142.595150955362,-4.782991497265377],[-113.90411610381742,144.81877218415417,-2.0394782932403683],[-118.37115454698184,146.32290467995904,1.1066481990678234]],[[-118.37115454698184,146.32290467995904,1.1066481990678234],[-118.79370054888342,146.4656050909302,1.40035025421329],[-119.21716386805157,146.60193622266993,1.697631279646938],[-119.6414460021824,146.73206599869647,1.9984094719658412]],[[-119.6414460021824,146.73206599869647,1.9984094719658412],[-135.4626854818773,152.87483236728679,11.151958809975124],[-152.47544117075617,150.34675421872382,25.587286304914205],[-165.70391270143304,147.11403946740182,41.56211447363866]],[[-165.70391270143304,147.11403946740182,41.56211447363866],[-168.183480803335,146.61743387967147,44.493057971107476],[-170.5336652152012,146.10309688297642,47.48379538581286],[-172.7229921204604,145.620174053482,50.511319748807544]],[[-172.7229921204604,145.620174053482,50.511319748807544],[-184.6638156671755,143.13501358363774,66.70549874961277],[-191.82753899368436,141.47635404829384,84.08516264974678],[-189.17197039444804,148.29362537624547,99.13993275703302]],[[-189.17197039444804,148.29362537624547,99.13993275703302],[-186.51008417365807,155.8524215687528,128.9141885521018],[-148.42322180982225,181.4968537978742,185.24952713616702],[-98.60213362718443,188.13576034775096,197.98177840363215]],[[-98.60213362718443,188.13576034775096,197.98177840363215],[-89.47568759790185,189.7799387339172,201.27132426618027],[-80.01343710731436,190.93969208931264,203.21288319885366],[-70.36785246332471,191.37886657909476,203.34572849172727]],[[-70.36785246332471,191.37886657909476,203.34572849172727],[-5.809322878380828,197.47636903025017,208.10211151452418],[44.13260888563473,163.71858154672518,94.60398603462993],[44.76115000481635,158.5995249278832,75.35593458961883]]];
 const c=splineControls(2,s),base=prepareTubeDrag(c,5),start=c[0][0],end=c.at(-1)[3],d0=unit(c[0][1].map((x,i)=>x-start[i])),d1=unit(end.map((x,i)=>x-c.at(-1)[2][i]));
 assert.ok(base.original.length>c.length,'tiny fragments rebalanced');assert.ok(bendTubeDrag(base,[50,0,80]).fraction>.5);
 const shortened=shortenHose(c,400);assert.ok(Math.abs(shortened.length-400)<8);
 const twisted=twistHose(shortened.controls,90,'head');assert.equal(twisted.fraction,1);
 for(const h of [shortened.controls,twisted.controls]){
  near(h[0][0],start);near(h.at(-1)[3],end);
  near(unit(h[0][1].map((x,i)=>x-start[i])),d0);near(unit(end.map((x,i)=>x-h.at(-1)[2][i])),d1);
  for(let j=1;j<h.length;j++)near(h[j-1][3],h[j][0]);
 }
 const before=shortened.controls[2][0],after=twisted.controls[2][0];assert.ok(after[2]>before[2]+10,'head-side portion moves upward');
 const moderate=twistHose(shortened.controls,30,'head');assert.equal(moderate.fraction,1);r.splineSegments=moderate.controls;r.guides=(await import('../src/geometry/spline.mjs')).splineGuideSummary(moderate.controls);
 s.compact={...compactDefaults,enabled:true};const options=bestSplineRoutes(2,s,s.compact);assert.ok(options.length,'moderate shorter upward twist has a measured-stock fabrication fit');
});
