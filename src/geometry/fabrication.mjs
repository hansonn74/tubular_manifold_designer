// Pure geometry, millimetres and degrees. No rendering dependencies.
const add=(a,b)=>a.map((v,i)=>v+b[i]);
const sub=(a,b)=>a.map((v,i)=>v-b[i]);
const mul=(a,s)=>a.map(v=>v*s);
const dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0);
const norm=a=>Math.hypot(...a);
const unit=a=>{const n=norm(a);if(!Number.isFinite(n)||n<1e-9)throw Error('Degenerate direction');return mul(a,1/n);};
const rad=d=>d*Math.PI/180;
const deg=r=>r*180/Math.PI;
const angle=(a,b)=>deg(Math.acos(Math.max(-1,Math.min(1,dot(unit(a),unit(b))))));
export function straight(start,end){const delta=sub(end,start),tangent=unit(delta);return {type:'straight',start,end,length:norm(delta),startTangent:tangent,endTangent:tangent};}
export function elbow(start,tangent,bendDirection,radius,sweep){if(!Number.isFinite(radius)||radius<=0||!Number.isFinite(sweep)||sweep<=0||sweep>180)throw Error('Invalid elbow dimensions');const t=unit(tangent),n=unit(sub(bendDirection,mul(t,dot(bendDirection,t))));const a=rad(sweep);const point=f=>add(start,add(mul(t,radius*Math.sin(a*f)),mul(n,radius*(1-Math.cos(a*f)))));return {type:'elbow',start,end:point(1),radius,sweep,length:radius*a,startTangent:t,endTangent:add(mul(t,Math.cos(a)),mul(n,Math.sin(a)),),point};}
export function joint(left,right,{maxDeviation=10,positionTolerance=.01}={}){if(!Number.isFinite(maxDeviation)||maxDeviation<0||maxDeviation>90||!Number.isFinite(positionTolerance)||positionTolerance<0)throw Error('Invalid joint tolerance');const gap=norm(sub(left.end,right.start)),deviation=angle(left.endTangent,right.startTangent);return {gap,deviation,mitreEach:deviation/2,planeNormal:deviation<179.999?unit(add(unit(left.endTangent),unit(right.startTangent))):null,valid:gap<=positionTolerance&&deviation<=maxDeviation+1e-8};}
export function validateRunner(parts,{maxDeviation=10,minStraight=10,minRadius=0,positionTolerance=.01}={}){if(!parts.length)throw Error('Empty runner');const issues=[],joints=[];let length=0;parts.forEach((p,i)=>{length+=p.length;if(p.type==='straight'&&p.length<minStraight)issues.push({index:i,reason:'short straight'});if(p.type==='elbow'&&p.radius<minRadius)issues.push({index:i,reason:'small bend radius'});if(i){const j=joint(parts[i-1],p,{maxDeviation,positionTolerance});joints.push(j);if(!j.valid)issues.push({index:i,reason:'joint tolerance exceeded'});}});return {length,joints,issues,valid:issues.length===0};}
