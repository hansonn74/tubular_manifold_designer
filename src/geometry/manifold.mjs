import {elbow,straight} from './fabrication.mjs';
import {mouthWorld,collectorPreset} from './collector.mjs';
import {searchRoutes} from './route_search.mjs';
import {OD,CLR,STOCK_SWEEP} from './stock.mjs';
export {OD,CLR,STOCK_SWEEP};
export const STUB=22.5;
export const HEAD={length:494,height:58,thickness:16,portDia:48,portX:[63,154,245,336,427],portY:29.1,datumX:245,boltDia:8,boltRows:[{y:44,x:[11,113.5,204.5,295.5,386.5,477.5]},{y:16,x:[30.5,121.5,212.5,303.5,394.5,485.5]}]};
export const T3={width:112,height:76,thickness:12,aperture:[60,43],transition:18};
export const add=(a,b,s=1)=>a.map((v,i)=>v+b[i]*s), sub=(a,b)=>add(a,b,-1), dist=(a,b)=>Math.hypot(...sub(a,b));
const rad=x=>x*Math.PI/180, dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0);
// Extrinsic X,Y,Z rotations, matching Three.js Euler ZYX.
export function rotate(v,r){let [x,y,z]=v;const [a,b,c]=r.map(rad);[y,z]=[y*Math.cos(a)-z*Math.sin(a),y*Math.sin(a)+z*Math.cos(a)];[x,z]=[x*Math.cos(b)+z*Math.sin(b),-x*Math.sin(b)+z*Math.cos(b)];[x,y]=[x*Math.cos(c)-y*Math.sin(c),x*Math.sin(c)+y*Math.cos(c)];return [x,y,z];}
export function socket(i,pose){return mouthWorld(i,pose);}
export function stubLength(i,state){return state?.runners?.[i]?.stub??STUB;}
export function source(i,state){const pose=state?.headPose??{position:[0,0,0],rotation:[0,0,0]};return {position:add(pose.position,rotate([HEAD.portX[i]-HEAD.datumX,stubLength(i,state),0],pose.rotation)),direction:rotate([0,1,0],pose.rotation)};}
export function stubChain(i,state){const p=source(i,state),l=stubLength(i,state);return l>1e-7?[straight(add(p.position,p.direction,-l),p.position)]:[];}
export function splitElbows(chain){return chain.flatMap(g=>{if(g.type!=='elbow'||g.sweep<=STOCK_SWEEP+1e-8)return [g];let pos=g.start,t=g.startTangent;const mid=g.point(.5),a=rad(g.sweep/2),normal=mid.map((v,i)=>(v-pos[i]-t[i]*g.radius*Math.sin(a))/(g.radius*(1-Math.cos(a))));let n=normal,remaining=g.sweep,out=[];const stockPiece=g.sweep/Math.ceil(g.sweep/STOCK_SWEEP);while(remaining>1e-8){const angle=Math.min(stockPiece,remaining),part=elbow(pos,t,n,g.radius,angle),b=rad(angle);n=n.map((v,i)=>v*Math.cos(b)-t[i]*Math.sin(b));pos=part.end;t=part.endTangent;remaining-=angle;out.push(part);}return out;});}
export function routePoints(i,state){const r=state.runners[i],a=source(i,state),b=socket(r.socket,state.pose);return [a.position,add(a.position,a.direction,60),...r.guides,add(b.position,b.direction,-60),b.position];}
export function fitRunner(i,state){const a=source(i,state),b=socket(state.runners[i].socket,state.pose);return searchRoutes(routePoints(i,state),a.direction,b.direction,OD).map(c=>({...c,chain:splitElbows(c.chain)}));}
export function sampleChain(chain,step=5){return chain.flatMap(g=>{const n=Math.max(1,Math.ceil(g.length/step));return Array.from({length:n+1},(_,j)=>g.type==='elbow'?g.point(j/n):add(g.start,sub(g.end,g.start),j/n));});}
// Last N mm of EACH route is the only intentional merge zone. Pairs with
// even one upstream point still undergo the ordinary clearance test.
export function samplesWithTail(chain,step=5){
 const points=[],tail=[];let remaining=chain.reduce((s,p)=>s+p.length,0);
 for(const g of chain){const n=Math.max(1,Math.ceil(g.length/step));for(let j=0;j<=n;j++){const f=j/n;points.push(g.type==='elbow'?g.point(f):add(g.start,sub(g.end,g.start),f));tail.push(Math.max(0,remaining-g.length*f));}remaining-=g.length;}return {points,tail};
}
export function clearance(chains,state){const zone=state?.mergeZone??0,samples=chains.map((c,i)=>c?samplesWithTail([...stubChain(i,state),...c]):null),pairs=[];
 for(let a=0;a<5;a++)for(let b=a+1;b<5;b++){const x=samples[a],y=samples[b];if(!x||!y)continue;let d=Infinity,m=Infinity;
 for(let i=0;i<x.points.length;i++)for(let j=0;j<y.points.length;j++){const gap=dist(x.points[i],y.points[j]);if(zone>0&&x.tail[i]<=zone&&y.tail[j]<=zone)m=Math.min(m,gap);else d=Math.min(d,gap);}
 pairs.push({a,b,clearance:Number.isFinite(d)?d-OD:null,...(zone>0?{mergeClearance:Number.isFinite(m)?m-OD:null}:{})});}return pairs;
}
export function guideError(chain,guides){const pts=sampleChain(chain);return Math.sqrt(guides.reduce((s,g)=>s+Math.min(...pts.map(p=>dist(g,p)))**2,0)/Math.max(guides.length,1));}
// Outlet datum from user assembly 2026-12-23; use a fresh copy per model.
export const DEFAULT_COLLECTOR_POSITION=Object.freeze([50.367139801453135,112.9424019523824,-81.68530638283204]);
// Colour order is cylinder order; sockets from user assembly 2026-12-23 15:37.
export const DEFAULT_SOCKET_MAPPING=Object.freeze([2,3,1,4,0]);
export function makeState(position=DEFAULT_COLLECTOR_POSITION,mapping=DEFAULT_SOCKET_MAPPING,preset='v15'){const pose={position:[...position],rotation:[0,0,0],...(preset==='v10'?{}:{collector:collectorPreset(preset)})};return {pose,headPose:{position:[0,0,0],rotation:[0,0,0]},runners:mapping.map((port,i)=>{const a=source(i).position,b=socket(port,pose),approach=add(b.position,b.direction,-115);return {socket:port,guides:[[a[0],115,60],add(a,sub(approach,a),.5),approach],locked:false,candidate:[3,4,0,2,0][i]};})};}
export function changeSocket(state,i,j){const other=state.runners.findIndex(r=>r.socket===j);[state.runners[i].socket,state.runners[other].socket]=[state.runners[other].socket,state.runners[i].socket];state.runners[i].candidate=state.runners[other].candidate=0;}
// One snapshot per completed gesture; state contains JSON only.
export function history(initial){let past=[JSON.stringify(initial)],future=[];return {record(s){const v=JSON.stringify(s);if(v!==past.at(-1)){past.push(v);if(past.length>101)past.shift();future=[];}},undo(){if(past.length>1)future.push(past.pop());return JSON.parse(past.at(-1));},redo(){if(future.length)past.push(future.pop());return JSON.parse(past.at(-1));},canUndo:()=>past.length>1,canRedo:()=>future.length>0};}
