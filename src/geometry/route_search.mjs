import {CLR} from './stock.mjs';
import {fitRoute} from './route_fit.mjs';
import {validateRunner} from './fabrication.mjs';
const add=(a,b,s=1)=>a.map((v,i)=>v+b[i]*s),dist=(a,b)=>Math.hypot(...a.map((v,i)=>v-b[i]));
export function searchRoutes(points,startDir,endDir,od=48.3){
 const a=points[0],b=points.at(-1),guides=points.slice(2,-2),span=dist(a,b),out=[],seen=new Set();
 const leads=[dist(a,points[1]),20,40,60,80,100,span*.6,span,span*1.5];
 function attempt(p){try{const chain=fitRoute(p,CLR,10),v=validateRunner(chain,{maxDeviation:.001,minStraight:9.999999,minRadius:od/2});if(!v.valid)return;const samples=chain.flatMap(g=>Array.from({length:17},(_,i)=>g.type==='elbow'?g.point(i/16):g.start.map((x,j)=>x+(g.end[j]-x)*i/16)));const score=guides.reduce((s,g)=>s+Math.min(...samples.map(p=>dist(p,g)))**2,0)+chain.length*100+v.length*.2;const key=JSON.stringify(p.map(q=>q.map(x=>Math.round(x*10))));if(seen.has(key))return;seen.add(key);out.push({chain,score,length:v.length});}catch{}}
 attempt(points);
 for(const l of leads)for(const r of leads){if(l<10||r<10)continue;const x=add(a,startDir,l),y=add(b,endDir,-r);attempt([a,x,y,b]);for(let mask=1;mask<(1<<guides.length);mask++){const g=guides.filter((_,i)=>mask&(1<<i));attempt([a,x,...g,y,b]);} }
 return out.sort((a,b)=>a.score-b.score).slice(0,5);
}
