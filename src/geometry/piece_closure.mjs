// Damped local inverse-kinematics for a stock-piece chain. The selected piece
// is immutable; other piece parameters may absorb the endpoint error.
import {buildPieceChain} from './pieces.mjs';
import {CLR,STOCK_SWEEP,socket,dist} from './manifold.mjs';
const clamp=(x,lo,hi)=>Math.max(lo,Math.min(hi,x)),norm=x=>Math.hypot(...x),wrap=x=>((x+180)%360+360)%360-180;
function solveLinear(matrix,rhs){
 const a=matrix.map((r,i)=>[...r,rhs[i]]),n=rhs.length;
 for(let j=0;j<n;j++){
  let k=j;for(let i=j+1;i<n;i++)if(Math.abs(a[i][j])>Math.abs(a[k][j]))k=i;
  if(Math.abs(a[k][j])<1e-14)return null;
  [a[j],a[k]]=[a[k],a[j]];const p=a[j][j];for(let m=j;m<=n;m++)a[j][m]/=p;
  for(let i=0;i<n;i++)if(i!==j){const q=a[i][j];for(let m=j;m<=n;m++)a[i][m]-=q*a[j][m];}
 }
 return a.map(r=>r[n]);
}
export function solvePieceClosure(i,state,pieces,{lockedIndex=-1,settings=state.compact,accept=()=>true,penalty=null,seeds=4}={}){
 if(!pieces.length)return null;
 const target=socket(state.runners[i].socket,state.pose),base=structuredClone(pieces);
 const maxMitre=settings?.maxDeviation??10;
 function residual(spec){
  const chain=buildPieceChain(i,state,spec),end=chain.at(-1);
  return {chain,r:[...end.end.map((v,k)=>v-target.position[k]),...end.endTangent.map((v,k)=>(v-target.direction[k])*CLR),...(penalty?penalty(chain):[])]};
 }
 function attempt(useMitres,seed=0){
  const vars=[];
  for(let j=0;j<base.length;j++){
   if(j===lockedIndex)continue;const p=base[j],push=(key,scale,lo,hi,cyclic=false)=>vars.push({j,key,scale,lo,hi,cyclic});
   if(p.type==='straight')push('length',20,.1,2000);
   else{push('sweep',10,.1,STOCK_SWEEP);push('roll',18,-Infinity,Infinity,true);}
   if(useMitres&&j>0&&maxMitre>0){push('mitre',2,0,maxMitre);push('mitreRoll',20,-Infinity,Infinity,true);}
  }
  const initial=vars.map(v=>base[v.j][v.key]??0);
  const project=x=>x.map((v,j)=>{const a=vars[j];return a.cyclic?v:clamp(v,a.lo,a.hi);});
  const specFor=x=>{const s=structuredClone(base);vars.forEach((v,j)=>{s[v.j][v.key]=v.cyclic?wrap(x[j]):x[j];});return s;};
  let x=project(initial.map((v,j)=>v+(seed?Math.sin((j+1)*12.9898+seed*5.123)*vars[j].scale*.65:0))),lambda=.02;
  let spec=specFor(x),e=residual(spec);
  for(let iter=0;iter<100;iter++){
   if(norm(e.r)<1e-7){if(accept(e.chain))return {pieces:spec,chain:e.chain,iterations:iter};return null;}
   if(!vars.length)return null;
   const cols=vars.map((v,j)=>{
    const h=.0005*v.scale,z=[...x];z[j]+=h;const plus=project(z);
    if(Math.abs(plus[j]-x[j])<h*.1){z[j]=x[j]-h;}
    const probe=project(z),step=(probe[j]-x[j])/v.scale;if(Math.abs(step)<1e-10)return e.r.map(()=>0);
    const r=residual(specFor(probe)).r;return r.map((n,k)=>(n-e.r[k])/step);
   });
   const matrix=e.r.map((_,a)=>e.r.map((_,b)=>cols.reduce((sum,c)=>sum+c[a]*c[b],a===b?lambda:0)));
   const y=solveLinear(matrix,e.r.map(v=>-v));if(!y)return null;
   const dx=cols.map((c,j)=>clamp(c.reduce((sum,v,k)=>sum+v*y[k],0),-1.25,1.25)*vars[j].scale);
   let accepted=false;
   for(const f of [1,.5,.25,.125,.0625]){
    const next=project(x.map((v,j)=>v+dx[j]*f)),s=specFor(next),r=residual(s);
    if(norm(r.r)<norm(e.r)-1e-10){x=next;spec=s;e=r;lambda=Math.max(1e-7,lambda*.5);accepted=true;break;}
   }
   if(!accepted){lambda*=10;if(lambda>1e9)return null;}
  }
  return null;
 }
 // Prefer local adjustment of lengths, sweeps and clocking while retaining
 // original weld mitres. Only allow mitres to move if necessary.
 for(const mitres of [false,true])for(let seed=0;seed<seeds;seed++){
  const r=attempt(mitres,seed);if(r)return {...r,gap:dist(r.chain.at(-1).end,target.position)};
 }
 return null;
}
