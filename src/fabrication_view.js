import * as T from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {straight,elbow,validateRunner} from './geometry/fabrication.mjs';
const $=id=>document.getElementById(id), V=a=>new T.Vector3(...a), rad=d=>d*Math.PI/180;
const scene=new T.Scene();scene.background=new T.Color(0x17212b);
const camera=new T.PerspectiveCamera(45,1,1,5000);camera.position.set(400,300,450);
const renderer=new T.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(devicePixelRatio,2));$('view').appendChild(renderer.domElement);
const orbit=new OrbitControls(camera,renderer.domElement);orbit.target.set(100,80,0);orbit.update();
scene.add(new T.GridHelper(600,24),new T.AxesHelper(80),new T.HemisphereLight(0xffffff,0x445566,2));const light=new T.DirectionalLight(0xffffff,3);light.position.set(200,400,300);scene.add(light);
const inlet=new T.Vector3(0,40,0),target=new T.Vector3(180,160,0),targetDir=new T.Vector3(1,0,0);
scene.add(new T.ArrowHelper(new T.Vector3(1,0,0),inlet,35,0x22cc88),new T.ArrowHelper(targetDir,target,35,0xc080ff));
const marker=new T.Mesh(new T.SphereGeometry(7),new T.MeshBasicMaterial({color:0xc080ff}));marker.position.copy(target);scene.add(marker);
const group=new T.Group();scene.add(group);
const defaults=()=>[{type:'straight',length:40,mitre:0,roll:0},{type:'elbow',radius:60,sweep:90,roll:0,mitre:0},{type:'elbow',radius:60,sweep:90,roll:180,mitre:0},{type:'straight',length:20,roll:0,mitre:0}];
let parts=defaults();
function rebuild(){try{const od=Number($('od').value),tol=Number($('tol').value);if(!(od>=1&&od<=150&&tol>=0&&tol<=10))throw Error('Invalid OD or tolerance');
let p=inlet.clone(),t=new T.Vector3(1,0,0),n=new T.Vector3(0,1,0);const chain=[];
for(const [i,s] of parts.entries()){if(!Object.values(s).filter(v=>typeof v==='number').every(Number.isFinite))throw Error('Invalid component');const bend=n.clone().applyAxisAngle(t,rad(s.roll));const a=rad(i?s.mitre:0);const nextT=t.clone().multiplyScalar(Math.cos(a)).addScaledVector(bend,Math.sin(a));const nextN=bend.clone().multiplyScalar(Math.cos(a)).addScaledVector(t,-Math.sin(a));t=nextT;n=nextN;
let g;if(s.type==='straight'){if(s.length<=0)throw Error('Straight length must be positive');g=straight(p.toArray(),p.clone().addScaledVector(t,s.length).toArray());}else{g=elbow(p.toArray(),t.toArray(),n.toArray(),s.radius,s.sweep);n.multiplyScalar(Math.cos(rad(s.sweep))).addScaledVector(t,-Math.sin(rad(s.sweep)));}p=V(g.end);t=V(g.endTangent);chain.push(g);}
const result=validateRunner(chain,{maxDeviation:tol,minStraight:10,minRadius:od/2});
while(group.children.length){const m=group.children[0];group.remove(m);m.geometry.dispose();m.material.dispose();}
chain.forEach((g,i)=>{const points=g.type==='straight'?[V(g.start),V(g.end)]:Array.from({length:25},(_,j)=>V(g.point(j/24)));const curve=g.type==='straight'?new T.LineCurve3(...points):new T.CatmullRomCurve3(points);group.add(new T.Mesh(new T.TubeGeometry(curve,g.type==='straight'?1:32,od/2,16,false),new T.MeshStandardMaterial({color:i%2?0x91b9d5:0x668eae})));if(i){const m=new T.Mesh(new T.SphereGeometry(5),new T.MeshBasicMaterial({color:result.joints[i-1].valid?0x22cc88:0xff4444,depthTest:false}));m.position.copy(V(g.start));m.renderOrder=3;group.add(m);}});
$('stats').textContent='Length '+result.length.toFixed(1)+' mm | Outlet error '+p.distanceTo(target).toFixed(1)+' mm | Angular error '+T.MathUtils.radToDeg(t.angleTo(targetDir)).toFixed(1)+'° | '+result.issues.length+' component/joint issues. Closure not enforced.';
}catch(e){$('stats').textContent=e.message;}}
function controls(){$('parts').replaceChildren();parts.forEach((s,i)=>{const row=document.createElement('div');row.className='part';row.append(document.createTextNode((i+1)+' '+s.type+' '));for(const [key,min,max] of (s.type==='straight'?[['length',1,1000],['roll',-180,180],['mitre',-10,10]]:[['radius',1,500],['sweep',1,180],['roll',-180,180],['mitre',-10,10]])){const label=document.createElement('label');label.textContent=key+' ';const input=document.createElement('input');input.type='number';input.min=min;input.max=max;input.value=s[key];input.disabled=i===0&&key==='mitre';input.onchange=()=>{const v=Number(input.value);if(!Number.isFinite(v)||v<min||v>max){input.value=s[key];return;}s[key]=v;rebuild();};label.append(input);row.append(label);}const b=document.createElement('button');b.textContent='Remove';b.disabled=parts.length===1;b.onclick=()=>{parts.splice(i,1);controls();rebuild();};row.append(b);$('parts').append(row);});}
$('straight').onclick=()=>{parts.push({type:'straight',length:40,roll:0,mitre:0});controls();rebuild();};$('elbow').onclick=()=>{parts.push({type:'elbow',radius:60,sweep:45,roll:0,mitre:0});controls();rebuild();};$('reset').onclick=()=>{parts=defaults();controls();rebuild();};$('od').onchange=$('tol').onchange=rebuild;
new ResizeObserver(()=>{const w=$('view').clientWidth,h=$('view').clientHeight;renderer.setSize(w,h);camera.aspect=w/h;camera.updateProjectionMatrix();}).observe($('view'));controls();rebuild();renderer.setAnimationLoop(()=>renderer.render(scene,camera));