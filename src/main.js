import * as T from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {TransformControls} from 'three/addons/controls/TransformControls.js';
const view=document.querySelector('#view'), scene=new T.Scene();
scene.background=new T.Color(0x17212b);
const camera=new T.PerspectiveCamera(45,1,1,5000);camera.position.set(420,320,460);
const renderer=new T.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(devicePixelRatio,2));view.appendChild(renderer.domElement);
const orbit=new OrbitControls(camera,renderer.domElement);orbit.target.set(0,80,0);orbit.update();
const transform=new TransformControls(camera,renderer.domElement);scene.add(transform.getHelper());transform.setSize(.8);
transform.addEventListener('dragging-changed',e=>orbit.enabled=!e.value);
scene.add(new T.HemisphereLight(0xffffff,0x445566,2));const light=new T.DirectionalLight(0xffffff,3);light.position.set(200,400,300);scene.add(light);
scene.add(new T.GridHelper(600,24));scene.add(new T.AxesHelper(100));
const initial=[[-150,40,0],[-90,120,0],[0,180,30],[90,120,0],[150,40,0]];
const handles=initial.map((p,i)=>{const m=new T.Mesh(new T.SphereGeometry(8,16,12),new T.MeshBasicMaterial({color:i===0||i===4?0xaaaaaa:0xffa533,depthTest:false}));m.position.fromArray(p);m.renderOrder=2;scene.add(m);return m;});
const material=new T.MeshStandardMaterial({color:0x7fa9cc,roughness:.45});let tube;
const diameter=document.querySelector('#diameter'),stats=document.querySelector('#stats');
function rebuild(){const d=Number(diameter.value);if(!Number.isFinite(d)||d<1||d>150)return;
const curve=new T.CatmullRomCurve3(handles.map(h=>h.position.clone()));curve.arcLengthDivisions=500;
if(tube){scene.remove(tube);tube.geometry.dispose();}
tube=new T.Mesh(new T.TubeGeometry(curve,80,d/2,12,false),material);scene.add(tube);
let min=Infinity;const pts=curve.getSpacedPoints(240);
for(let i=1;i<pts.length-1;i++){const a=pts[i-1].distanceTo(pts[i]),b=pts[i].distanceTo(pts[i+1]),c=pts[i-1].distanceTo(pts[i+1]);const cross=new T.Vector3().subVectors(pts[i],pts[i-1]).cross(new T.Vector3().subVectors(pts[i+1],pts[i-1])).length();if(cross>1e-8)min=Math.min(min,a*b*c/(2*cross));}
stats.textContent='Length: '+curve.getLength().toFixed(1)+' mm | Approx. minimum bend radius: '+(Number.isFinite(min)?min.toFixed(1)+' mm':'straight')+' | Concept geometry only';}
transform.addEventListener('objectChange',rebuild);diameter.addEventListener('input',rebuild);
const ray=new T.Raycaster(),pointer=new T.Vector2();let down;
renderer.domElement.addEventListener('pointerdown',e=>{down=[e.clientX,e.clientY];});
renderer.domElement.addEventListener('pointerup',e=>{if(!down||Math.hypot(e.clientX-down[0],e.clientY-down[1])>5||transform.axis)return;const r=renderer.domElement.getBoundingClientRect();pointer.set((e.clientX-r.left)/r.width*2-1,-(e.clientY-r.top)/r.height*2+1);ray.setFromCamera(pointer,camera);const hit=ray.intersectObjects(handles.slice(1,-1))[0];if(hit)transform.attach(hit.object);});
document.querySelector('#mode').onclick=()=>material.wireframe=!material.wireframe;
document.querySelector('#reset').onclick=()=>{transform.detach();handles.forEach((h,i)=>h.position.fromArray(initial[i]));diameter.value=48.3;rebuild();};
document.querySelector('#save').onclick=()=>{const blob=new Blob([JSON.stringify({version:1,units:'mm',diameter:Number(diameter.value),points:handles.map(h=>h.position.toArray())},null,2)],{type:'application/json'});const url=URL.createObjectURL(blob),a=document.createElement('a');a.href=url;a.download='runner.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);};
document.querySelector('#load').onchange=async e=>{try{const f=e.target.files[0];if(!f)return;const x=JSON.parse(await f.text());if(x.version!==1||x.units!=='mm'||!Array.isArray(x.points)||x.points.length!==5||!x.points.every(p=>Array.isArray(p)&&p.length===3&&p.every(Number.isFinite))||!Number.isFinite(x.diameter)||x.diameter<1||x.diameter>150||[0,4].some(i=>x.points[i].some((v,j)=>v!==initial[i][j])))throw Error('Invalid design or changed fixed endpoints');transform.detach();handles.forEach((h,i)=>h.position.fromArray(x.points[i]));diameter.value=x.diameter;rebuild();}catch(err){alert(err.message);}e.target.value='';};
new ResizeObserver(()=>{const w=view.clientWidth,h=view.clientHeight;renderer.setSize(w,h);camera.aspect=w/h;camera.updateProjectionMatrix();}).observe(view);
rebuild();renderer.setAnimationLoop(()=>renderer.render(scene,camera));