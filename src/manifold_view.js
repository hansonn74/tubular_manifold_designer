import * as T from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {TransformControls} from 'three/addons/controls/TransformControls.js';
import {STLLoader} from 'three/addons/loaders/STLLoader.js';
import {OD,CLR,STUB,HEAD,T3,source,socket,routePoints,fitRunner,clearance,guideError,makeState,changeSocket,history,dist} from './geometry/manifold.mjs';
const $=id=>document.getElementById(id),V=p=>new T.Vector3(...p),rad=T.MathUtils.degToRad,deg=T.MathUtils.radToDeg;
const colors=[0x86b8d8,0xd4a26e,0x8fc0a5,0xb0a1df,0xd58992];
const scene=new T.Scene();scene.background=new T.Color(0x101820);
const camera=new T.PerspectiveCamera(40,1,1,8000);camera.up.set(0,0,1);
const renderer=new T.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(devicePixelRatio,2));$('view').append(renderer.domElement);
const orbit=new OrbitControls(camera,renderer.domElement);orbit.enableDamping=true;
const grid=new T.GridHelper(700,28,0x405461,0x263945);grid.rotation.x=Math.PI/2;grid.position.z=-80;scene.add(grid,new T.AxesHelper(70),new T.HemisphereLight(0xd8ebff,0x45515a,2.3));
for(const [xyz,intensity] of [[[300,-350,400],3], [[-300,450,180],1.5]]){const l=new T.DirectionalLight(0xffffff,intensity);l.position.set(...xyz);scene.add(l);}
const transform=new TransformControls(camera,renderer.domElement);transform.setSize(.75);scene.add(transform.getHelper());
const material=(color,extra={})=>new T.MeshStandardMaterial({color,roughness:.38,metalness:.22,...extra});
function clear(group){for(const o of [...group.children]){group.remove(o);o.traverse(m=>{m.geometry?.dispose();m.material?.dispose();});}}
function circleHole(shape,x,y,r){const h=new T.Path();h.absarc(x,y,r,0,Math.PI*2,true);shape.holes.push(h);}
function rectangle(w,h,cx=0,cy=0){const s=new T.Shape();s.moveTo(cx-w/2,cy-h/2);s.lineTo(cx+w/2,cy-h/2);s.lineTo(cx+w/2,cy+h/2);s.lineTo(cx-w/2,cy+h/2);s.closePath();return s;}
function extrude(shape,depth,color){return new T.Mesh(new T.ExtrudeGeometry(shape,{depth,bevelEnabled:false,curveSegments:48}),material(color));}
function ring(position,direction,color=0xe5eee9,radial=OD/2+.35){const g=new T.BufferGeometry().setFromPoints(Array.from({length:65},(_,i)=>new T.Vector3(radial*Math.cos(i*Math.PI/32),radial*Math.sin(i*Math.PI/32),0)));const o=new T.Line(g,new T.LineBasicMaterial({color,transparent:true,opacity:.95}));o.position.copy(V(position));o.quaternion.setFromUnitVectors(new T.Vector3(0,0,1),V(direction));return o;}
function tube(g,color){const curve=g.type==='straight'?new T.LineCurve3(V(g.start),V(g.end)):new (class extends T.Curve{getPoint(t){return V(g.point(t));}})();return new T.Mesh(new T.TubeGeometry(curve,g.type==='straight'?1:Math.max(12,Math.ceil(g.sweep)),OD/2,28,false),material(color,{side:T.DoubleSide}));}
const flangeShape=rectangle(HEAD.length,HEAD.height,HEAD.length/2-HEAD.datumX,HEAD.height/2-HEAD.portY);
HEAD.portX.forEach(x=>circleHole(flangeShape,x-HEAD.datumX,0,HEAD.portDia/2));
HEAD.boltRows.forEach(row=>row.x.forEach(x=>circleHole(flangeShape,x-HEAD.datumX,row.y-HEAD.portY,HEAD.boltDia/2)));
const flange=extrude(flangeShape,HEAD.thickness,0x71818e);flange.rotation.x=Math.PI/2;scene.add(flange);
const collector=new T.Group();scene.add(collector);
const outlet=new T.Group();collector.add(outlet);
const plate=rectangle(T3.width,T3.height);const ap=rectangle(...T3.aperture);plate.holes.push(new T.Path(ap.getPoints()));const t3=extrude(plate,T3.thickness,0x85929c);t3.position.z=-T3.transition-T3.thickness;outlet.add(t3);
function transition(){const n=96,verts=[],idx=[];for(let j=0;j<2;j++)for(let i=0;i<n;i++){const a=i*2*Math.PI/n,c=Math.cos(a),s=Math.sin(a);const r=j?Math.min((T3.aperture[0]/2+3)/Math.max(Math.abs(c),1e-9),(T3.aperture[1]/2+3)/Math.max(Math.abs(s),1e-9)):38.1532575;verts.push(r*c,r*s,-j*T3.transition);}for(let i=0;i<n;i++){const k=(i+1)%n;idx.push(i,k,i+n,k,k+n,i+n);}const g=new T.BufferGeometry();g.setAttribute('position',new T.Float32BufferAttribute(verts,3));g.setIndex(idx);g.computeVertexNormals();outlet.add(new T.Mesh(g,material(0x8198a3,{side:T.DoubleSide})));}transition();
// An explicit fallback is shown only if the original asset is unavailable.
const placeholder=new T.Group();for(let i=0;i<5;i++){const p=socket(i,{position:[0,0,0],rotation:[0,0,0]});placeholder.add(ring(p.position,p.direction,0xffb154));}collector.add(placeholder);
let collectorMesh=null;
async function installCollector(data){
 if(data.byteLength!==2796384)throw Error('Wrong STL size; select the original V10 file');
 if(globalThis.crypto?.subtle){const hash=Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',data)),x=>x.toString(16).padStart(2,'0')).join('');if(hash!=='ce8c3030cc6d37186780ac7c90824c07927c48eb0d4c54a226630edf778f4809')throw Error('STL does not match original V10 checksum');}
 const geo=new STLLoader().parse(data);if(geo.attributes.position.count!==55926*3){geo.dispose();throw Error('Unexpected triangle count');}geo.computeVertexNormals();
 if(collectorMesh){collector.remove(collectorMesh);collectorMesh.geometry.dispose();collectorMesh.material.dispose();}
 collectorMesh=new T.Mesh(geo,material(0x879aa3));collector.add(collectorMesh);collector.remove(placeholder);
 $('asset_status').className='good';$('asset_status').textContent='Original V10 STL loaded · T3 provisional';
}
async function loadCollector(){try{const response=await fetch('./assets/v10_5into1_clickfit_collector.stl');if(!response.ok)throw Error('STL missing');await installCollector(await response.arrayBuffer());}catch(e){if(!collectorMesh){$('asset_status').className='warn';$('asset_status').textContent='Original STL not loaded — socket rings only. Select the original V10 STL below.';}}}
$('collector_file').onchange=async()=>{const file=$('collector_file').files[0];if(!file)return;try{await installCollector(await file.arrayBuffer());}catch(e){$('asset_status').className='warn';$('asset_status').textContent=e.message;}};
loadCollector();
let state=makeState(),selected=0,mode='guide',dragging=false,dirty=false,fitTimer=null;
const journal=history(state),fits=Array.from({length:5},()=>({options:[],chain:null,poseKey:'',stale:false}));
const routeGroups=colors.map(()=>{const g=new T.Group();scene.add(g);return g;});
const guideGroup=new T.Group();scene.add(guideGroup);const handles=Array.from({length:3},()=>{const o=new T.Mesh(new T.SphereGeometry(6,16,12),new T.MeshBasicMaterial({color:0xffac48,depthTest:false}));o.renderOrder=4;guideGroup.add(o);return o;});
const guideLine=new T.Line(new T.BufferGeometry(),new T.LineBasicMaterial({color:0xffb65a,transparent:true,opacity:.85,depthTest:false}));guideLine.renderOrder=3;guideGroup.add(guideLine);
const weldGroups=colors.map(()=>{const g=new T.Group();scene.add(g);return g;});
function collectorPose(){collector.position.copy(V(state.pose.position));collector.rotation.set(...state.pose.rotation.map(rad),'ZYX');collector.updateMatrixWorld(true);}
function poseKey(i){const r=state.runners[i];return JSON.stringify([state.pose,r.socket]);}
function refit(indices,resetChoice=false){for(const i of indices){const r=state.runners[i],f=fits[i],key=poseKey(i),options=fitRunner(i,state);f.options=options;if(resetChoice)r.candidate=0;if(options.length){r.candidate=Math.min(r.candidate,options.length-1);f.chain=options[r.candidate].chain;f.poseKey=key;f.stale=false;}else{f.stale=!!f.chain&&f.poseKey===key;if(!f.stale){f.chain=null;f.poseKey=key;}}}drawRoutes();refresh();}
function drawRoutes(){for(let i=0;i<5;i++){const g=routeGroups[i],w=weldGroups[i],f=fits[i];clear(g);clear(w);const p=source(i);g.add(tube({type:'straight',start:[p.position[0],0,0],end:p.position},colors[i]));w.add(ring(p.position,p.direction));if(f.chain){f.chain.forEach((part,j)=>{g.add(tube(part,f.stale?0xa47d43:colors[i]));if(j)w.add(ring(part.start,part.startTangent));});const end=f.chain.at(-1);w.add(ring(end.end,end.endTangent));}const visible=!$('isolate').checked||i===selected;g.visible=visible;w.visible=visible&&$('welds').checked;}}
function guideDisplay(){const r=state.runners[selected];handles.forEach((h,i)=>{h.position.copy(V(r.guides[i]));h.visible=mode==='guide'&&!r.locked;});guideGroup.visible=mode==='guide';guideLine.geometry.dispose();guideLine.geometry=new T.BufferGeometry().setFromPoints(routePoints(selected,state).map(V));}
function refresh(){const pairs=clearance(fits.map(f=>f.chain)),valid=fits.filter(f=>f.chain&&!f.stale).length,min=pairs.length?Math.min(...pairs.map(x=>x.clearance)):null;const issues=pairs.filter(p=>p.clearance<5);
$('summary').innerHTML='<b class="'+(valid===5?'good':'warn')+'">'+valid+'/5 current routes fitted</b><br>'+ (min===null?'Clearance unavailable': '<span class="'+(min<0?'bad':min<5?'warn':'good')+'">Sampled minimum clearance '+min.toFixed(1)+' mm</span>')+(issues.length?'<br>'+issues.map(p=>'R'+(p.a+1)+' ↔ R'+(p.b+1)+': '+p.clearance.toFixed(1)+' mm').join('<br>'):'');
$('runners').replaceChildren(...state.runners.map((r,i)=>{const b=document.createElement('button');b.className='runner'+(selected===i?' active':'');const f=fits[i];b.innerHTML='<span class="dot" style="background:#'+colors[i].toString(16).padStart(6,'0')+'"></span><span>Runner '+(i+1)+' → socket '+(r.socket+1)+(r.locked?' 🔒':'')+'</span><span class="'+(f.stale?'warn':f.chain?'good':'bad')+'">'+(f.stale?'Previous':f.chain?(f.chain.reduce((s,p)=>s+p.length,STUB)).toFixed(0)+' mm':'No fit')+'</span>';b.onclick=()=>{selected=i;mode='guide';transform.detach();guideDisplay();refresh();drawRoutes();$('hint').textContent='Select an orange guide and drag its XYZ arrows.';};return b;}));
const r=state.runners[selected],f=fits[selected];$('socket').value=r.socket;$('lock').checked=r.locked;$('candidate').replaceChildren(...f.options.map((c,i)=>new Option((i+1)+' — '+(c.length+STUB).toFixed(1)+' mm',i)));$('candidate').value=r.candidate;$('candidate').disabled=!f.options.length;
$('runner_report').textContent=f.chain?(f.stale?'Previous fit · current guides not fitted · ':'')+(f.chain.reduce((s,p)=>s+p.length,STUB)).toFixed(1)+' mm · '+(f.chain.length+1)+' pieces · '+guideError(f.chain,r.guides).toFixed(1)+' mm RMS guide error':'No valid fit for current socket pose';
$('parts').replaceChildren(...(f.chain?[{type:'straight',length:STUB},...f.chain]:[]).map((p,i)=>{const x=document.createElement('div');x.className='part';x.textContent=(i+1)+'. '+p.type+' · '+p.length.toFixed(1)+' mm'+(p.type==='elbow'?' · '+p.sweep.toFixed(1)+'°':'');return x;}));
for(const k of ['position','rotation'])state.pose[k].forEach((v,i)=>{const el=$(k+i);if(document.activeElement!==el)el.value=v.toFixed(1);});
$('undo').disabled=!journal.canUndo();$('redo').disabled=!journal.canRedo();$('move').classList.toggle('active',mode==='move');$('rotate').classList.toggle('active',mode==='rotate');}
function record(){journal.record(state);refresh();}
function restore(s){state=s;transform.detach();mode='guide';collectorPose();guideDisplay();refit([0,1,2,3,4]);}
function selectMode(m){mode=m;transform.setMode(m==='rotate'?'rotate':'translate');transform.attach(collector);guideDisplay();refresh();$('hint').textContent='Drag the collector gizmo; all five runners refit to their new endpoints.';}
$('move').onclick=()=>selectMode('move');$('rotate').onclick=()=>selectMode('rotate');
$('undo').onclick=()=>restore(journal.undo());$('redo').onclick=()=>restore(journal.redo());$('reset').onclick=()=>{restore(makeState());record();};
for(const k of ['position','rotation'])for(let i=0;i<3;i++){const label=document.createElement('label'),input=document.createElement('input');label.textContent='XYZ'[i];input.type='number';input.step=k==='position'?5:5;input.id=k+i;label.append(input);$(k).append(label);input.onchange=()=>{if(!Number.isFinite(input.valueAsNumber)){input.value=state.pose[k][i];return;}state.pose[k][i]=input.valueAsNumber;collectorPose();guideDisplay();refit([0,1,2,3,4],true);record();};}
for(let i=0;i<5;i++)$('socket').add(new Option(i+1,i));
$('socket').onchange=()=>{changeSocket(state,selected,Number($('socket').value));guideDisplay();refit([0,1,2,3,4]);record();};
$('lock').onchange=()=>{state.runners[selected].locked=$('lock').checked;if(state.runners[selected].locked)transform.detach();guideDisplay();record();};
$('candidate').onchange=()=>{state.runners[selected].candidate=Number($('candidate').value);refit([selected]);record();};
$('isolate').onchange=$('welds').onchange=drawRoutes;
transform.addEventListener('dragging-changed',e=>{dragging=e.value;orbit.enabled=!dragging;if(!dragging&&dirty){clearTimeout(fitTimer);refit(mode==='guide'?[selected]:[0,1,2,3,4],true);dirty=false;record();}});
transform.addEventListener('objectChange',()=>{if(!dragging)return;dirty=true;if(mode==='guide'){const i=handles.indexOf(transform.object);if(i>=0)state.runners[selected].guides[i]=transform.object.position.toArray();}else{state.pose.position=collector.position.toArray();state.pose.rotation=[collector.rotation.x,collector.rotation.y,collector.rotation.z].map(deg);}guideDisplay();if(mode!=='guide'){for(let i=0;i<5;i++){routeGroups[i].visible=false;weldGroups[i].visible=false;}}clearTimeout(fitTimer);fitTimer=setTimeout(()=>refit(mode==='guide'?[selected]:[0,1,2,3,4],true),150);});
let down;const ray=new T.Raycaster();renderer.domElement.addEventListener('pointerdown',e=>{down=[e.clientX,e.clientY];});renderer.domElement.addEventListener('pointerup',e=>{if(dragging||transform.axis||!down||Math.hypot(e.clientX-down[0],e.clientY-down[1])>5)return;const rect=renderer.domElement.getBoundingClientRect();ray.setFromCamera(new T.Vector2((e.clientX-rect.left)/rect.width*2-1,-(e.clientY-rect.top)/rect.height*2+1),camera);if(mode==='guide'&&!state.runners[selected].locked){const hit=ray.intersectObjects(handles.filter(h=>h.visible))[0];if(hit){transform.setMode('translate');transform.attach(hit.object);return;}}const hit=ray.intersectObjects(routeGroups.filter(g=>g.visible),true)[0];if(hit){selected=routeGroups.indexOf(hit.object.parent);mode='guide';transform.detach();guideDisplay();refresh();drawRoutes();$('hint').textContent='Select an orange guide and drag its XYZ arrows.';}});
function view(name){const target=new T.Vector3(0,135,50),offset={perspective:[480,-560,470],front:[0,-800,0],top:[0,0,800],side:[800,0,0]}[name];camera.up.set(0,name==='top'?1:0,name==='top'?0:1);camera.position.copy(target).add(V(offset));orbit.target.copy(target);orbit.update();for(const k of ['perspective','front','top','side'])$(k).classList.toggle('active',k===name);}
for(const k of ['perspective','front','top','side'])$(k).onclick=()=>view(k);$('fit_view').onclick=()=>{const box=new T.Box3().setFromObject(flange);box.expandByObject(collector);for(const g of routeGroups)if(g.visible)box.expandByObject(g);const center=box.getCenter(new T.Vector3()),size=box.getSize(new T.Vector3()).length(),dir=camera.position.clone().sub(orbit.target).normalize();orbit.target.copy(center);camera.position.copy(center).addScaledVector(dir,size/Math.tan(rad(camera.fov/2))*.6);orbit.update();};
document.addEventListener('keydown',e=>{if(!(e.ctrlKey||e.metaKey)||/INPUT|SELECT|TEXTAREA/.test(e.target.tagName))return;if(e.key.toLowerCase()==='z'){e.preventDefault();$(e.shiftKey?'redo':'undo').click();}else if(e.key.toLowerCase()==='y'){e.preventDefault();$('redo').click();}});
new ResizeObserver(()=>{const w=$('view').clientWidth,h=$('view').clientHeight;renderer.setSize(w,h);camera.aspect=w/h;camera.updateProjectionMatrix();}).observe($('view'));
collectorPose();guideDisplay();view('perspective');refit([0,1,2,3,4]);renderer.setAnimationLoop(()=>{orbit.update();renderer.render(scene,camera);});
