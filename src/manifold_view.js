import {angleInput,lengthInput,editedNumber,azimuthInput} from './numeric_controls.mjs';
import {buildPieceChain,materialisePieces,detachRunner,newPiece,MAX_PIECES} from './geometry/pieces.mjs';
import * as T from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {TransformControls} from 'three/addons/controls/TransformControls.js';
import {STLLoader} from 'three/addons/loaders/STLLoader.js';
import {OD,CLR,STOCK_SWEEP,stubLength,stubChain,HEAD,T3,source,socket,routePoints,fitRunner,clearance,guideError,add,rotate,makeState,changeSocket,history,dist} from './geometry/manifold.mjs';
import {compactDefaults,compactRoutes,inletJoint,flangeJoint,reconnectPieces,followMovedFixture,bestSplineRoutes,maxJointDeviation,routeDepth,v12Trial} from './geometry/compact.mjs';
import {topologyOf,hasLoop,loopTemplate,loopSeed} from './geometry/topology.mjs';
import {collectorPreset,specFor,localMouth,mouthClearance,mouthSpan,resizeMouths,radialInclination,commonRadialInclination,t3Frame,mergeRings,MERGE_OUTLET_RADIUS,collectorDepth,fixtureWithinEnvelope,withCollectorPreset,endMode,setEndMode,moveEndWorld,effectivePort} from './geometry/collector.mjs';
import {joint,straight,elbow} from './geometry/fabrication.mjs';
import {splineControls,splinePoint,splineSamples,polylineLength,seedSpline,seedSplineSegments,splineGuideSummary,nearestSplinePoint,grabSpline,moveSplineKnot,pullSpline,prepareTubeDrag,bendTubeDrag,twistHose,shortenHose,hoseShapeWarning,MAX_SPLINE_SEGMENTS} from './geometry/spline.mjs';
import {exportAssembly,parseAssembly,MAX_FILE_BYTES} from './geometry/assembly_io.mjs';
const $=id=>document.getElementById(id),V=p=>new T.Vector3(...p),rad=T.MathUtils.degToRad,deg=T.MathUtils.radToDeg;
const colors=[0x86b8d8,0xd4a26e,0x8fc0a5,0xb0a1df,0xd58992];
const scene=new T.Scene();scene.background=new T.Color(0x101820);
const camera=new T.PerspectiveCamera(40,1,1,8000);camera.up.set(0,0,1);
const renderer=new T.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(devicePixelRatio,2));$('view').append(renderer.domElement);
const orbit=new OrbitControls(camera,renderer.domElement);orbit.enableDamping=true;
const grid=new T.GridHelper(700,28,0x405461,0x263945);grid.rotation.x=Math.PI/2;grid.position.z=-80;scene.add(grid,new T.AxesHelper(70),new T.HemisphereLight(0xd8ebff,0x45515a,2.3));
for(const [xyz,intensity] of [[[300,-350,400],3], [[-300,450,180],1.5]]){const l=new T.DirectionalLight(0xffffff,intensity);l.position.set(...xyz);scene.add(l);}
const transform=new TransformControls(camera,renderer.domElement);transform.setSize(.75);transform.setRotationSnap(rad(1));scene.add(transform.getHelper());
const material=(color,extra={})=>new T.MeshStandardMaterial({color,roughness:.38,metalness:.22,...extra});
function clear(group){for(const o of [...group.children]){group.remove(o);o.traverse(m=>{m.geometry?.dispose();m.material?.dispose();});}}
function circleHole(shape,x,y,r){const h=new T.Path();h.absarc(x,y,r,0,Math.PI*2,true);shape.holes.push(h);}
function rectangle(w,h,cx=0,cy=0){const s=new T.Shape();s.moveTo(cx-w/2,cy-h/2);s.lineTo(cx+w/2,cy-h/2);s.lineTo(cx+w/2,cy+h/2);s.lineTo(cx-w/2,cy+h/2);s.closePath();return s;}
function extrude(shape,depth,color){return new T.Mesh(new T.ExtrudeGeometry(shape,{depth,bevelEnabled:false,curveSegments:48}),material(color));}
function ring(position,direction,color=0xe5eee9,radial=OD/2+.35){const g=new T.BufferGeometry().setFromPoints(Array.from({length:65},(_,i)=>new T.Vector3(radial*Math.cos(i*Math.PI/32),radial*Math.sin(i*Math.PI/32),0)));const o=new T.Line(g,new T.LineBasicMaterial({color,transparent:true,opacity:.95}));o.position.copy(V(position));o.quaternion.setFromUnitVectors(new T.Vector3(0,0,1),V(direction));return o;}
function tube(g,color,startPlane=null,endPlane=null,flushFlange=false){const curve=g.type==='straight'?new T.LineCurve3(V(g.start),V(g.end)):new (class extends T.Curve{getPoint(t){return V(g.point(t));}})();const segments=g.type==='straight'?1:Math.max(12,Math.ceil(g.sweep)),geometry=new T.TubeGeometry(curve,segments,OD/2,28,false);const pos=geometry.attributes.position;for(const [plane,centre,tangent,offset] of [[startPlane,g.start,g.startTangent,0],[endPlane,g.end,g.endTangent,segments*29]]){if(!plane)continue;const n=V(plane),c=V(centre),t=V(tangent);for(let j=0;j<29;j++){const k=offset+j,v=new T.Vector3().fromBufferAttribute(pos,k);v.addScaledVector(t,-v.clone().sub(c).dot(n)/t.dot(n));pos.setXYZ(k,v.x,v.y,v.z);}}if(flushFlange&&startPlane){const n=V(startPlane),c=V(g.start),t=V(g.startTangent);for(let k=29;k<pos.count;k++){const v=new T.Vector3().fromBufferAttribute(pos,k),d=v.clone().sub(c).dot(n);if(d<0&&v.distanceTo(c)<OD/2+OD*Math.tan(rad(10))) {v.addScaledVector(t,-d/t.dot(n));pos.setXYZ(k,v.x,v.y,v.z);}}}geometry.computeVertexNormals();return new T.Mesh(geometry,material(color,{side:T.DoubleSide}));}
function mitreRing(position,tangent,plane){const t=V(tangent),n=V(plane),c=V(position),u=new T.Vector3(1,0,0);if(Math.abs(t.dot(u))>.9)u.set(0,1,0);u.addScaledVector(t,-u.dot(t)).normalize();const v=new T.Vector3().crossVectors(t,u);const pts=Array.from({length:65},(_,i)=>{const a=i*Math.PI/32,p=u.clone().multiplyScalar((OD/2+.35)*Math.cos(a)).addScaledVector(v,(OD/2+.35)*Math.sin(a));p.addScaledVector(t,-p.dot(n)/t.dot(n));return p.add(c);});return new T.Line(new T.BufferGeometry().setFromPoints(pts),new T.LineBasicMaterial({color:0xffcd88}));}
const flangeShape=rectangle(HEAD.length,HEAD.height,HEAD.length/2-HEAD.datumX,HEAD.height/2-HEAD.portY);
HEAD.portX.forEach(x=>circleHole(flangeShape,x-HEAD.datumX,0,HEAD.portDia/2));
HEAD.boltRows.forEach(row=>row.x.forEach(x=>circleHole(flangeShape,x-HEAD.datumX,row.y-HEAD.portY,HEAD.boltDia/2)));
const flange=extrude(flangeShape,HEAD.thickness,0x71818e);flange.rotation.x=Math.PI/2;const head=new T.Group();head.add(flange);scene.add(head);
const collector=new T.Group();scene.add(collector);
const outlet=new T.Group(),collectorConcept=new T.Group(),collectorMouths=new T.Group();collector.add(collectorConcept,collectorMouths);
const plate=rectangle(T3.width,T3.height);const ap=rectangle(...T3.aperture);plate.holes.push(new T.Path(ap.getPoints()));const t3=extrude(plate,T3.thickness,0x85929c);t3.position.z=-T3.thickness;outlet.add(t3);
let collectorModelKey='',mouthSelected=0;
const mouthHandle=new T.Object3D();collector.add(mouthHandle);
const endMarkers=Array.from({length:5},(_,i)=>{const m=new T.Mesh(new T.SphereGeometry(8,16,12),new T.MeshBasicMaterial({color:0x41dfd0,depthTest:false}));m.renderOrder=6;m.visible=false;scene.add(m);return m;});
function updateEndMarkers(){for(let j=0;j<5;j++){const m=endMarkers[j],i=state.runners.findIndex(r=>r.socket===j);m.position.copy(V(socket(j,state.pose).position));m.visible=endMode(j,state.pose)==='drag'&&(!$('isolate').checked||i===selected);m.updateMatrixWorld(true);}}

function syncMouthHandle(){const p=localMouth(mouthSelected,state.pose);mouthHandle.position.copy(V(p.position));mouthHandle.quaternion.setFromUnitVectors(new T.Vector3(0,0,-1),V(p.direction));mouthHandle.updateMatrixWorld(true);}
function mergeMesh(rings){
 const pts=rings.flat(),n=rings[0].length,indices=[];
 for(let k=0;k<rings.length-1;k++)for(let j=0;j<n;j++){const a=k*n+j,b=k*n+(j+1)%n,c=a+n,d=b+n;indices.push(a,b,c,b,d,c);}
 const geo=new T.BufferGeometry();geo.setAttribute('position',new T.Float32BufferAttribute(pts.flat(),3));geo.setIndex(indices);geo.computeVertexNormals();return new T.Mesh(geo,material(0x8da0aa,{metalness:.6,roughness:.36,side:T.DoubleSide}));
}
function updateCollectorModel(){
 updateEndMarkers();const spec=specFor(state.pose),show=$('show_merge').checked,key=JSON.stringify([spec,mouthSelected,!!collectorMesh,show,spec.ports.some(p=>p.endMode==='fixed')?[state.pose.position,state.pose.rotation]:null]);if(key===collectorModelKey)return;collectorModelKey=key;clear(collectorConcept);clear(collectorMouths);
 const frame=t3Frame(state.pose);outlet.position.copy(V(frame.position));outlet.rotation.set(...frame.rotation.map(rad),'ZYX');
 if(collectorMesh)collectorMesh.visible=show&&spec.type==='v10';
 if(show&&(spec.type!=='v10'||!collectorMesh)){for(let i=0;i<5;i++)collectorConcept.add(mergeMesh(mergeRings(i,state.pose)));collectorConcept.add(ring([0,0,0],[0,0,-1],0xc0cbd0,MERGE_OUTLET_RADIUS));}
 for(let i=0;i<5;i++){const p=localMouth(i,state.pose),color=endMode(i,state.pose)==='drag'?0x41dfd0:endMode(i,state.pose)==='fixed'?0x79c98e:i===mouthSelected?0xffb154:0xe5eee9;collectorMouths.add(ring(p.position,p.direction,color));if(spec.type!=='v10')collectorMouths.add(new T.ArrowHelper(V(p.direction),V(p.position).addScaledVector(V(p.direction),-19),19,color,5,3));}
 $('asset_status').className=spec.type==='v10'&&!collectorMesh?'warn':'sub';$('asset_status').textContent=spec.type==='v10'?(collectorMesh?'Original V10 STL loaded':'Original V10 STL not loaded — provisional merge preview.'):'Provisional five-way visual merge · assumed round outlet, not fabrication geometry.';
}
let collectorMesh=null;
async function installCollector(data){
 if(data.byteLength!==2796384)throw Error('Wrong STL size; select the original V10 file');
 if(globalThis.crypto?.subtle){const hash=Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',data)),x=>x.toString(16).padStart(2,'0')).join('');if(hash!=='ce8c3030cc6d37186780ac7c90824c07927c48eb0d4c54a226630edf778f4809')throw Error('STL does not match original V10 checksum');}
 const geo=new STLLoader().parse(data);if(geo.attributes.position.count!==55926*3){geo.dispose();throw Error('Unexpected triangle count');}geo.computeVertexNormals();
 if(collectorMesh){collector.remove(collectorMesh);collectorMesh.geometry.dispose();collectorMesh.material.dispose();}
 collectorMesh=new T.Mesh(geo,material(0x879aa3));collector.add(collectorMesh);collectorModelKey='';updateCollectorModel();
 
}
async function loadCollector(){try{const response=await fetch('./assets/v10_5into1_clickfit_collector.stl');if(!response.ok)throw Error('STL missing');await installCollector(await response.arrayBuffer());}catch(e){if(!collectorMesh&&specFor(state.pose).type==='v10'){$('asset_status').className='warn';$('asset_status').textContent='Original STL not loaded — provisional merge preview. Select the original V10 STL below.';}}}
$('collector_file').onchange=async()=>{const file=$('collector_file').files[0];if(!file)return;try{await installCollector(await file.arrayBuffer());}catch(e){$('asset_status').className='warn';$('asset_status').textContent=e.message;}};
loadCollector();
let state={...makeState(),compact:{...compactDefaults}},selected=0,selectedPiece=-1,mode='guide',dragging=false,dirty=false,fitTimer=null;
let recentAttempts=[];
const journal=history(state),fits=Array.from({length:5},()=>({options:[],chain:null,poseKey:'',stale:false}));
const routeGroups=colors.map(()=>{const g=new T.Group();scene.add(g);return g;});
const splineGroups=colors.map(()=>{const g=new T.Group();scene.add(g);return g;});
const isSpline=r=>topologyOf(r)==='spline';
let showSplineKnots=false;
const guideGroup=new T.Group();scene.add(guideGroup);const handles=Array.from({length:MAX_SPLINE_SEGMENTS-1},()=>{const o=new T.Mesh(new T.SphereGeometry(6,16,12),new T.MeshBasicMaterial({color:0xffac48,depthTest:false}));o.renderOrder=4;guideGroup.add(o);return o;});
const guideLine=new T.Line(new T.BufferGeometry(),new T.LineBasicMaterial({color:0xffb65a,transparent:true,opacity:.85,depthTest:false}));guideLine.renderOrder=3;guideGroup.add(guideLine);
const loopGhost=new T.Group();scene.add(loopGhost);const loopAnchor=new T.Mesh(new T.SphereGeometry(7,18,12),new T.MeshBasicMaterial({color:0xffa548,depthTest:false}));loopAnchor.renderOrder=5;loopGhost.add(loopAnchor);const loopLine=new T.Line(new T.BufferGeometry(),new T.LineBasicMaterial({color:0xffa548,depthTest:false}));loopLine.renderOrder=4;loopGhost.add(loopLine);
const loopPreview=new T.Group();loopGhost.add(loopPreview);let loopPreviewKey="";
function syncLoopPreview(){const f=fits[selected];loopPreview.visible=loopGhost.visible&&(!f.chain||f.stale||f.poseKey!==poseKey(selected));}
const weldGroups=colors.map(()=>{const g=new T.Group();scene.add(g);return g;});
function collectorPose(){updateCollectorModel();if(!dragging)syncMouthHandle();for(const [group,pose] of [[collector,state.pose],[head,state.headPose]]){group.position.copy(V(pose.position));group.rotation.set(...pose.rotation.map(rad),'ZYX');group.updateMatrixWorld(true);}}
function poseKey(i){const r=state.runners[i];return JSON.stringify([state.headPose,socket(r.socket,state.pose),r.socket,state.compact,r.stub,topologyOf(r),r.loop,r.pieces,r.collectorDetached,r.guideTolerance,isSpline(r)?[r.guides,r.splineSegments]:null]);}
function optionsFor(i,s){if(isSpline(s.runners[i]))return s.runners[i].splineFitted?bestSplineRoutes(i,s,s.compact):[];return (s.compact.enabled||topologyOf(s.runners[i])!=='direct')?compactRoutes(i,s,s.compact):fitRunner(i,s);}
function refit(indices,resetChoice=false,prepared=null){for(const i of indices){const r=state.runners[i],f=fits[i],key=poseKey(i);if(isSpline(r)&&!prepared&&f.poseKey&&f.poseKey!==key)r.splineFitted=false;const options=prepared?prepared[i]:optionsFor(i,state);f.options=options;if(resetChoice)r.candidate=0;if(options.length){r.candidate=Math.min(r.candidate,options.length-1);f.chain=options[r.candidate].chain;f.poseKey=key;f.stale=false;}else{if(isSpline(r))r.splineFitted=false;f.stale=!isSpline(r)&&!!f.chain&&f.poseKey===key;if(!f.stale){f.chain=null;f.poseKey=key;}}}drawRoutes();refresh();}
// Reclose only on a completed fixture edit, never during a free drag or
// during ordinary piece editing. If closure fails, keep the explicit chain.
function refitMovedFixtures(indices){
 for(const i of indices){
  const r=state.runners[i];if(fits[i].chain&&!fits[i].stale&&fits[i].poseKey===poseKey(i))continue;const sol=followMovedFixture(i,state);
  if(sol)r.pieces=sol.pieces;
 }
 refit(indices,true);
}
function drawSpline(i){
 const g=splineGroups[i],r=state.runners[i];clear(g);if(!isSpline(r))return;
 const visible=!$('isolate').checked||i===selected;g.visible=visible;
 if(!visible||r.splineFitted&&fits[i].chain)return;
 const c=splineControls(i,state),curve=new (class extends T.Curve{getPoint(t){return V(splinePoint(c,t));}})();
 const mesh=new T.Mesh(new T.TubeGeometry(curve,Math.max(80,c.length*12),OD/2,16,false),material(colors[i],{transparent:true,opacity:i===selected?.82:.40,depthWrite:false,side:T.DoubleSide}));g.add(mesh);
}
function drawRoutes(){updateEndMarkers();for(let i=0;i<5;i++){const g=routeGroups[i],w=weldGroups[i],f=fits[i];clear(g);clear(w);const p=source(i,state),lead=stubChain(i,state),visibleChain=f.chain??(topologyOf(state.runners[i])==='pieces'?buildPieceChain(i,state):null),entry=visibleChain?.length?inletJoint(i,state,visibleChain[0]):null;for(const part of lead){const mesh=tube(part,i===selected&&selectedPiece===0?0xffae46:colors[i],null,entry?.deviation>.001?entry.planeNormal:null);mesh.userData.headStraight=true;mesh.userData.pieceIndex=0;g.add(mesh);if(!entry)w.add(ring(p.position,p.direction));}if(visibleChain?.length){visibleChain.forEach((part,j)=>{const prev=j?joint(visibleChain[j-1],part):entry,next=j<visibleChain.length-1?joint(part,visibleChain[j+1]):null;const mesh=tube(part,i===selected&&j+lead.length===selectedPiece?0xffae46:f.stale?0xa47d43:colors[i],prev?.deviation>.001?prev.planeNormal:null,next?.deviation>.001?next.planeNormal:null,j===0&&!lead.length);mesh.userData.pieceIndex=j+lead.length;if(!f.chain&&!state.runners[i].collectorDetached){mesh.material.transparent=true;mesh.material.opacity=.7;}g.add(mesh);if(j||lead.length||prev?.deviation>.001)w.add(prev.deviation>.001?mitreRing(part.start,part.startTangent,prev.planeNormal):ring(part.start,part.startTangent));});const end=visibleChain.at(-1);w.add(ring(end.end,end.endTangent,state.runners[i].collectorDetached?0xffae46:0xe5eee9));if(!f.chain){const geo=new T.BufferGeometry().setFromPoints([V(end.end),V(socket(state.runners[i].socket,state.pose).position)]),line=new T.Line(geo,new T.LineDashedMaterial({color:0xff8c85,dashSize:5,gapSize:4}));line.computeLineDistances();line.userData.openGap=true;g.add(line);}}const visible=!$('isolate').checked||i===selected;g.visible=visible;w.visible=visible&&$('welds').checked;drawSpline(i);}syncLoopPreview();}
function guideDisplay(){const r=state.runners[selected],loop=hasLoop(r)&&r.loop;loopGhost.visible=!!loop&&(mode==='guide'||mode.startsWith('loop_'));if(loop){loopGhost.position.copy(V(r.loop.position));loopGhost.rotation.set(...r.loop.rotation.map(rad),'ZYX');const local={...r.loop,position:[0,0,0],rotation:[0,0,0]},key=JSON.stringify([topologyOf(r),local]);
 if(key!==loopPreviewKey){const parts=loopTemplate(local,topologyOf(r));loopPreviewKey=key;loopLine.geometry.dispose();
 loopLine.geometry=new T.BufferGeometry().setFromPoints(parts.flatMap(g=>Array.from({length:25},(_,j)=>V(g.type==='elbow'?g.point(j/24):add(g.start,g.end.map((x,k)=>x-g.start[k]),j/24)))));
 clear(loopPreview);let n=0;for(const g of parts){const mesh=tube(g,g.type==='elbow'?[0xffb154,0xf18b48,0xe9c279][n++]:0xaa7955);mesh.material.transparent=true;mesh.material.opacity=.58;mesh.material.depthWrite=false;loopPreview.add(mesh,ring(g.start,g.startTangent,0xffdcab));}const end=parts.at(-1);loopPreview.add(ring(end.end,end.endTangent,0xffdcab));}
 syncLoopPreview();}const points=isSpline(r)?splineControls(selected,state).slice(0,-1).map(c=>c[3]):r.guides;handles.forEach((h,i)=>{if(points[i])h.position.copy(V(points[i]));h.scale.setScalar(isSpline(r)?1.2:1);h.visible=!!points[i]&&showSplineKnots&&mode==='guide'&&!r.locked&&!loop;});guideGroup.visible=mode==='guide'&&!loop&&topologyOf(r)!=='pieces';guideLine.visible=topologyOf(r)!=='pieces'&&(showSplineKnots||isSpline(r)&&r.splineFitted);guideLine.geometry.dispose();guideLine.geometry=new T.BufferGeometry().setFromPoints((isSpline(r)?splineSamples(selected,state):routePoints(selected,state)).map(V));}
function refreshCollector(){const spec=specFor(state.pose),p=effectivePort(mouthSelected,state.pose),span=mouthSpan(state.pose),gap=mouthClearance(state.pose);$('collector_type').value=spec.type;$('mouth_id').value=mouthSelected;
 const radial=commonRadialInclination(spec),radialDisabled=spec.ports.some(p=>p.endMode==='fixed');if(document.activeElement!==$('radial_tilt'))$('radial_tilt').value=radial===null?'':angleInput(radial,0,90);$('radial_tilt').disabled=$('radial_apply').disabled=radialDisabled;
 for(const [id,value] of [['collector_x',span[0]],['collector_y',span[1]],['collector_z',Math.max(...Array.from({length:5},(_,i)=>localMouth(i,state.pose).position[2]))],['mouth_tilt',p.tilt],['mouth_yaw',p.azimuth],['transition_len',spec.t3.transition]]){const el=$(id);if(document.activeElement!==el)el.value=id==='mouth_tilt'?angleInput(value,0,180):id==='mouth_yaw'?azimuthInput(value):value.toFixed(1);if(id!=='transition_len')el.disabled=spec.type==='v10'||(id.startsWith('collector_')?spec.ports.some(p=>p.endMode==='fixed'):endMode(mouthSelected,state.pose)==='fixed');}
 for(const [prefix,values] of [['mouth_position',p.position],['t3_offset',spec.t3.offset],['t3_rotation',spec.t3.rotation]])values.forEach((v,i)=>{const el=$(prefix+i);if(document.activeElement!==el)el.value=prefix==='t3_rotation'?angleInput(v,-500,500):v.toFixed(1);if(prefix==='mouth_position')el.disabled=spec.type==='v10'||endMode(mouthSelected,state.pose)==='fixed';});
 for(const id of ['mouth_move','mouth_rotate']){$(id).disabled=spec.type==='v10'||endMode(mouthSelected,state.pose)==='fixed';$(id).classList.toggle('active',mode===id);}const full=Math.max(collectorDepth(state),...fits.filter(f=>f.chain&&!f.stale).map(f=>routeDepth(f.chain,state)));$('collector_report').innerHTML='<span class="'+(gap<0?(state.mergeZone>0?'warn':'bad'):gap<state.compact.clearance?'warn':'good')+'">Mouth-centre separation margin '+gap.toFixed(1)+' mm'+(gap<0&&state.mergeZone>0?' (intentional merge allowance)':'')+'</span><br>Collector depth '+collectorDepth(state).toFixed(1)+' mm<br>'+(fits.every(f=>f.chain&&!f.stale)?'Complete envelope ':'Partial envelope ')+full.toFixed(1)+' mm'+(!fixtureWithinEnvelope(state,state.compact)?'<br><span class="warn">Collector outside active envelope</span>':'');}
function refresh(){refreshCollector();const pairs=clearance(fits.map(f=>f.chain),state),valid=fits.filter(f=>f.chain&&!f.stale).length,outside=pairs.filter(p=>p.clearance!==null),min=outside.length?Math.min(...outside.map(x=>x.clearance)):null;const target=state.compact.enabled||state.runners.some(isSpline)?state.compact.clearance:5,issues=outside.filter(p=>p.clearance<target),mergePairs=pairs.filter(p=>p.mergeClearance!==undefined&&p.mergeClearance!==null&&p.mergeClearance<target);
$('summary').innerHTML='<b class="'+(valid===5?'good':'warn')+'">'+valid+'/5 current routes fitted</b><br>'+ (min===null?'Clearance unavailable': '<span class="'+(min<0?'bad':min<target?'warn':'good')+'">Sampled minimum clearance '+min.toFixed(1)+' mm</span>')+(state.runners.some(r=>r.collectorDetached)?'<br>Detached runners excluded from fitted clearance checks.':'')+(state.mergeZone>0?'<br>'+mergePairs.length+' pair(s) within intentional '+state.mergeZone+' mm merge zone':'')+(issues.length?'<br>'+issues.map(p=>'R'+(p.a+1)+' ↔ R'+(p.b+1)+': '+p.clearance.toFixed(1)+' mm').join('<br>'):'');
$('runners').replaceChildren(...state.runners.map((r,i)=>{const b=document.createElement('button');b.className='runner'+(selected===i?' active':'');const f=fits[i];b.innerHTML='<span class="dot" style="background:#'+colors[i].toString(16).padStart(6,'0')+'"></span><span>Runner '+(i+1)+' → socket '+(r.socket+1)+(r.locked?' 🔒':'')+(endMode(r.socket,state.pose)==='fixed'?' · end fixed':endMode(r.socket,state.pose)==='drag'?' · end free':'')+'</span><span class="'+(r.collectorDetached||f.stale?'warn':f.chain?'good':'bad')+'">'+(r.collectorDetached?'Detached':f.stale?'Previous':f.chain?(f.chain.reduce((s,p)=>s+p.length,stubLength(i,state))).toFixed(0)+' mm':isSpline(r)?'Spline':'No fit')+'</span>';b.onclick=()=>{selected=i;selectedPiece=-1;$('spline_status').textContent='';$('piece_status').textContent='';mode='guide';transform.detach();guideDisplay();refresh();drawRoutes();$('hint').textContent='Drag the tube itself. Hold Shift to show control points.';};return b;}));
const r=state.runners[selected],f=fits[selected],em=endMode(r.socket,state.pose),edited=specFor(state.pose).ports.some(p=>p.endMode);$('end_toggle').textContent=em==='drag'?'Fix collector end':'Drag collector end';$('end_toggle').classList.toggle('active',em==='drag');$('end_status').textContent=em==='drag'?'Free to drag':em==='fixed'?'Fixed in space':'Attached to collector';$('merge_zone').value=state.mergeZone??0;$('socket').disabled=edited;$('collector_type').disabled=edited;$('edit_spline').textContent=hasLoop(r)?'Edit loop as spline':'Edit spline';$('edit_spline').disabled=r.locked||!!r.collectorDetached||!!worker;$('edit_spline').classList.toggle('active',isSpline(r));$('best_fit').disabled=!isSpline(r)||r.locked||!!worker;$('socket').value=r.socket;$('lock').checked=r.locked;$('candidate').replaceChildren(...f.options.map((c,i)=>new Option((i+1)+' — '+(c.length+stubLength(selected,state)).toFixed(1)+' mm',i)));$('candidate').value=r.candidate;$('candidate').disabled=!f.options.length;
$('runner_report').textContent=f.chain?(f.stale?'Previous fit · current guides not fitted · ':'')+(f.chain.reduce((s,p)=>s+p.length,stubLength(selected,state))).toFixed(1)+' mm · '+(f.chain.length+stubChain(selected,state).length)+' pieces · '+guideError(f.chain,r.guides).toFixed(1)+(hasLoop(r)?' mm RMS guide error (reference only) · ':' mm RMS guide error · ')+maxJointDeviation(f.chain,inletJoint(selected,state,f.chain[0])).toFixed(1)+'° max joint · '+routeDepth(f.chain,state).toFixed(1)+' mm depth':'No valid fit for current socket pose';
if(r.collectorDetached){const chain=buildPieceChain(selected,state),gap=chain.length?dist(chain.at(-1).end,socket(r.socket,state.pose).position):null;$('runner_report').textContent='Deliberately detached'+(gap===null?'':' · '+gap.toFixed(1)+' mm to socket')+' · closure disabled';}
$('hose_controls').hidden=!isSpline(r);$('hose_shorten').disabled=$('hose_twist').disabled=r.locked||!!worker;if(isSpline(r)){$('hose_length').placeholder=Math.round((polylineLength(splineSamples(selected,state))+stubLength(selected,state))*.9);const c=f.options[r.candidate],len=polylineLength(splineSamples(selected,state))+stubLength(selected,state);$('runner_report').textContent=f.chain&&c?.splineError?'Fitted: '+(c.length+stubLength(selected,state)).toFixed(1)+' mm · '+c.splineError.rms.toFixed(1)+' mm RMS / '+c.splineError.max.toFixed(1)+' mm max spline deviation · '+maxJointDeviation(f.chain,inletJoint(selected,state,f.chain[0])).toFixed(1)+'° joint':'Desired spline '+len.toFixed(1)+' mm · not fitted. Drag anywhere on the tube, then Best Fit.';}
const body=f.chain??(topologyOf(r)==='pieces'?buildPieceChain(selected,state):[]),stub=stubChain(selected,state),parts=[...stub,...body];$('parts').replaceChildren(...parts.map((p,i)=>{const x=document.createElement('div'),j=i;x.className='part'+(j===selectedPiece?' selected':'');x.textContent=(i+1)+'. '+p.type+' · '+p.length.toFixed(1)+' mm'+(p.type==='elbow'?' · '+p.sweep.toFixed(1)+'°':'')+(i?' · mitre '+joint(parts[i-1],p).mitreEach.toFixed(1)+'°/face':' · flange cut '+flangeJoint(selected,state,p).deviation.toFixed(1)+'°')+(p.type==='straight'&&p.length<10?' · short cut':'');x.onclick=()=>{selectedPiece=j;refreshPieceEditor();drawRoutes();refresh();};return x;}));refreshPieceEditor();
$('topology').value=topologyOf(r);$('topology').disabled=!!r.collectorDetached;$('piece_keep_ends').checked=!r.collectorDetached&&(r.keepEndsConnected??true);$('piece_keep_ends').disabled=r.locked||!!r.collectorDetached;
 $('piece_disconnect').disabled=r.locked||!!r.collectorDetached||!editableChain().length;
 $('piece_reconnect').disabled=r.locked||!editableChain().length;$('route_tweak').disabled=r.locked||!!worker||!editableChain().length;$('simplify_runner').disabled=!!worker||r.locked||!!r.collectorDetached||!f.chain||f.stale;$('optimise_paths').disabled=!!worker||!state.runners.some((x,i)=>!x.locked&&!x.collectorDetached&&fits[i].chain&&!fits[i].stale);
 $('disconnect_all').disabled=!state.runners.some((x,i)=>!x.locked&&!x.collectorDetached&&(fits[i].chain&&!fits[i].stale||topologyOf(x)==='pieces'&&x.pieces.length));
 $('reconnect_all').disabled=!state.runners.some(x=>x.collectorDetached&&!x.locked);$('guide_tol_label').hidden=topologyOf(r)!=='custom';$('guide_tol').value=r.guideTolerance??10;$('loop_controls').hidden=!hasLoop(r);if(r.loop)$('loop_span').value=r.loop.span;refreshBendClocking(r);for(const id of ['loop_move','loop_rotate','loop_auto','loop_span'])$(id).disabled=r.locked||!hasLoop(r);for(const id of ['loop_move','loop_rotate'])$(id).classList.toggle('active',mode===id);
for(const [prefix,pose] of [['',state.pose],['head_',state.headPose]])for(const k of ['position','rotation'])pose[k].forEach((v,i)=>{const el=$(prefix+k+i);if(document.activeElement!==el)el.value=k==='rotation'?angleInput(v,-360,360):v.toFixed(1);});
$('routing_mode').value=state.compact.enabled?'compact':'guide';for(const [id,key] of [['max_joint','maxDeviation'],['min_clearance','clearance'],['max_depth','maxDepth'],['max_width','maxWidth'],['max_height','maxHeight']])if(document.activeElement!==$(id))$(id).value=key==='maxDeviation'?angleInput(state.compact[key],0,10):state.compact[key];$('undo').disabled=!journal.canUndo();$('redo').disabled=!journal.canRedo();for(const id of ['move','rotate','head_move','head_rotate'])$(id).classList.toggle('active',mode===id);}
function snapshotAttempt(status='edit'){
 recentAttempts.push({at:new Date().toISOString(),status,state:structuredClone(state),runners:fits.map((f,i)=>({runner:i,socket:state.runners[i].socket,candidate:state.runners[i].candidate,candidateCount:f.options.length,status:f.stale?'previous_fit':f.chain?'fitted':'no_fit'}))});
 if(recentAttempts.length>20)recentAttempts.shift();
}
function record(){journal.record(state);refresh();snapshotAttempt();}
function ioStatus(message,error=false){$('assembly_io_status').className=error?'warn':'sub';$('assembly_io_status').textContent=message;}
$('save_assembly').onclick=()=>{
 if(dragging){ioStatus('Finish dragging before saving.',true);return;}
 try{
  const view={selected,mouthSelected,isolate:$('isolate').checked,welds:$('welds').checked,showMerge:$('show_merge').checked,camera:{position:camera.position.toArray(),target:orbit.target.toArray(),up:camera.up.toArray()}};
  const json=exportAssembly(state,fits,{view,assetLoaded:!!collectorMesh,status:{compact:$('compact_status').textContent,loop:$('loop_status').textContent,comparison:$('collector_comparison').textContent,spline:$('spline_status').textContent,searchRunning:!!worker},recentAttempts});
  const url=URL.createObjectURL(new Blob([json],{type:'application/json'})),a=document.createElement('a');a.href=url;a.download='manifold_assembly_'+new Date().toISOString().replace(/[:.]/g,'-')+'.json';document.body.append(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(url),1000);ioStatus('Assembly exported, including unsuccessful fits.');
 }catch(e){ioStatus(e.message,true);}
};
$('load_assembly').onclick=()=>$('assembly_file').click();
$('assembly_file').onchange=async()=>{
 const file=$('assembly_file').files[0];$('assembly_file').value='';if(!file)return;
 if(dragging){ioStatus('Finish dragging before loading.',true);return;}
 try{
  if(file.size>MAX_FILE_BYTES)throw Error('Assembly file too large');
  const loaded=parseAssembly(await file.text());
  if(dragging)throw Error('Finish dragging before loading.');
  // Resolve candidates before changing the live assembly; imported diagnostics are never executed.
  const prepared=loaded.state.runners.map((_,i)=>optionsFor(i,loaded.state));
  stopSearch('');clearTimeout(fitTimer);journal.record(state);
  selectedPiece=-1;state=loaded.state;$('spline_status').textContent='';dirty=false;transform.detach();mode='guide';fits.forEach(f=>Object.assign(f,{options:[],chain:null,poseKey:'',stale:false}));
  if(loaded.view){const v=loaded.view;selected=v.selected;mouthSelected=v.mouthSelected;$('isolate').checked=v.isolate;$('welds').checked=v.welds;$('show_merge').checked=v.showMerge??true;camera.position.copy(V(v.camera.position));camera.up.copy(V(v.camera.up));orbit.target.copy(V(v.camera.target));orbit.update();for(const k of ['perspective','front','top','side'])$(k).classList.remove('active');}
  $('collector_comparison').textContent='';collectorPose();guideDisplay();refit([0,1,2,3,4],false,prepared);record();
  ioStatus('Assembly loaded and refitted. Undo restores the previous assembly.');
 }catch(e){ioStatus('Load failed: '+e.message,true);}
};
function restore(s){selectedPiece=-1;stopSearch('');$('spline_status').textContent='';fits.forEach(f=>Object.assign(f,{options:[],chain:null,poseKey:'',stale:false}));state={...s,compact:s.compact??{...compactDefaults}};transform.detach();mode='guide';collectorPose();guideDisplay();refit([0,1,2,3,4]);}
let worker=null;
function stopSearch(message){if(worker&&message){snapshotAttempt(message);for(const id of ['manufacturing_status','piece_status'])if(/^(Tidying|Optimising paths|Closing runner)/.test($(id).textContent))$(id).textContent=message;}worker?.terminate();worker=null;$('compact_assembly').disabled=false;$('optimise_paths').disabled=false;$('route_tweak').disabled=state.runners[selected].locked||!editableChain().length;$('compare_collectors').disabled=false;$('cancel_compact').disabled=true;$('compact_status').textContent=message;$('loop_status').textContent=message;$('best_fit').disabled=!isSpline(state.runners[selected])||state.runners[selected].locked;$('edit_spline').disabled=state.runners[selected].locked||!!state.runners[selected].collectorDetached;}
function readSettings(){return {enabled:true,maxDeviation:editedNumber($('max_joint').valueAsNumber,state.compact.maxDeviation,v=>angleInput(v,0,10)),clearance:Math.max(0,Math.min(30,Number($('min_clearance').value)||0)),maxDepth:Math.max(0,Math.min(2000,Number($('max_depth').value)||0)),maxWidth:Math.max(0,Math.min(2000,Number($('max_width').value)||0)),maxHeight:Math.max(0,Math.min(2000,Number($('max_height').value)||0))};}
function startSpline(){
 const r=state.runners[selected];if(r.locked||r.collectorDetached||worker)return;transform.detach();mode='guide';
 if(!isSpline(r)){r.splineSegments=seedSplineSegments(selected,state,fits[selected].chain??(topologyOf(r)==='pieces'?buildPieceChain(selected,state):null));r.guides=splineGuideSummary(r.splineSegments);r.topology='spline';r.splineFitted=false;r.candidate=0;refit([selected]);record();}
 guideDisplay();drawRoutes();refresh();$('spline_status').textContent='Drag any part of the tube. Hold Shift to show existing control points.';$('hint').textContent='Drag the tube itself. Hold Shift to show control points; Best Fit is separate.';
}
$('edit_spline').onclick=startSpline;
function commitHoseEdit(controls,message){
 const r=state.runners[selected];stopSearch('');transform.detach();mode='guide';selectedPiece=-1;
 r.splineSegments=controls;r.guides=splineGuideSummary(controls);r.splineFitted=false;r.candidate=0;
 Object.assign(fits[selected],{options:[],chain:null,poseKey:poseKey(selected),stale:false});guideDisplay();drawRoutes();record();
 $('spline_status').textContent=message+(hoseShapeWarning(controls)?' '+hoseShapeWarning(controls):'');
}
$('hose_shorten').onclick=()=>{
 const r=state.runners[selected];if(!isSpline(r)||r.locked||dragging||worker)return;
 const c=splineControls(selected,state),length=polylineLength(splineSamples(selected,state)),stub=stubLength(selected,state);
 const input=$('hose_length'),target=Number.isFinite(input.valueAsNumber)?Math.max(1,input.valueAsNumber-stub):length*.9;
 const result=shortenHose(c,target);
 if(result.controls===c){$('spline_status').textContent='No shorter hose shape found at this target. Try twisting or flexing first.';return;}
 input.value='';commitHoseEdit(result.controls,'Hose shortened from '+Math.round(length+stub)+' to '+Math.round(result.length+stub)+' mm'+(result.length>target+5?' (limited by shape)':'')+'.');
};
$('hose_twist_angle').onchange=()=>{$('hose_twist_angle').value=angleInput($('hose_twist_angle').valueAsNumber,-180,180,45);};
$('hose_twist').onclick=()=>{
 const r=state.runners[selected];if(!isSpline(r)||r.locked||dragging||worker)return;
 const input=$('hose_twist_angle'),angle=angleInput(input.valueAsNumber,-180,180,45);input.value=angle;
 const result=twistHose(splineControls(selected,state),angle,$('hose_twist_axis').value);
 if(!result.fraction){$('spline_status').textContent='Twist limited by hose shape; try shortening or flexing first.';return;}
 commitHoseEdit(result.controls,'Hose twisted '+Math.round(angle*result.fraction)+'°'+(result.fraction<.999?' (limited by shape)':'')+'.');
};

function reviveSplineOptions(options){return options.map(c=>({...c,chain:c.chain.map(p=>{if(p.type==='straight')return straight(p.start,p.end);const a=rad(p.sweep),n=p.end.map((v,j)=>(v-p.start[j]-p.startTangent[j]*p.radius*Math.sin(a))/(p.radius*(1-Math.cos(a))));return elbow(p.start,p.startTangent,n,p.radius,p.sweep);})}));}
$('best_fit').onclick=()=>{
 const i=selected,r=state.runners[i];if(worker||!isSpline(r)||r.locked||dragging)return;
 const before=JSON.stringify(state),settings=readSettings();$('spline_status').textContent='Following the full drawn spline…';$('best_fit').disabled=true;$('edit_spline').disabled=true;$('compact_assembly').disabled=true;$('compare_collectors').disabled=true;$('cancel_compact').disabled=false;
 worker=new Worker(new URL('./compact_worker.js',import.meta.url),{type:'module'});
 worker.onerror=()=>{stopSearch('');$('spline_status').textContent='Best Fit worker failed; desired spline retained.';};
 worker.onmessage=({data})=>{
  if(data.type==='error'){stopSearch('');$('spline_status').textContent=data.message;return;}if(data.type!=='spline_result')return;
  stopSearch('');if(JSON.stringify(state)!==before||dragging){$('spline_status').textContent='Assembly changed; result discarded.';return;}
  if(!data.options.length){$('spline_status').textContent='No shape-preserving stock-bend fit found. Desired spline retained; widen tight bends or adjust joint limits.';return;}
  let options;try{options=reviveSplineOptions(data.options);}catch(e){$('spline_status').textContent='Best Fit reconstruction failed; spline retained.';return;}const f=fits[i];state.runners[i].splineFitted=true;state.runners[i].candidate=0;f.options=options;f.chain=options[0].chain;f.poseKey=poseKey(i);f.stale=false;
  guideDisplay();drawRoutes();record();$('spline_status').textContent='Best Fit: '+options[0].splineError.rms.toFixed(1)+' mm RMS deviation, '+options[0].orderedError.max.toFixed(1)+' mm max ordered deviation. Drag again to edit; fit will be cleared.';
 };
 worker.postMessage({action:'spline',state,index:i,settings});
};
$('routing_mode').onchange=()=>{stopSearch('');state.compact={...readSettings(),enabled:$('routing_mode').value==='compact'};refit([0,1,2,3,4],true);record();};
for(const id of ['max_joint','min_clearance','max_depth','max_width','max_height'])$(id).onchange=()=>{if(id==='max_joint')$(id).value=angleInput($(id).valueAsNumber,0,10);stopSearch('');state.compact={...readSettings(),enabled:state.compact.enabled};if(state.compact.enabled||state.runners.some(r=>topologyOf(r)!=='direct'))refit([0,1,2,3,4],true);record();};
$('cancel_compact').onclick=()=>{$('spline_status').textContent='Search cancelled; desired spline retained.';stopSearch('Search cancelled. Assembly unchanged.');$('collector_comparison').textContent='Search cancelled; assembly unchanged.';};
$('compact_assembly').onclick=()=>{if(worker)return;if(state.runners.some(r=>isSpline(r)||topologyOf(r)==='pieces')){$('compact_status').textContent='Fit each spline or edited piece chain individually; compact assembly search is for guide/loop topologies.';return;}const before=JSON.stringify(state),settings=readSettings();$('compact_assembly').disabled=true;$('cancel_compact').disabled=false;$('compact_status').textContent='Searching runner candidates…';worker=new Worker(new URL('./compact_worker.js',import.meta.url),{type:'module'});worker.onerror=()=>stopSearch('Search worker failed; assembly unchanged.');worker.onmessage=({data})=>{if(data.type==='progress'){$('compact_status').textContent=data.done<5?'Runner candidates '+data.done+'/5':'Checking compatible socket assignments…';return;}if(data.type==='error'){stopSearch(data.message);return;}const result=data.result;if(JSON.stringify(state)!==before||dragging){stopSearch('Assembly edited during search; result discarded.');return;}if(!result.ok){stopSearch(result.reason+'; previous assembly retained.');return;}state.compact=settings;result.assignments.forEach((a,i)=>Object.assign(state.runners[i],a));guideDisplay();refit([0,1,2,3,4]);record();stopSearch('Compatible candidate found: '+result.depth.toFixed(1)+' mm runner depth; '+result.nodes+' search nodes.');};worker.postMessage({state,settings});};
function editableChain(){const r=state.runners[selected];return (fits[selected].stale?null:fits[selected].chain)??(topologyOf(r)==='pieces'?buildPieceChain(selected,state):[]);}
// Optimisation works on the complete currently fitted chain, including any
// automatically generated connector, rather than re-generating the routes.
function manufacturingEntries(includeOpen=false){
 return state.runners.map((r,i)=>{
  const f=fits[i],body=f.stale?null:f.chain;
  if(body?.length&&!r.collectorDetached)return materialisePieces(i,state,body);
  if(includeOpen&&topologyOf(r)==='pieces'&&r.pieces.length)return materialisePieces(i,state);
  return null;
 });
}
function startManufacturing(action){
 if(worker||dragging)return;const index=selected,isTidy=action==='tidy'||action==='simplify',status=$(isTidy?'manufacturing_status':'piece_status'),before=JSON.stringify(state);
 let entries;try{entries=manufacturingEntries(!isTidy);}catch(e){status.textContent='Cannot adopt current geometry: '+e.message;return;}
 if(!isTidy&&(!entries[index]?.length||state.runners[index].locked))return;
 if(action==='simplify'&&(!entries[index]?.length||state.runners[index].locked))return;
 if(isTidy&&!entries.some((p,i)=>p?.length&&!state.runners[i].locked))return;
 transform.detach();mode='guide';$('compact_assembly').disabled=$('optimise_paths').disabled=$('route_tweak').disabled=$('compare_collectors').disabled=true;$('cancel_compact').disabled=false;
 status.textContent=isTidy?'Tidying fitted routes without changing their shape…':'Closing runner while allowing routing tweaks and checking nearby tubes…';
 worker=new Worker(new URL('./compact_worker.js',import.meta.url),{type:'module'});
 worker.onerror=()=>{stopSearch('');status.textContent='Manufacturing search failed. Original assembly retained.';};
 worker.onmessage=({data})=>{
  if(data.type==='tidy_progress'){status.textContent='Optimising paths '+data.done+'/'+data.total+'…';return;}
  if(data.type==='error'){stopSearch('');status.textContent=data.message;return;}
  if(data.type!==(isTidy?'tidy_result':'reconnect_route_result'))return;
  if(JSON.stringify(state)!==before||dragging){stopSearch('');status.textContent='Assembly changed during search; result discarded.';return;}
  const changes=isTidy?data.changes:data.result?[{i:index,pieces:data.result.pieces}]:[];
  stopSearch('');
  if(!changes.length){refresh();status.textContent=isTidy?'No manufacturing improvement within shape and clearance limits. Existing paths retained.':'No clearance-aware connection found. Original route retained.';return;}
  for(const c of changes){const r=state.runners[c.i];r.stub=0;r.pieces=c.pieces;r.topology='pieces';delete r.collectorDetached;r.splineFitted=false;r.candidate=0;}
  selectedPiece=-1;guideDisplay();refit(changes.map(c=>c.i),true);record();
  if(isTidy){
   const removed=changes.reduce((n,c)=>n+c.before.pieces-c.after.pieces,0),cutsBefore=changes.reduce((n,c)=>n+c.before.cuts,0),cutsAfter=changes.reduce((n,c)=>n+c.after.cuts,0),max=Math.max(...changes.map(c=>c.shape.max));
   status.textContent=changes.length+' runner(s) improved · '+removed+' fewer pieces / welds · estimated cuts '+cutsBefore+' → '+cutsAfter+' · max path change '+max.toFixed(1)+' mm.';
  }else{
   const r=data.result;status.textContent='Runner '+(index+1)+' reconnected · maximum path change '+r.shape.max.toFixed(1)+' mm'+(Number.isFinite(r.minClearance)&&r.minClearance<0?' · existing overlap remains ('+r.minClearance.toFixed(1)+' mm).':'.');
  }
 };
 worker.postMessage({action:isTidy?'tidy':action,index,state,entries,settings:state.compact,only:action==='simplify'?index:null});
}
$('optimise_paths').onclick=()=>startManufacturing('tidy');
$('simplify_runner').onclick=()=>startManufacturing('simplify');
$('route_tweak').onclick=()=>startManufacturing('reconnect_route');
function selectedSpec(){
 if(selectedPiece<0)return null;
 try{return adoptPieces()[selectedPiece]??null;}catch{return null;}
}
function pieceFields(){const bend=$('piece_type').value==='elbow';$('piece_bend_fields').hidden=!bend;$('piece_length_label').hidden=bend;$('piece_clock_hint').textContent=bend?'Clock rotates the bend and all following pieces.':'Clock rotates all following pieces around this straight’s axis.';}
function refreshPieceEditor(){
 const r=state.runners[selected],spec=selectedSpec(),manual=topologyOf(r)==='pieces';
 $('piece_editor').hidden=!spec&&!manual;
 if(!spec&&!manual)return;
 $('piece_label').textContent=spec?'Piece '+(selectedPiece+1)+(manual&&selectedPiece<r.pieces.length?' · explicit':' · edit to adopt fitted pieces'):'No piece selected · add a straight or bend';
 if(spec){$('piece_type').value=spec.type;$('piece_length').value=lengthInput(spec.length);$('piece_sweep').value=angleInput(spec.sweep,1,STOCK_SWEEP,STOCK_SWEEP);$('piece_roll').value=angleInput(spec.roll);$('piece_mitre').value=angleInput(spec.mitre,0,state.compact.maxDeviation);$('piece_mitre_roll').value=angleInput(spec.mitreRoll);}
 $('piece_sweep').max=Math.floor(STOCK_SWEEP);$('piece_mitre').max=Math.floor(state.compact.maxDeviation);pieceFields();$('piece_joint_hint').textContent=selectedPiece===0?'Head flange: full angle cut on the tube; clock chooses the tilt direction.':'Joint angle is shared between adjacent tube faces.';$('piece_apply').disabled=$('piece_delete').disabled=!spec||r.locked;$('piece_before').disabled=$('piece_after').disabled=r.locked;
 $('piece_mitre').disabled=$('piece_mitre_roll').disabled=r.locked||!spec||selectedPiece<0;
}
function adoptPieces(){
 const r=state.runners[selected],chain=editableChain(),lead=stubChain(selected,state).length;
 if(topologyOf(r)==='pieces'&&selectedPiece<r.pieces.length+lead)return materialisePieces(selected,state);
 return materialisePieces(selected,state,chain);
}
function enterPieceMode(){
 const r=state.runners[selected];if(r.locked){refresh();return;}
 try{const parts=adoptPieces();r.pieces=parts.length?parts:[newPiece()];}catch(e){$('spline_status').textContent=e.message;refresh();return;}
 r.stub=0;r.topology='pieces';r.candidate=0;r.splineFitted=false;selectedPiece=0;stopSearch('');transform.detach();mode='guide';guideDisplay();refit([selected],true);record();
}
function formPiece(original=null){
 const type=$('piece_type').value,prior=original?.type===type?original:null;
 const read=(id,key,normalise)=>editedNumber($(id).valueAsNumber,prior?.[key],normalise);
 const mitre=read('piece_mitre','mitre',v=>angleInput(v,0,state.compact.maxDeviation)),mitreRoll=read('piece_mitre_roll','mitreRoll',v=>angleInput(v)),roll=read('piece_roll','roll',v=>angleInput(v));
 return type==='straight'?{type,length:read('piece_length','length',v=>lengthInput(v)),roll,mitre,mitreRoll}:{type:'elbow',sweep:read('piece_sweep','sweep',v=>angleInput(v,1,STOCK_SWEEP,STOCK_SWEEP)),roll,mitre,mitreRoll};
}
function editPiece(action){
 const r=state.runners[selected];if(r.locked)return;
 try{
  let parts=adoptPieces(),nextSelected=selectedPiece;const j=selectedPiece,spec=formPiece(action==='apply'?parts[j]:null);
  if(action==='apply'){if(j<0||j>=parts.length)return;parts[j]=spec;}
  else if(action==='delete'){if(j<0||j>=parts.length)return;parts.splice(j,1);nextSelected=Math.min(j,parts.length-1);}
  else if(action!=='reconnect'){if(parts.length>=MAX_PIECES)throw Error('Maximum '+MAX_PIECES+' editable pieces');const at=j<0?parts.length:j+(action==='after'?1:0);parts.splice(at,0,spec);nextSelected=at;}
  const connected=action==='reconnect'||(!r.collectorDetached&&(r.keepEndsConnected??true));
  if(connected){
   const trial={...state,runners:[...state.runners]};trial.runners[selected]={...r,stub:0};
   const solution=reconnectPieces(selected,trial,parts,action==='delete'?-1:nextSelected,state.compact);
   if(!solution){$('piece_status').textContent='No connected solution found. Original geometry retained. Disconnect the runner to make unrestricted edits.';return;}
   parts=solution.pieces;
  }
  stopSearch('');transform.detach();mode='guide';selectedPiece=nextSelected;r.stub=0;r.pieces=parts;r.topology='pieces';if(action==='reconnect')delete r.collectorDetached;r.splineFitted=false;r.candidate=0;guideDisplay();refit([selected],true);record();
  $('piece_status').textContent=connected?'Both ends connected. Other pieces adjusted; check assembly clearance.':r.collectorDetached?'Detached runner updated; collector closure remains disabled.':fits[selected].chain?'Edited stock pieces retained; collector connection fitted.':'Open runner: edited pieces retained; dashed line shows unresolved collector connection.';
 }catch(e){$('piece_status').textContent=e.message;}
}
$('piece_type').onchange=pieceFields;
for(const [id,normalise] of [['piece_length',v=>lengthInput(v)],['piece_sweep',v=>angleInput(v,1,STOCK_SWEEP,STOCK_SWEEP)],['piece_roll',v=>angleInput(v)],['piece_mitre',v=>angleInput(v,0,state.compact.maxDeviation)],['piece_mitre_roll',v=>angleInput(v)]]){
 $(id).onchange=()=>{if(Number.isFinite($(id).valueAsNumber))$(id).value=normalise($(id).valueAsNumber);};
}

$('piece_keep_ends').onchange=()=>{const r=state.runners[selected];if(r.locked||r.collectorDetached)return;r.keepEndsConnected=$('piece_keep_ends').checked;record();};
for(const [id,action] of [['piece_apply','apply'],['piece_before','before'],['piece_after','after'],['piece_delete','delete'],['piece_reconnect','reconnect']])$(id).onclick=()=>editPiece(action);
function disconnectRunners(indices){
 if(dragging)return;stopSearch('');transform.detach();mode='guide';const changed=[],failed=[];
 for(const i of indices){
  const r=state.runners[i];if(r.collectorDetached||r.locked)continue;
  try{const next=detachRunner(i,state,fits[i].stale?null:fits[i].chain);if(!next){failed.push(i+1);continue;}state.runners[i]=next;changed.push(i);}catch{failed.push(i+1);}
 }
 if(changed.length){guideDisplay();refit(changed,true);record();}else refresh();
 $('piece_status').textContent=(changed.length?changed.length+' runner(s) detached; existing geometry retained. ':'')+(failed.length?'Could not detach R'+failed.join(', R')+'.':'');
}
$('piece_disconnect').onclick=()=>disconnectRunners([selected]);
$('disconnect_all').onclick=()=>disconnectRunners([0,1,2,3,4]);
$('reconnect_all').onclick=()=>{
 if(dragging)return;stopSearch('');transform.detach();mode='guide';const changed=[],failed=[];
 for(let i=0;i<5;i++){const r=state.runners[i];if(!r.collectorDetached||r.locked)continue;
  const sol=reconnectPieces(i,state,r.pieces,-1,state.compact);
  if(!sol){failed.push(i+1);continue;}r.pieces=sol.pieces;delete r.collectorDetached;r.candidate=0;changed.push(i);
 }
 if(changed.length){guideDisplay();refit(changed,true);record();}else refresh();
 $('piece_status').textContent=(changed.length?changed.length+' runner(s) reconnected. ':'')+(failed.length?'Still detached: R'+failed.join(', R')+'.':'');
};
function selectLoop(m){if(!hasLoop(state.runners[selected])||state.runners[selected].locked)return;mode=m;guideDisplay();transform.setMode(m==='loop_rotate'?'rotate':'translate');transform.attach(loopGhost);refresh();$('hint').textContent='Drag or rotate the orange return bend; its shape is preserved.';}
for(const id of ['loop_move','loop_rotate'])$(id).onclick=()=>selectLoop(id);
$('topology').onchange=()=>{selectedPiece=-1;if(state.runners[selected].collectorDetached){refresh();return;}if($('topology').value==='pieces'){enterPieceMode();return;}if($('topology').value==='spline'){startSpline();return;}stopSearch('');const r=state.runners[selected];delete r.splineFitted;delete r.splineSegments;r.topology=$('topology').value;r.candidate=0;if(hasLoop(r))r.loop=loopSeed(selected,state,r.topology,0,r.topology==='loop'?35:0,0,1,true);transform.detach();mode='guide';guideDisplay();refit([selected],true);record();if(hasLoop(r)&&!r.locked&&!fits[selected].chain)$('loop_auto').click();};
$('guide_tol').onchange=()=>{state.runners[selected].guideTolerance=Math.max(1,Math.min(50,Number($('guide_tol').value)||10));refit([selected],true);record();};
// Slider movement is a visual-only preview until its change event. One
// completed adjustment triggers connector search and one undo snapshot.
function refreshBendClocking(r){
 const count=topologyOf(r)==='u_turn'?2:3;
 $('bend_roll_row_2').hidden=count===2;
 $('reset_bend_rolls').disabled=r.locked||!hasLoop(r);
 for(let j=0;j<3;j++){
  const v=angleInput(r.loop?.rolls?.[j]??0),slider=$('bend_roll_'+j),num=$('bend_roll_num_'+j);
  slider.disabled=num.disabled=r.locked||!hasLoop(r)||j>=count;
  if(document.activeElement!==slider)slider.value=v;
  if(document.activeElement!==num)num.value=v;
 }
}
function previewClocking(j,value){
 const r=state.runners[selected];if(!hasLoop(r)||!r.loop||r.locked||!Number.isFinite(value))return false;
 const count=topologyOf(r)==='u_turn'?2:3;if(j>=count)return false;
 const v=angleInput(value);
 if((r.loop.rolls?.[j]??0)===v)return false;
 stopSearch('');transform.detach();mode='guide';r.loop.rolls??=Array(count).fill(0);r.loop.rolls[j]=v;
 $('bend_roll_'+j).value=$('bend_roll_num_'+j).value=v;
 routeGroups[selected].visible=weldGroups[selected].visible=false;guideDisplay();$('loop_status').textContent='Clocking preview · release to fit connectors.';return true;
}
function finishClocking(){
 const r=state.runners[selected];if(!hasLoop(r)||r.locked)return;
 guideDisplay();refit([selected],true);record();
 $('loop_status').textContent=fits[selected].chain?'Articulated loop fitted.':'No connector fit at this pose. Articulated loop retained; move or rotate it, or adjust clocking.';
}
for(let j=0;j<3;j++){
 const slider=$('bend_roll_'+j),num=$('bend_roll_num_'+j);
 slider.oninput=()=>previewClocking(j,slider.valueAsNumber);
 slider.onchange=()=>finishClocking();
 num.onchange=()=>{if(previewClocking(j,num.valueAsNumber))finishClocking();else{num.value=angleInput(state.runners[selected].loop?.rolls?.[j]??0);refreshBendClocking(state.runners[selected]);}};
}
$('reset_bend_rolls').onclick=()=>{
 const r=state.runners[selected];if(!hasLoop(r)||!r.loop||r.locked)return;
 stopSearch('');transform.detach();mode='guide';r.loop.rolls=Array(topologyOf(r)==='u_turn'?2:3).fill(0);finishClocking();
};
$('loop_span').onchange=()=>{const r=state.runners[selected];if(!r.loop)return;r.loop.span=Math.max(0,Math.min(250,Number($('loop_span').value)||0));guideDisplay();refit([selected],true);record();};
$('loop_auto').onclick=()=>{if(worker||!hasLoop(state.runners[selected])||state.runners[selected].locked)return;const index=selected,before=JSON.stringify(state),settings=readSettings();$('compact_assembly').disabled=true;$('cancel_compact').disabled=false;$('loop_status').textContent='Searching loop poses with current bend clocking…';worker=new Worker(new URL('./compact_worker.js',import.meta.url),{type:'module'});worker.onerror=()=>stopSearch('Loop search failed; assembly unchanged.');worker.onmessage=({data})=>{if(data.type==='error'){stopSearch(data.message);return;}if(data.type!=='loop_result')return;if(JSON.stringify(state)!==before||dragging){stopSearch('Assembly edited during search; result discarded.');return;}if(!data.config){stopSearch('No loop fit found; adjust pose, clocking, span or socket.');return;}state.runners[index].loop=data.config;state.runners[index].candidate=0;transform.detach();mode='guide';guideDisplay();refit([index]);record();stopSearch('Loop position found.');};worker.postMessage({action:'loop',state,index,settings});};
function ensureEndSpline(i){
 const r=state.runners[i];if(topologyOf(r)==='pieces')return;if(!isSpline(r)||r.splineFitted&&fits[i].chain){r.splineSegments=seedSplineSegments(i,state,fits[i].chain??(topologyOf(r)==='pieces'?buildPieceChain(i,state):null));r.guides=splineGuideSummary(r.splineSegments);r.topology='spline';r.splineFitted=false;r.candidate=0;}
}
function updateEndSpline(i){
 const r=state.runners[i];if(topologyOf(r)==='pieces'){Object.assign(fits[i],{options:[],chain:null,poseKey:poseKey(i),stale:false});return;}r.splineSegments=splineControls(i,state);r.guides=splineGuideSummary(r.splineSegments);r.splineFitted=false;r.candidate=0;
 Object.assign(fits[i],{options:[],chain:null,poseKey:poseKey(i),stale:false});
}
function unlockEnd(i){
 const j=state.runners[i].socket,oldType=specFor(state.pose).type;
 state.pose=setEndMode(state.pose,j,'drag');if(state.mergeZone===undefined)state.mergeZone=57;
 mouthSelected=j;if(oldType==='v10')$('spline_status').textContent='V10 converted to editable mouth geometry; original inlet poses retained.';
}
$('end_toggle').onclick=()=>{
 if(dragging)return;stopSearch('');transform.detach();mode='guide';const i=selected,j=state.runners[i].socket;mouthSelected=j;
 if(endMode(j,state.pose)==='drag'){state.pose=setEndMode(state.pose,j,'fixed');$('spline_status').textContent='Collector end fixed in world space.';}
 else{unlockEnd(i);$('spline_status').textContent='Drag the turquoise end marker directly. Use Fix collector end when ready.';}
 collectorPose();guideDisplay();drawRoutes();record();
};
$('merge_zone').onchange=()=>{stopSearch('');state.mergeZone=Math.max(0,Math.min(200,Number($('merge_zone').value)||0));record();};
function editCollector(mutator,indices=[0,1,2,3,4]){stopSearch('');const free=indices.filter(i=>endMode(state.runners[i].socket,state.pose)==='drag');for(const i of free)ensureEndSpline(i);const spec=structuredClone(specFor(state.pose));mutator(spec);state.pose.collector=spec;for(const i of free)updateEndSpline(i);collectorPose();guideDisplay();const legacy=indices.filter(i=>!free.includes(i)||topologyOf(state.runners[i])==='pieces');if(legacy.length)refitMovedFixtures(legacy);else drawRoutes();record();}
$('collector_type').onchange=()=>{stopSearch('');state.pose=withCollectorPreset(state.pose,$('collector_type').value);transform.detach();mode='guide';collectorPose();guideDisplay();refitMovedFixtures([0,1,2,3,4]);record();};
for(let i=0;i<5;i++)$('mouth_id').add(new Option(i+1,i));
function selectMouth(m){if(specFor(state.pose).type==='v10'||endMode(mouthSelected,state.pose)==='fixed')return;stopSearch('');mode=m;selected=state.runners.findIndex(r=>r.socket===mouthSelected);if(endMode(mouthSelected,state.pose)!=='drag'){unlockEnd(selected);collectorPose();record();}syncMouthHandle();transform.setMode(m==='mouth_move'?'translate':'rotate');transform.attach(mouthHandle);guideDisplay();refresh();drawRoutes();$('hint').textContent='Move or rotate this free end. Fix it when ready, then Best Fit.';}
$('mouth_id').onchange=()=>{mouthSelected=Number($('mouth_id').value);updateCollectorModel();if(mode.startsWith('mouth_')&&endMode(mouthSelected,state.pose)!=='fixed')selectMouth(mode);else{if(mode.startsWith('mouth_')){transform.detach();mode='guide';guideDisplay();}refreshCollector();}};
$('mouth_move').onclick=()=>selectMouth('mouth_move');$('mouth_rotate').onclick=()=>selectMouth('mouth_rotate');
$('show_merge').onchange=updateCollectorModel;
for(const [i,id] of ['collector_x','collector_y','collector_z'].entries())$(id).onchange=()=>{const n=$(id).valueAsNumber;if(Number.isFinite(n)&&!specFor(state.pose).ports.some(p=>p.endMode==='fixed'))editCollector(s=>resizeMouths(s,i,Math.max(0,Math.min(500,n))));};
for(const [id,key,lo,hi] of [['mouth_tilt','tilt',0,180],['mouth_yaw','azimuth',-360,360]])$(id).onchange=()=>{const n=$(id).valueAsNumber;if(Number.isFinite(n)&&endMode(mouthSelected,state.pose)!=='fixed'){const v=angleInput(n,lo,hi);$(id).value=v;editCollector(s=>s.ports[mouthSelected][key]=v,[state.runners.findIndex(r=>r.socket===mouthSelected)]);}};
$('radial_tilt').onchange=()=>{const n=$('radial_tilt').valueAsNumber;if(Number.isFinite(n))$('radial_tilt').value=angleInput(n,0,90);};
$('radial_apply').onclick=()=>{
 const n=$('radial_tilt').valueAsNumber;if(!Number.isFinite(n)||specFor(state.pose).ports.some(p=>p.endMode==='fixed'))return;
 // Preserve drawn path while changing only endpoint tangents, even for fitted runners.
 stopSearch('');transform.detach();mode='guide';
 for(let i=0;i<5;i++){if(!isSpline(state.runners[i]))ensureEndSpline(i);}
 const spec=structuredClone(specFor(state.pose));$('radial_tilt').value=angleInput(n,0,90);radialInclination(spec,angleInput(n,0,90));state.pose.collector=spec;
 for(let i=0;i<5;i++)updateEndSpline(i);
 collectorPose();guideDisplay();const explicit=state.runners.flatMap((r,i)=>topologyOf(r)==='pieces'?[i]:[]);if(explicit.length)refitMovedFixtures(explicit);else drawRoutes();record();$('spline_status').textContent='All mouth inclinations updated. Explicit pieces retained; use Best Fit on desired splines.';
};
$('transition_len').onchange=()=>{const n=$('transition_len').valueAsNumber;if(Number.isFinite(n))editCollector(s=>s.t3.transition=Math.max(0,Math.min(150,n)),[]);};
for(const prefix of ['mouth_position','t3_offset','t3_rotation'])for(let i=0;i<3;i++){const label=document.createElement('label'),input=document.createElement('input');label.textContent='XYZ'[i];input.type='number';input.step=prefix==='t3_rotation'?1:5;if(prefix==='t3_rotation'){input.min=-500;input.max=500;}input.id=prefix+i;label.append(input);$(prefix).append(label);input.onchange=()=>{const n=input.valueAsNumber;if(!Number.isFinite(n)||prefix==='mouth_position'&&endMode(mouthSelected,state.pose)==='fixed')return;editCollector(s=>{const arr=prefix==='mouth_position'?s.ports[mouthSelected].position:s.t3[prefix==='t3_offset'?'offset':'rotation'];arr[i]=prefix==='t3_rotation'?angleInput(n,-500,500):Math.max(-500,Math.min(500,n));input.value=arr[i];},prefix==='mouth_position'?[state.runners.findIndex(r=>r.socket===mouthSelected)]:[]);};}
for(const id of ['t3_move','t3_rotate'])$(id).onclick=()=>{mode=id;transform.setMode(id.endsWith('rotate')?'rotate':'translate');transform.attach(outlet);guideDisplay();refresh();$('hint').textContent='Position the T3 independently of the inlet mouths.';};
$('v12_trial').onclick=()=>{stopSearch('');restore(v12Trial());record();$('collector_comparison').textContent='Loaded tested V12 trial; Undo restores previous layout.';};

$('compare_collectors').onclick=()=>{if(worker)return;if(specFor(state.pose).ports.some(p=>p.endMode)){$('collector_comparison').textContent='Free/fixed ends retained; preset comparison unavailable until reset or undo.';return;}if(state.runners.some(r=>isSpline(r)||topologyOf(r)==='pieces')){$('collector_comparison').textContent='Collector comparison is unavailable while spline or explicit-piece runners are present.';return;}const before=JSON.stringify(state),settings=readSettings(),box=$('collector_comparison');$('compare_collectors').disabled=true;$('compact_assembly').disabled=true;$('cancel_compact').disabled=false;box.textContent='Comparing collector presets…';worker=new Worker(new URL('./compact_worker.js',import.meta.url),{type:'module'});worker.onerror=()=>{stopSearch('Comparison failed');box.textContent='Comparison failed; assembly unchanged.';};worker.onmessage=({data})=>{if(data.type==='compare_progress'){box.textContent=data.preset.toUpperCase()+' — '+(data.done<5?'runner candidates '+data.done+'/5':'checking combinations');return;}if(data.type==='error'){stopSearch(data.message);box.textContent=data.message;return;}if(data.type!=='compare_result')return;stopSearch('Comparison complete.');box.replaceChildren();for(const r of data.results){const row=document.createElement('div');row.className='row';row.textContent=r.type.toUpperCase()+': '+(r.ok?r.depth.toFixed(1)+' mm complete envelope':'No compatible fit')+' · fixture '+r.fixtureDepth.toFixed(1)+' mm';if(r.ok){const b=document.createElement('button');b.textContent='Use';b.onclick=()=>{if(JSON.stringify(state)!==before){box.textContent='Assembly changed; run comparison again.';return;}state.pose=withCollectorPreset(state.pose,r.type);state.compact=settings;r.assignments.forEach((a,i)=>Object.assign(state.runners[i],a));transform.detach();mode='guide';collectorPose();guideDisplay();refit([0,1,2,3,4]);record();box.textContent=r.type.toUpperCase()+' applied.';};row.append(b);}box.append(row);}};worker.postMessage({action:'compare',state,settings});};
function selectMode(m){mode=m;transform.setMode(m.endsWith('rotate')?'rotate':'translate');transform.attach(m.startsWith('head_')?head:collector);guideDisplay();refresh();$('hint').textContent='Drag the fixture gizmo; all five runners refit to their new endpoints.';}
for(const id of ['move','rotate','head_move','head_rotate'])$(id).onclick=()=>selectMode(id);
$('undo').onclick=()=>restore(journal.undo());$('redo').onclick=()=>restore(journal.redo());$('reset').onclick=()=>{restore(makeState());record();};
for(const [prefix,key] of [['','pose'],['head_','headPose']])for(const k of ['position','rotation'])for(let i=0;i<3;i++){const label=document.createElement('label'),input=document.createElement('input');label.textContent='XYZ'[i];input.type='number';input.step=k==='rotation'?1:5;if(k==='rotation'){input.min=-360;input.max=360;}input.id=prefix+k+i;label.append(input);$(prefix+k).append(label);input.onchange=()=>{const pose=state[key];if(!Number.isFinite(input.valueAsNumber)){input.value=pose[k][i];return;}pose[k][i]=k==='rotation'?angleInput(input.valueAsNumber,-360,360):input.valueAsNumber;input.value=pose[k][i];collectorPose();guideDisplay();refitMovedFixtures([0,1,2,3,4]);record();};}
for(let i=0;i<5;i++)$('socket').add(new Option(i+1,i));
$('socket').onchange=()=>{if(specFor(state.pose).ports.some(p=>p.endMode)){refresh();return;}changeSocket(state,selected,Number($('socket').value));guideDisplay();refitMovedFixtures([0,1,2,3,4]);record();};
$('lock').onchange=()=>{state.runners[selected].locked=$('lock').checked;if(state.runners[selected].locked)transform.detach();guideDisplay();if(state.compact.enabled)refit([selected],true);record();};
$('candidate').onchange=()=>{const r=state.runners[selected];r.candidate=Number($('candidate').value);if(isSpline(r)){const f=fits[selected],c=f.options[r.candidate];if(c){f.chain=c.chain;drawRoutes();record();}}else{refit([selected]);record();}};
$('isolate').onchange=$('welds').onchange=drawRoutes;
transform.addEventListener('dragging-changed',e=>{dragging=e.value;orbit.enabled=!dragging;if(!dragging&&dirty){clearTimeout(fitTimer);if(mode.startsWith('t3_')){dirty=false;record();return;}if(mode.startsWith('mouth_')){syncMouthHandle();if(topologyOf(state.runners[selected])==='pieces')refitMovedFixtures([selected]);else drawRoutes();dirty=false;record();return;}if(mode==='guide'||mode.startsWith('loop_'))refit([selected],true);else refitMovedFixtures([0,1,2,3,4]);dirty=false;record();}});
transform.addEventListener('objectChange',()=>{if(!dragging)return;dirty=true;if(mode==='guide'){const i=handles.indexOf(transform.object);if(i>=0)state.runners[selected].guides[i]=transform.object.position.toArray();}else if(mode.startsWith('mouth_')){if(endMode(mouthSelected,state.pose)!=='drag')return;ensureEndSpline(selected);const spec=structuredClone(specFor(state.pose)),p=spec.ports[mouthSelected];
 if(mode==='mouth_move')p.position=mouthHandle.position.toArray().map(x=>Math.max(-500,Math.min(500,x)));
 else{const n=new T.Vector3(0,0,-1).applyQuaternion(mouthHandle.quaternion);p.tilt=Math.min(180,deg(Math.acos(T.MathUtils.clamp(-n.z,-1,1))));if(Math.hypot(n.x,n.y)>1e-6)p.azimuth=deg(Math.atan2(n.y,n.x));}
 state.pose.collector=spec;updateEndSpline(selected);updateCollectorModel();drawRoutes();
 }else if(mode.startsWith('t3_')){const spec=structuredClone(specFor(state.pose));spec.t3.offset=outlet.position.toArray();spec.t3.offset[2]+=spec.t3.transition;spec.t3.rotation=[outlet.rotation.x,outlet.rotation.y,outlet.rotation.z].map(deg);state.pose.collector=spec;updateCollectorModel();}else if(mode.startsWith('loop_')){const r=state.runners[selected];r.loop.position=loopGhost.position.toArray();r.loop.rotation=[loopGhost.rotation.x,loopGhost.rotation.y,loopGhost.rotation.z].map(deg);}else{const group=mode.startsWith('head_')?head:collector,pose=mode.startsWith('head_')?state.headPose:state.pose;pose.position=group.position.toArray();pose.rotation=[group.rotation.x,group.rotation.y,group.rotation.z].map(deg);updateCollectorModel();}guideDisplay();if(mode.startsWith('loop_')||mode.startsWith('mouth_')){if(!state.runners[selected].collectorDetached){routeGroups[selected].visible=false;weldGroups[selected].visible=false;}}else if(mode!=='guide'&&!mode.startsWith('t3_')){for(let i=0;i<5;i++){const show=!!state.runners[i].collectorDetached&&!mode.startsWith('head_')&&(!$('isolate').checked||i===selected);routeGroups[i].visible=show;weldGroups[i].visible=show&&$('welds').checked;for(const o of routeGroups[i].children)if(o.userData.openGap)o.visible=false;}}clearTimeout(fitTimer);if(!mode.startsWith('t3_')&&!mode.startsWith('mouth_')&&!state.compact.enabled&&!state.runners.some(r=>topologyOf(r)==='pieces')&&topologyOf(state.runners[selected])==='direct')fitTimer=setTimeout(()=>refit((mode==='guide'||mode.startsWith('loop_'))?[selected]:[0,1,2,3,4],true),150);});
// Grab any visible runner surface; an exact cubic split creates a movable
// knot at the grabbed centreline location. Shift exposes existing knots.
let splineDrag=null;const splineRay=new T.Raycaster(),splinePlane=new T.Plane();
function splinePointer(e){const rect=renderer.domElement.getBoundingClientRect();splineRay.setFromCamera(new T.Vector2((e.clientX-rect.left)/rect.width*2-1,-(e.clientY-rect.top)/rect.height*2+1),camera);}
const canvas=renderer.domElement;
function runnerFromHit(hit){let o=hit?.object;while(o){const a=routeGroups.indexOf(o),b=splineGroups.indexOf(o);if(a>=0||b>=0)return a>=0?a:b;if(o===head||o===collector)return -1;o=o.parent;}return -1;}
function setKnotVisibility(v){if(showSplineKnots===v)return;showSplineKnots=v;guideDisplay();guideGroup.updateMatrixWorld(true);}
document.addEventListener('keydown',e=>{if(e.key==='Shift')setKnotVisibility(true);});
document.addEventListener('keyup',e=>{if(e.key==='Shift')setKnotVisibility(false);});
window.addEventListener('blur',()=>setKnotVisibility(false));
let endDrag=null;const endPlane=new T.Plane();
canvas.addEventListener('pointerdown',e=>{
 if(e.button!==0||dragging||transform.axis||e.shiftKey)return;
 splinePointer(e);const marker=splineRay.intersectObjects(endMarkers.filter(m=>m.visible))[0];let j=marker?endMarkers.indexOf(marker.object):-1;
 if(j<0){const hit=splineRay.intersectObjects([...routeGroups.filter(g=>g.visible),...splineGroups.filter(g=>g.visible),head,collector],true)[0],i=runnerFromHit(hit);if(i<0)return;const k=state.runners[i].socket;if(endMode(k,state.pose)!=='drag'||hit.point.distanceTo(V(socket(k,state.pose).position))>OD/2+12)return;j=k;}
 const i=state.runners.findIndex(r=>r.socket===j),anchor=V(socket(j,state.pose).position);
 endPlane.setFromNormalAndCoplanarPoint(camera.getWorldDirection(new T.Vector3()),anchor);const p=splineRay.ray.intersectPlane(endPlane,new T.Vector3());if(!p)return;
 e.preventDefault();e.stopImmediatePropagation();stopSearch('');transform.detach();mode='guide';selected=i;mouthSelected=j;
 endDrag={pointer:e.pointerId,runner:i,socket:j,anchor,origin:p.clone(),screen:[e.clientX,e.clientY],changed:false};dragging=true;orbit.enabled=false;canvas.setPointerCapture(e.pointerId);guideDisplay();refresh();
},true);
canvas.addEventListener('pointermove',e=>{
 if(!endDrag||e.pointerId!==endDrag.pointer)return;e.preventDefault();e.stopImmediatePropagation();if(!endDrag.changed&&Math.hypot(e.clientX-endDrag.screen[0],e.clientY-endDrag.screen[1])<3)return;
 splinePointer(e);const p=splineRay.ray.intersectPlane(endPlane,new T.Vector3());if(!p)return;p.sub(endDrag.origin).add(endDrag.anchor);
 const i=endDrag.runner;ensureEndSpline(i);state.pose=moveEndWorld(state.pose,endDrag.socket,p.toArray());updateEndSpline(i);updateCollectorModel();guideDisplay();if(!endDrag.changed||topologyOf(state.runners[i])==='pieces')drawRoutes();else drawSpline(i);endDrag.changed=true;$('spline_status').textContent='Free collector end moved. Fix it when ready.';
},true);
function finishEndDrag(e){if(!endDrag||e.pointerId!==endDrag.pointer)return;e.preventDefault();e.stopImmediatePropagation();const changed=endDrag.changed,i=endDrag.runner;endDrag=null;dragging=false;orbit.enabled=true;if(canvas.hasPointerCapture(e.pointerId))canvas.releasePointerCapture(e.pointerId);if(changed){if(topologyOf(state.runners[i])==='pieces')refitMovedFixtures([i]);record();}else refresh();}
canvas.addEventListener('pointerup',finishEndDrag,true);canvas.addEventListener('pointercancel',finishEndDrag,true);canvas.addEventListener('lostpointercapture',finishEndDrag,true);
canvas.addEventListener('pointerdown',e=>{
 if(e.button!==0||mode!=='guide'||transform.axis||dragging)return;
 setKnotVisibility(e.shiftKey);splinePointer(e);
 let i=selected,pieceHit=-1,handle=e.shiftKey&&isSpline(state.runners[i])?splineRay.intersectObjects(handles.filter(h=>h.visible))[0]:null;
 if(e.shiftKey&&!handle)return; // legacy Shift + guide selection keeps XYZ gizmo
 if(!handle){
  const hit=splineRay.intersectObjects([...routeGroups.filter(g=>g.visible),...splineGroups.filter(g=>g.visible),head,collector],true)[0];i=runnerFromHit(hit);if(i<0||hit.object.userData.headStraight)return;pieceHit=hit.object.userData.pieceIndex??-1;
  const r=state.runners[i];if(r.locked||!isSpline(r)&&topologyOf(r)!=='direct')return;
  const controls=isSpline(r)&&!(r.splineFitted&&fits[i].chain)?splineControls(i,state):seedSplineSegments(i,state,fits[i].chain);
  const grab=grabSpline(controls,nearestSplinePoint(controls,hit.point.toArray()));
  handle={grab};
 }
 const r=state.runners[i];if(r.locked)return;
 const grab=handle.grab??{controls:splineControls(i,state),knot:handles.indexOf(handle.object)+1};
 const anchor=V(grab.controls[grab.knot-1][3]);splinePlane.setFromNormalAndCoplanarPoint(camera.getWorldDirection(new T.Vector3()),anchor);
 const p=splineRay.ray.intersectPlane(splinePlane,new T.Vector3());if(!p)return;
 e.preventDefault();e.stopImmediatePropagation();stopSearch('');transform.detach();selected=i;mode='guide';
 splineDrag={pointer:e.pointerId,runner:i,pieceHit,controls:grab.controls,knot:grab.knot,bend:prepareTubeDrag(grab.controls,grab.knot,{precise:e.shiftKey}),anchor,origin:p.clone(),screen:[e.clientX,e.clientY],precise:e.shiftKey,changed:false};
 dragging=true;orbit.enabled=false;canvas.setPointerCapture(e.pointerId);
 // Clicking without moving only selects the runner; do not change its geometry.
 guideDisplay();refresh();drawRoutes();
},true);
canvas.addEventListener('pointermove',e=>{
 if(!splineDrag||e.pointerId!==splineDrag.pointer)return;e.preventDefault();e.stopImmediatePropagation();
 if(!splineDrag.changed&&Math.hypot(e.clientX-splineDrag.screen[0],e.clientY-splineDrag.screen[1])<3)return;
 splinePointer(e);const p=splineRay.ray.intersectPlane(splinePlane,new T.Vector3());if(!p)return;
 p.sub(splineDrag.origin).add(splineDrag.anchor);
 const headNormal=V(rotate([0,1,0],state.headPose.rotation)),headOrigin=V(state.headPose.position),depth=p.clone().sub(headOrigin).dot(headNormal);if(depth<0)p.addScaledVector(headNormal,-depth);
 const i=splineDrag.runner,r=state.runners[i],bent=bendTubeDrag(splineDrag.bend,p.sub(splineDrag.anchor).toArray());if(!splineDrag.changed&&bent.fraction<.001){$('spline_status').textContent='Tube flex limited; try moving a broader section.';return;}r.topology='spline';r.splineSegments=bent.controls;r.guides=splineGuideSummary(r.splineSegments);r.splineFitted=false;r.candidate=0;
 Object.assign(fits[i],{options:[],chain:null,poseKey:poseKey(i),stale:false});const first=!splineDrag.changed;splineDrag.changed=true;guideDisplay();if(first)drawRoutes();else drawSpline(i);$('spline_status').textContent=bent.fraction<.99?'Tube flex limited by shape. Try shortening or twisting.':'Tube flexed; Best Fit when ready.';
},true);
function finishSplineDrag(e){if(!splineDrag||e.pointerId!==splineDrag.pointer)return;e.preventDefault();e.stopImmediatePropagation();const changed=splineDrag.changed;selectedPiece=changed?-1:splineDrag.pieceHit;splineDrag=null;dragging=false;orbit.enabled=true;if(canvas.hasPointerCapture(e.pointerId))canvas.releasePointerCapture(e.pointerId);if(changed){record();const w=hoseShapeWarning(splineControls(selected,state));if(w)$('spline_status').textContent+=' '+w;}else{drawRoutes();refresh();}}
canvas.addEventListener('pointerup',finishSplineDrag,true);canvas.addEventListener('pointercancel',finishSplineDrag,true);canvas.addEventListener('lostpointercapture',finishSplineDrag,true);
let down;const ray=new T.Raycaster();renderer.domElement.addEventListener('pointerdown',e=>{down=[e.clientX,e.clientY];});renderer.domElement.addEventListener('pointerup',e=>{if(dragging||transform.axis||!down||Math.hypot(e.clientX-down[0],e.clientY-down[1])>5)return;const rect=renderer.domElement.getBoundingClientRect();ray.setFromCamera(new T.Vector2((e.clientX-rect.left)/rect.width*2-1,-(e.clientY-rect.top)/rect.height*2+1),camera);if(loopGhost.visible&&!state.runners[selected].locked&&ray.intersectObject(loopAnchor).length){selectLoop('loop_move');return;}if(mode==='guide'&&topologyOf(state.runners[selected])!=='pieces'&&!isSpline(state.runners[selected])&&!state.runners[selected].locked){const hit=ray.intersectObjects(handles.filter(h=>h.visible))[0];if(hit){transform.setMode('translate');transform.attach(hit.object);return;}}const hit=ray.intersectObjects([...routeGroups.filter(g=>g.visible),...splineGroups.filter(g=>g.visible),head,collector],true)[0];if(hit){let ancestor=hit.object;while(ancestor&&ancestor!==head&&ancestor!==collector&&!routeGroups.includes(ancestor)&&!splineGroups.includes(ancestor))ancestor=ancestor.parent;if(ancestor===head){selectMode('head_move');return;}if(ancestor===collector){selectMode('move');return;}if(!routeGroups.includes(ancestor)&&!splineGroups.includes(ancestor))return;selected=routeGroups.includes(ancestor)?routeGroups.indexOf(ancestor):splineGroups.indexOf(ancestor);selectedPiece=hit.object.userData.pieceIndex??-1;$('spline_status').textContent='';mode='guide';transform.detach();guideDisplay();refresh();drawRoutes();$('hint').textContent='Drag the tube itself. Hold Shift to show control points.';}});
function view(name){const target=new T.Vector3(0,135,50),offset={perspective:[480,-560,470],front:[0,-800,0],top:[0,0,800],side:[800,0,0]}[name];camera.up.set(0,name==='top'?1:0,name==='top'?0:1);camera.position.copy(target).add(V(offset));orbit.target.copy(target);orbit.update();for(const k of ['perspective','front','top','side'])$(k).classList.toggle('active',k===name);}
for(const k of ['perspective','front','top','side'])$(k).onclick=()=>view(k);$('fit_view').onclick=()=>{const box=new T.Box3().setFromObject(flange);box.expandByObject(collector);if(loopGhost.visible)box.expandByObject(loopGhost);for(const g of [...routeGroups,...splineGroups])if(g.visible)box.expandByObject(g);const center=box.getCenter(new T.Vector3()),size=box.getSize(new T.Vector3()).length(),dir=camera.position.clone().sub(orbit.target).normalize();orbit.target.copy(center);camera.position.copy(center).addScaledVector(dir,size/Math.tan(rad(camera.fov/2))*.6);orbit.update();};
document.addEventListener('keydown',e=>{if(!(e.ctrlKey||e.metaKey)||/INPUT|SELECT|TEXTAREA/.test(e.target.tagName))return;if(e.key.toLowerCase()==='z'){e.preventDefault();$(e.shiftKey?'redo':'undo').click();}else if(e.key.toLowerCase()==='y'){e.preventDefault();$('redo').click();}});
new ResizeObserver(()=>{const w=$('view').clientWidth,h=$('view').clientHeight;renderer.setSize(w,h);camera.aspect=w/h;camera.updateProjectionMatrix();}).observe($('view'));
collectorPose();guideDisplay();view('perspective');refit([0,1,2,3,4]);snapshotAttempt('initial');renderer.setAnimationLoop(()=>{orbit.update();renderer.render(scene,camera);});
