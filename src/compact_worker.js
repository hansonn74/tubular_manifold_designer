import {compactAssembly} from './geometry/compact.mjs';
self.onmessage=async({data})=>{try{const result=await compactAssembly(data.state,data.settings,{progress:(done,total)=>self.postMessage({type:'progress',done,total})});self.postMessage({type:'result',result});}catch(e){self.postMessage({type:'error',message:e.message});}};
