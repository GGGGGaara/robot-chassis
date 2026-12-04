// Offline DOM harness: no browser, network, ROS or robot connection.
const fs=require('fs'), vm=require('vm'), assert=require('assert');
const path=require('path');
const html=fs.readFileSync(path.resolve(__dirname,'../../realtime_mapping_usage/fixed_map_path_preview.html'),'utf8');
const elements=new Map(),calls=[];
const context2d=new Proxy({}, {get:(o,k)=>o[k]||(()=>{})});
function element(id){
  if(!elements.has(id))elements.set(id,{value:id==='#coordinate-frame'?'relative':'0',classList:{toggle(){}},
    getContext:()=>context2d,getBoundingClientRect:()=>({left:0,top:0,width:100,height:100})});
  return elements.get(id);
}
const sandbox={document:{querySelector:element},console,setInterval:()=>0,
  Image:class{constructor(){this.complete=true;}set src(_){this.onload?.();}},
  fetch:async(url,options)=>{
    const body=options?.body?JSON.parse(options.body):null;calls.push({url,body});
    let value;
    if(url==='/meta')value={width:100,height:100,resolution:.1,origin:[0,0]};
    else if(url==='/state')value={pose:{x:1,y:1,yaw:0},fresh:true,age_s:0,navigation:{enabled:false}};
    else if(url==='/plan')value={goal:body.goal,points:[[1,1],body.goal],route_kind:'target_guide',straight_distance_m:1};
    else if(url==='/navigate')value={accepted:true,goal:body.goal};
    else throw Error('Unexpected offline fetch '+url);
    return {ok:true,json:async()=>value};
  }};
vm.createContext(sandbox);vm.runInContext(html.match(/<script>([\s\S]*?)<\/script>/)[1],sandbox);
(async()=>{
  await new Promise(setImmediate);await new Promise(setImmediate);
  await element('#map').onclick({clientX:60,clientY:20});
  assert.equal(element('#coordinate-frame').value,'map');
  assert.equal(Number(element('#forward').value),6);assert.equal(Number(element('#leftward').value),8);
  await element('#coordinates').onsubmit({preventDefault(){}});
  assert.deepStrictEqual(calls.filter(v=>v.url==='/navigate').at(-1).body,{live:true,goal:[6,8]});
  console.log('PASS: live map selection updates X/Y and submits that same absolute goal. No network or hardware used.');
})().catch(error=>{console.error(error);process.exitCode=1;});
