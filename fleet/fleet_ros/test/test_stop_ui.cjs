// Executes source with mocked DOM/network only; never contacts a robot.
const fs=require('fs'),vm=require('vm'),assert=require('assert/strict');
const source=fs.readFileSync(process.argv[2]||require('path').join(__dirname,'../fleet_ros/web_server.py'),'utf8');
const html=source.match(/(?:_RAW_)?INDEX_HTML: str = """([\s\S]*?)"""/)[1];
const code=html.split('<script>')[1].split('function drawArena')[0];
function harness(){
 const nodes={},events={},timers=[],requests=[];
 const document={getElementById(id){return nodes[id]??=( {textContent:'',classList:{remove(){},add(){}},getContext(){return {}},addEventListener(k,fn){this[k]=fn}})},querySelectorAll(){return []},hidden:false};
 const context=vm.createContext({document,window:{addEventListener(k,fn){events[k]=fn}},setInterval(fn){timers.push(fn)},setTimeout,AbortSignal,fetch:async(url,opts)=>{requests.push({url,body:JSON.parse(opts.body)});return {ok:true,json:async()=>({control_token:'new',stop_latched:true})}},console});
 vm.runInContext(code,context);
 return {nodes,events,timers,requests,context};
}
(async()=>{
 let h=harness();await h.nodes.stopBtn.click();
 assert(h.requests.some(r=>r.url==='/api/stop'),'STOP must not depend on cached AUTO');
 h=harness();vm.runInContext("autoEnabled=true",h.context);await h.events.keydown({key:' ',preventDefault(){},repeat:false});
 assert(h.requests.some(r=>r.url==='/api/stop'),'Space must stop AUTO too');
 h=harness();vm.runInContext("controlToken='test';stopLatched=false;localStop=false",h.context);
 h.events.keydown({key:'w',preventDefault(){},repeat:false});
 await h.nodes.stopBtn.click();const after=h.requests.length;h.timers[0]();
 assert(!h.requests.slice(after).some(r=>r.body.vx||r.body.vy||r.body.wz),'Held keys cannot reissue motion after STOP');
 h=harness();h.context.fetch=async()=>{throw Error('offline')};await h.nodes.stopBtn.click();
 vm.runInContext("stopLatched=false;controlToken='fresh-status'",h.context);
 h.events.keydown({key:'w',preventDefault(){},repeat:false});h.timers[0]();
 assert.equal(vm.runInContext('keys.size',h.context),0,'Unconfirmed STOP must not be rearmed by status');
 h=harness();let resolveMode;
 h.context.fetch=async(url)=>url==='/api/mode'?new Promise(resolve=>{resolveMode=resolve}):({ok:true,json:async()=>({control_token:'stopped',stop_latched:true})});
 const mode=h.nodes.resumeManual.click();await h.nodes.stopBtn.click();
 resolveMode({ok:true,json:async()=>({control_token:'old-mode',stop_latched:false})});await mode;
 assert.equal(vm.runInContext('localStop',h.context),true,'Late mode acknowledgement cannot clear STOP intent');
 assert.equal(vm.runInContext('controlToken',h.context),'stopped');
 h=harness();let resolveStatus;
 const poll=html.slice(html.indexOf('setInterval(async () => {'),html.indexOf("    document.getElementById('robot').textContent"))+'\n  } catch(e){}\n},250);';
 vm.runInContext(poll,h.context);
 h.context.fetch=async(url)=>url==='/api/status'?new Promise(resolve=>{resolveStatus=resolve}):({ok:true,json:async()=>({control_token:'stopped',stop_latched:true})});
 const polling=h.timers.at(-1)();await h.nodes.stopBtn.click();
 resolveStatus({ok:true,json:async()=>({control_token:'old-status',stop_latched:false,auto_enabled:true})});await polling;
 assert.equal(vm.runInContext('controlToken',h.context),'stopped','Pre-STOP status cannot replace control generation');
 console.log('6 STOP UI regression cases passed; network mocked');
})().catch(e=>{console.error(e);process.exitCode=1});
