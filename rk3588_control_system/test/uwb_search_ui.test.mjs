import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';
const html=fs.readFileSync(new URL('../frontend/mobile-preview-kimi-k26.html',import.meta.url),'utf8');
const functions=html.slice(html.indexOf('function uwbFollowIsStarting()'),html.indexOf('function renderDriveMode()'))
 +html.slice(html.indexOf('function followSelectionBlocker()'),html.indexOf('function renderBeaconCalibration()'));
function ui(follow={}){
 const elements=new Map();const el=id=>{if(!elements.has(id))elements.set(id,{textContent:'',disabled:false,dataset:{},classList:{toggle(){}},setAttribute(){}});return elements.get(id);};
 const calls=[];let handler;
 const box={window:{},MantaFollowFusion:{selectionBlocker:()=>null,requiresRelease:()=>false},document:{activeElement:null},followPositionBusy:false,lastSideFollowMode:'left',driveModeGeneration:0,state:{driveMode:'auto',connected:true,controlLink:true,uwb:{online:false,fresh:false},uwbFollow:follow},
  $:el,$$:()=>[],pageCanControl:()=>true,renderRelativePosition(){},localize:zh=>zh,showToast:message=>calls.push(['toast',message]),
  ensureTransport:()=>({startUwbFollow:async()=>{calls.push(['start']);return {searching:true};},stopUwbFollow:()=>{calls.push(['stop']);return Promise.resolve();}})};
 const context=vm.createContext(box);vm.runInContext(functions,context);
 box.$=id=>{const node=el(id);if(id==='#driveFollowSwitch')node.addEventListener=(_event,fn)=>handler=fn;return node;};
 const start=html.indexOf('$("#driveFollowSwitch").addEventListener("click",function(){');
 const end=html.indexOf('\n  });',start)+'\n  });'.length;
 vm.runInContext(html.slice(start,end),context);
 return {box,context,calls,el,click:()=>handler()};
}
test('the follow switch submits a search request even without UWB',async()=>{
 const u=ui();u.click();await new Promise(r=>setImmediate(r));
 assert.equal(u.calls.filter(([n])=>n==='start').length,1);assert.ok(u.calls.some(([n,m])=>n==='toast'&&m.includes('搜索 UWB')));
});
test('search state displays a stop action and clicking it cancels instead of restarting',()=>{
 const u=ui({active:false,status:'awaiting_signal',reason:'awaiting_trusted_uwb',followRequested:true,autoResumePending:true});
 vm.runInContext('renderUwbFollow()',u.context);
 assert.equal(u.el('#driveFollowSwitchLabel').textContent,'停止搜索');
 assert.match(u.el('#driveFollowSwitchStatus').textContent,/搜索 UWB/);
 assert.equal(u.el('#driveFollowSwitch').disabled,false);
 u.click();assert.equal(u.calls.filter(([n])=>n==='stop').length,1);assert.equal(u.calls.filter(([n])=>n==='start').length,0);
});

test('switching to manual mode cancels a pending search',async()=>{
 const u=ui({active:false,status:'awaiting_signal',followRequested:true,autoResumePending:true});
 u.box.renderDriveMode=()=>{};u.box.renderArmControl=()=>{};
 vm.runInContext(html.slice(html.indexOf('function setDriveMode('),html.indexOf('function renderUwbFollow(')),u.context);
 vm.runInContext("setDriveMode('manual')",u.context);await new Promise(r=>setImmediate(r));
 assert.equal(u.box.state.driveMode,'manual');assert.equal(u.calls.filter(([n])=>n==='stop').length,1);
});

for(const [source,target] of [['stereo','swimmer'],['stereo','swim_cap'],['stereo','face'],['stereo','vessel'],['uwb','swimmer'],['uwb+vision','vessel']]){
 test('manual start and stop stay available with no initial signal: '+source+'/'+target,async()=>{
  const u=ui(),expected={source,target};
  u.box.state.transportMode='live';
  u.box.MantaFollowFusion.startOptions=()=>({continuous:true,expected_observation:expected});
  u.box.MantaFollowFusion.startBlocked=()=> '没有定位';
  const state={active:false,continuousFollow:true,followRequested:true,followSource:source,
    positionWaiting:true,status:'searching_target',reason:'searching_target'};
  const transport=u.box.ensureTransport();
  u.box.ensureTransport=()=>transport;
  transport.startUwbFollow=async options=>{assert.deepEqual(options.expected_observation,expected);
    assert.equal(options.continuous,true);return {searching:true,state};};
  u.box.renderUwbFollow();assert.equal(u.el('#driveFollowSwitch').disabled,false);
  u.click();await new Promise(resolve=>setImmediate(resolve));
  assert.equal(u.el('#driveFollowSwitchLabel').textContent,'停止跟随');
  assert.match(u.el('#driveFollowSwitchStatus').textContent,/停推/);
  if(source==='stereo')assert.doesNotMatch(u.el('#driveFollowSwitchStatus').textContent,/UWB/);
  state.reason='position_lost';u.box.renderUwbFollow();
  assert.match(u.el('#driveFollowSwitchStatus').textContent,/持续搜索/);
  u.box.MantaFollowFusion.selectionBlocker=()=> '等待定位服务';
  u.box.renderUwbFollow();assert.equal(u.el('#driveFollowSwitch').disabled,false);
  u.click();assert.equal(u.calls.filter(c=>c[0]==='stop').length,1);
 });
}
