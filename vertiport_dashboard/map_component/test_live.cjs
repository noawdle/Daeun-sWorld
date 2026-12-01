const assert=require('node:assert/strict');
const live=require('./live.js');
let input={target:[0,0,0],position:null,path:[],twin:{mode:'REAL',live:{hz:10,stale_ms:1000,transform:{yaw_deg:0,offset_m:[0,0,0]}}}};
function scene(t,x,y,z) {return {frame:'GAZEBO_WORLD_ENU',timestamp:new Date(t).toISOString(),objects_valid:true,
  objects:[{class:'FOD',id:'fod-ai-1',x:x+1,y,z:0,position_valid:true}],safety:{decision:'NO_LAND'},
  drone:{frame:'GAZEBO_WORLD_ENU',timestamp:new Date(t).toISOString(),x,y,z,altitude_m:z,roll:0,pitch:1,yaw:15,
    attitude_convention:'ENU_FLU_RZYX_DEG',armed:true,battery:80,ext:{source:'real',valid:true,connected:true}}};}
for(const [t,x,y,z] of [[10000,0,0,5],[10100,.5,0,4.8],[10200,1,.2,4.5]]) {
  input=live.update(input,scene(t,x,y,z),t+10);
  assert.deepEqual(input.position,[x,y,z]); assert.equal(input.twin.timestamp,new Date(t).toISOString());
  assert.equal(input.twin.objects[0].x,x+1);
}
assert.equal(input.path.length,3);
assert.equal(live.interval(10),100);assert.equal(live.interval(5),200);
assert.equal(live.update(input,scene(10000,0,0,5),12000).position,null);
let sim=scene(10300,2,0,4);sim.drone.ext.source='sim';assert.equal(live.update(input,sim,10300).position,null);
let offline=live.disconnected(input);assert.equal(offline.twin.safety,'HOLD');assert.deepEqual(offline.twin.objects,[]);
assert.deepEqual(live.update(offline,scene(10400,3,0,4),10400).position,[3,0,4]);
assert.deepEqual(live.project([10,3,4],{yaw_deg:90,offset_m:[10,2,1]}).map(v=>Math.round(v)),[1,0,3]);
console.log('PASS live telemetry: motion, timestamp, stale, REAL isolation, reconnect, rate and objects');
