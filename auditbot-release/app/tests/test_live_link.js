const assert=require('node:assert/strict');
const vm=require('node:vm'),fs=require('node:fs');
const context=vm.createContext({AbortController,setTimeout,clearTimeout,performance});
vm.runInContext(fs.readFileSync('dashboard/live_link.js','utf8')+'\nthis.types={SingleHeartbeat,LatestCamera,mergeStopStatus,StreamWatch};',context);
const {SingleHeartbeat,LatestCamera,mergeStopStatus,StreamWatch}=context.types;
(async()=>{
  let now=0;
  const streams=new StreamWatch(()=>now);
  assert.equal(streams.stale('pose'),true);
  assert.equal(streams.accept('pose',1),true);
  assert.equal(streams.accept('camera',5),true);
  now=699;
  assert.equal(streams.stale('camera'),false);
  assert.equal(streams.accept('camera',5),false);
  assert.equal(streams.accept('camera',4),false);
  assert.equal(streams.accept('camera',null),false);
  assert.equal(streams.accept('pose',2),true);
  now=700;
  assert.equal(streams.stale('pose'),false);
  assert.equal(streams.stale('camera'),true);
  streams.clear();
  assert.equal(streams.stale('pose'),true);
  assert.equal(streams.accept('camera',2),true);
  assert.equal(streams.stale('camera'),false);
  const control={operator:true,busy:true,reason:'task_busy',release_ready:false};
  const stop={estop:true,reason:'amcl_covariance',release_ready:true,current_diagnostic:{summary:'AMCL不确定性过大'}};
  const merged=mergeStopStatus(control,stop);
  assert.equal(merged.reason,'task_busy');assert.equal(merged.release_ready,false);
  assert.equal(merged.current_diagnostic.summary,'AMCL不确定性过大');
  assert.equal(mergeStopStatus({...control,busy:false},stop).reason,'amcl_covariance');
  const spectator=mergeStopStatus({operator:false,busy:false},{...stop,operator:true});
  assert.equal(spectator.operator,false);assert.equal(spectator.reason,'no_control');assert.equal(spectator.release_ready,false);
  assert.equal(mergeStopStatus(control,{...stop,busy:false}).busy,true);
  let sends=0, callbacks=[], renders=0, message='', clock=0;
  const socket={connected:true,io:{engine:{transport:{name:'websocket'}}},
    get volatile(){return this;},timeout(ms){assert.equal(ms,300);return this;},
    emit(name,data,callback){assert.equal(name,'operator_heartbeat');sends++;callbacks.push(callback);}};
  const heartbeat=new SingleHeartbeat(socket,()=>renders++,text=>message=text,()=>clock);
  heartbeat.tick();heartbeat.tick();assert.equal(sends,1);
  clock=10;callbacks.shift()(null,{control:{operator:true}});
  assert.match(message,/10ms.*WebSocket/);assert.equal(renders,1);
  heartbeat.tick();callbacks.shift()(new Error('timeout'));assert.match(message,/超时/);
  heartbeat.tick();assert.equal(sends,2); // no lease renewal during downlink loss
  clock+=600;
  heartbeat.tick();const old=callbacks.shift();heartbeat.reset();heartbeat.tick();
  old(null,{control:{operator:true}});assert.equal(renders,1);assert.equal(heartbeat.pending,true);
  callbacks.shift()(null,{control:{operator:false}});assert.equal(renders,2);
  socket.connected=false;heartbeat.tick();assert.equal(sends,4);

  let resolve,requests=0,shown=0,enabled=true;
  const camera=new LatestCamera(()=>{requests++;return new Promise(r=>resolve=r);},
    async(data,stamp)=>{shown++;assert.equal(stamp,123);},()=>enabled);
  const pending=camera.tick();await camera.tick();assert.equal(requests,1);
  resolve({ok:true,status:200,headers:{get:()=> '123'},blob:async()=> 'jpeg'});await pending;
  assert.equal(shown,1);assert.equal(camera.stamp,'123');
  const repeated=camera.tick();resolve({ok:true,status:204});await repeated;
  assert.equal(shown,1); // Duplicate imagery never refreshes the source-age indicator.
  enabled=false;await camera.tick();assert.equal(requests,2);
  const failed=new LatestCamera(async()=>{throw new Error('connection lost');},()=>{throw new Error('no fake frame');},()=>true);
  await failed.tick();assert.equal(failed.pending,false);
  console.log('bounded heartbeat and camera tests passed');
})().catch(error=>{console.error(error);process.exitCode=1;});
