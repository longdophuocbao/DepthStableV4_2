const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict');
const html=fs.readFileSync(__dirname+'/../simulate/ExperimentCSV.html','utf8'),source=html.split('<script>')[1].split('</script>')[0];
const noop=()=>{},canvas=new Proxy({},{get:()=>noop});
function el(){return {style:{setProperty:noop},classList:{toggle:noop},clientWidth:480,clientHeight:190,append:noop,getContext:()=>canvas,querySelector:el,value:'10 s'}}
const ids=new Map([...html.matchAll(/id="(.*?)"/g)].map(m=>[m[1],el()]));
ids.get('zoom').value='19';
const dir=__dirname+'/../Examples/DEMO_SYNTHETIC';
const files=fs.readdirSync(dir).filter(f=>f.endsWith('.csv')).map(f=>Object.assign(new Blob([fs.readFileSync(dir+'/'+f)]),{name:f}));
const captured=[],starts=[];
async function fakeFetch(path,opts){
 if(path.startsWith('/store?')){
  if(path.endsWith('start')){starts.push(JSON.parse(opts.body));captured.length=0}
  if(path.endsWith('batch'))captured.push(Buffer.from(opts.body));
  return {ok:true,json:async()=>({token:'test',trial:'test',rows:captured.reduce((n,b)=>n+b.length/702,0)})}
 }
 return {ok:false,status:400};
}
const ctx={starts,setTimeout,clearTimeout,captured,fetch:fakeFetch,AbortSignal,files,TextDecoderStream,wire:fs.readFileSync(dir+'/ESP.frames'),location:{hostname:''},assert,document:{createElement:el,getElementById:k=>ids.get(k)},devicePixelRatio:1,window:{addEventListener:noop},setInterval:noop,navigator:{serial:{}},Blob,performance,console,confirm:()=>true};
ctx.grouped=null;
if(process.argv[2]){
 const encode=require('./wire.cjs');
 ctx.grouped=encode(process.argv[2],ctx.wire,source,ctx);
}
const test=`(async()=>{
assert(rtkWarning({fix:4,rtcm_age_s:4}).includes('RTCM'));
assert(!rtkWarning({fix:4,rtcm_age_s:1}));
assert(gnssStats({gnss_hacc_mm:12.3,gnss_vacc_mm:18.2}).includes('12.3'));
let now=1712345678000;
const realDate=Date;
globalThis.Date=class extends realDate{constructor(t=now){super(t)}static now(){return now}};
function frame(i){
 if(grouped)return new Uint8Array(grouped[i]);
 return new Uint8Array(wire.subarray((i%1200)*702+8,(i%1200+1)*702));
}
function gga(id,t,q){
 updateGps({ntrip:{on:true,state:'mock',bytes:100},port:'test',seq:id,invalid:0,rows:[{gnss_id:id,gnss_rx_ms:t,fix:q,lat_deg:q?22.55:null,lon_deg:q?120.23:null}]});
}
reader={};feed(frame(0));controls();
const info=new Uint8Array(32),view=new DataView(info.buffer);
info.set([173,84]);view.setUint32(18,5,true);
view.setUint16(30,0x7f91,true);
feed(info.slice(0,15));feed(info.slice(15));assert.equal(timing.queuePeak,5);
assert($('home').disabled);
const commands=[];
port={writable:{getWriter:()=>({write:async b=>commands.push(b),releaseLock:()=>{}})}};
function ack(state,key,flags=0,mm=100){
 const b=commandBytes(state,key,mm);
 b[1]=83;b[3]=flags;new DataView(b.buffer).setUint16(12,crcLift(b),true);
 feed(b.slice(0,6));feed(b.slice(6));controls();
}
ack(0,13,4);assert($('home').disabled);
ack(5,13);await $('resetStop').onclick();assert.equal(commands[0][2],1);
ack(1,14);$('depthMm').value='151';$('applyDepth').onclick();assert(!pendingOp);
$('depthMm').value='100';await $('applyDepth').onclick();
await $('home').onclick();assert.equal(commands.length,2);
assert.equal(commands[1][2],2);assert.equal(commands[1][8],100);
ack(2,15);assert.equal(activeKey,15);
await $('home').onclick();assert.equal(commands[2][2],3);
ack(3,16);assert.equal(activeKey,16);
ack(4,17,1);assert.equal(activeKey,null);assert($('home').disabled);await $('home').onclick();assert.equal(commands.length,3);
$('haltLift').onclick();await Promise.resolve();assert.equal(commands[3][2],4);
ack(5,18);assert($('home').disabled);assert(!moving());
const broken=commandBytes(1,20,0);broken[1]=83;feed(broken);assert.equal(lift.state,5);
ack(1,19);$('angleDeg').value='12.5';await $('angleApply').onclick();
assert.equal(commands.at(-1)[2],7);assert.equal(commands.at(-1)[8],125);
ack(6,20,0,125);assert.equal(activeKey,20);assert($('soilApply').disabled);assert($('pwmDown').disabled&&$('pwmUp').disabled);
$('haltLift').onclick();await Promise.resolve();ack(5,21);
await $('resetStop').onclick();ack(1,22);
$('soilMm').value='50.1';$('soilMm').oninput();$('soilApply').onclick();assert(!pendingOp);
$('soilMm').value='34.2';$('soilMm').oninput();
assert($('applyDepth').disabled);assert(!$('soilApply').disabled);
await $('applyDepth').onclick();assert(!pendingOp);
await $('soilApply').onclick();
assert.equal(commands.at(-1)[2],9);assert.equal(new DataView(commands.at(-1).buffer).getInt16(8,true),342);
ack(8,23);assert($('home').disabled);ack(1,24);
assert($('applyDepth').disabled);
const priorSoil=previous[43];previous[43]=Math.fround(34.2);liftUI();
assert(!$('applyDepth').disabled);assert($('soilApply').disabled);
assert($('soilNow').textContent.includes('34.2'));
previous[43]=priorSoil;liftUI();
assert(!$('pwmValue'));
const down=$('pwmDown'),up=$('pwmUp');
down.setPointerCapture=up.setPointerCapture=()=>{};
const pointer={button:0,isPrimary:true,pointerId:7,preventDefault(){}};
for(const [button,other,value,limit,release] of [[up,down,100,1,'onpointerup'],[down,up,-100,2,'onpointerup'],[up,down,100,1,'onpointercancel'],[up,down,100,1,'onlostpointercapture']]){
 const before=commands.length;
 ack(1,24,limit);assert(button.disabled&&!other.disabled);
 await button.onpointerdown(pointer);assert.equal(commands.length,before);
 ack(1,24);await button.onpointerdown(pointer);
 assert.equal(commands.at(-1)[2],8);
 assert.equal(new DataView(commands.at(-1).buffer).getInt16(8,true),value);
 ack(7,25,0,value);assert.equal(activeKey,25);assert(other.disabled&&!button.disabled);
 await other.onpointerdown({...pointer,pointerId:8});
 other.onpointerup({pointerId:8});assert.equal(commands.length,before+1);
 button[release](pointer);await Promise.resolve();const normal=release==='onpointerup';
 assert.equal(commands.at(-1)[2],normal?10:4);
 assert.equal(activeKey,null);ack(normal?1:5,26);
 assert.equal(up.disabled,!normal);assert.equal(down.disabled,!normal);
}
for(const emergency of [false,true]){
 ack(1,30);
 const pressing=up.onpointerdown(pointer);
 up.onpointerup(pointer);up.onlostpointercapture(pointer);
 if(emergency)$('haltLift').onclick();
 await pressing;await Promise.resolve();
 const cmd=commands.at(-1);
 assert.equal(cmd[2],emergency?4:10);
 if(!emergency){
  assert.equal(new DataView(cmd.buffer).getUint32(4,true),31);
  ack(1,30);assert(pendingOp);
  ack(7,31,0,100);assert.equal(activeKey,null);assert(pendingOp);
  ack(1,32);assert(!pendingOp&&!up.disabled&&!down.disabled);
 }else ack(5,32);
}
console.log("PASS: USB only, Auto, Home, manual, soil setting, signed PWM hold/release, stop, bad CRC");
let badFrame=frame(1);badFrame[32]^=3;feed(badFrame);assert.equal(errors,1);
$('dual').checked=false;await $('record').onclick();assert(recording);
const cleared=[];
for(let i=1;i<1200;i++){
 if(i===204||i===603){
  if(i===603)$('freeze').onclick();
  cleared.push(...historyRows);
  const prior=previous,cmdCount=commands.length;
  $('clearPlots').onclick();
  assert.equal(historyRows.length,0);assert.equal(frozen,i===603);
  assert.equal(previous,prior);assert.equal(count,i-1);assert(recording);
  assert.equal(commands.length,cmdCount);
  if(frozen)$('freeze').onclick();
 }
 const packet=frame(i);
 feed(packet.slice(0,12));feed(packet.slice(12));
 if(i%5===0)ack(1,i+20);if(i%100===0)await jobs;
}
// Simulate the asynchronous decoder FIFO marker on stop.
decoderWorker={postMessage:msg=>{assert.equal(msg.epoch,-1);Promise.resolve().then(()=>closingFrames.finish(false))}};
await $('record').onclick();decoderWorker=null;await jobs;assert(!failure);assert.equal(count,1199);assert.equal(captured.length,120);
let sample=1;
for(const batch of captured)for(let off=0;off<batch.length;off+=702){
 assert(batch.subarray(off+8,off+702).equals(wire.subarray(sample*702+8,(sample+1)*702)));
 sample++;
}
assert.equal(sample,1200);
assert.equal(captured[0][8],170);assert.equal(captured[0][9],100);
assert.equal(historyRows.length,597);
assert.equal(closingFrames,null);assert(!recording);
assert.equal(starts[0].field.requested_depth_mm,100);assert(starts[0].autoEvents);
assert(!$('record').disabled);
const beforeRecord=commands.length;
$('depthMm').value='90';await $('record').onclick();
assert(recording);assert.equal(count,0);assert.equal(starts[1].trial,'AC18_YC90mm');
assert.equal(commands.length,beforeRecord);
await $('record').onclick();await jobs;assert(!failure);
const live=cleared.concat(historyRows);
port=reader=null;resetLift();replay=await loadTrial(files);diskControls();
assert.equal(replay.rows.length,1200);assert.equal(replay.track.length,120);
assert.equal(replay.events.length,1);assert.equal(replay.skipped,0);
for(let i=0;i<1200;i++)for(let j=1;j<50;j++)assert.equal(live[i][j],replay.rows[i][j],replayKeys[j]);
seek(6.25);assert($('clearPlots').disabled);$('clearPlots').onclick();assert.equal(historyRows.at(-1)[44],625);assert.equal(trail.length,63);
seek(1);assert.equal(trail.length,11);
assert($('connect').disabled);assert($('home').disabled);assert(!await sendLift(1));
failed(Error('disk full'));
assert(!$('recordAlarm').hidden&&$('recordAlarm').textContent.includes('DỪNG GHI'));
console.log("PASS: live CRC, telemetry + lift multiplex, 1200 x 49 values, 120 track points, seek, marker, command lockout");
})()`;
const diskTest="const hosted=true, fields=";
const liveSource=source.replace("const hosted=location.hostname==='127.0.0.1', fields=",diskTest).replace('if(hosted){ports();poll();setInterval(poll,200)}','');
vm.runInNewContext(liveSource+test,ctx).catch(e=>{console.error(e);process.exitCode=1});
