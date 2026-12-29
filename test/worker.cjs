// node test/worker.cjs [passive COM capture.bin] [optional output.frames]
const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict');
const {Worker}=require('node:worker_threads');
const html=fs.readFileSync(__dirname+'/../simulate/ExperimentCSV.html','utf8');
const block=html.slice(html.indexOf('function makeDecoder()'),html.indexOf('function startDecoder()'));
const source=vm.runInNewContext(block+';decoderSource()');
const worker=new Worker(`
 const {parentPort}=require('node:worker_threads');
 global.self={postMessage:m=>parentPort.postMessage(m)};
 ${source}
 parentPort.on('message',data=>self.onmessage({data}));
`,{eval:true});
const demo=fs.readFileSync(__dirname+'/../Examples/DEMO_SYNTHETIC/ESP.frames');
const original=Array.from({length:1200},(_,i)=>demo.subarray(702*i+8,702*(i+1)));
const raw=process.argv[2]?fs.readFileSync(process.argv[2]):Buffer.concat(original);
let first,last,firstUs,lastUs,crc=0,skip=0,adc=0,late=0,status=0,diag=[],period=[],execution=[];
const frames=[];
worker.on('message',({items,epoch})=>{
 for(const item of items){
  if(item==='crc'){crc++;continue}
  if(item==='skip'){skip++;continue}
  const b=Buffer.from(item);
  if(b.length===14){status++;continue}
  if(b.length===32){diag.push(Array.from({length:7},(_,i)=>b.readUInt32LE(2+4*i)));continue}
  const id=b.readUInt32LE(164),us=Number(b.readBigUInt64LE(156));
  if(!frames.length){first=id;firstUs=us}
  else {assert.equal(id,last+1);period.push(us-lastUs)}
  execution.push(b.readUInt32LE(172));
  adc+=Number(b.readUInt32LE(200)!==0);late+=b.readUInt32LE(176);
  last=id;lastUs=us;
  if(!process.argv[2])assert(b.equals(original[frames.length]));
  const stamp=Buffer.alloc(8);stamp.writeBigUInt64LE(BigInt(1700000000000+Math.floor((us-firstUs)/1000)));
  frames.push(Buffer.concat([stamp,b]));
 }
 if(epoch!==-1)return;
 worker.terminate();
 const stats=a=>{a.sort((x,y)=>x-y);return [a[0],a[Math.floor(.5*a.length)],a[Math.floor(.99*a.length)],a.at(-1)]};
 console.log({samples:frames.length,first,last,hz:(frames.length-1)*1e6/(lastUs-firstUs),crc,skip,adc,late,status,diagCount:diag.length,lastDiag:diag.at(-1),dt:stats(period),execution:stats(execution)});
 assert.equal(crc,0);assert(frames.length>1);
 if(!process.argv[2])assert.equal(frames.length,1200);
 if(process.argv[3])fs.writeFileSync(process.argv[3],Buffer.concat(frames),{flag:'wx'});
});
for(let i=0;i<raw.length;i+=163){
 const bytes=new Uint8Array(raw.subarray(i,i+163));
 worker.postMessage({bytes,epoch:1},[bytes.buffer]);
}
worker.postMessage({bytes:new Uint8Array(),epoch:-1});
