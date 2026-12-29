const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict');
const run=require('node:child_process').execFileSync;
module.exports=function(exe,raw,source,ctx){
 const dir=fs.mkdtempSync(require('node:path').join(require('node:os').tmpdir(),'field-'));
 function encode(rows,label){
  fs.writeFileSync(dir+'/in',Buffer.concat(rows));
  run(exe,[dir+'/in',dir+'/out']);
  const buf=fs.readFileSync(dir+'/out'),packets=[],types={};
  for(let pos=0;pos<buf.length;){
   const end=pos+6+buf.readUInt16LE(pos+2),type=buf[pos+1];
   packets.push(buf.subarray(pos,end));pos=end;
   types[type]=(types[type]||0)+1;
  }
  assert.equal(packets.length,rows.length);
  // Ideal 8N1 UART, 100 Hz samples with 20 Hz lift status. No USB stalls.
  const baud=460800,avg=buf.length/rows.length,bytesPerTick=baud/10/100;
  let queued=0,peak=0;
  packets.forEach((packet,i)=>{
   queued=Math.max(0,queued-bytesPerTick)+packet.length+(i%5===0?14:0)+(i%100===0?32:0);
   peak=Math.max(peak,queued);
  });
  assert(peak<4096,'TX queue overflow at 460800 baud');
  console.log(label,types,avg.toFixed(2),'B/sample',((avg+3.12)*100/bytesPerTick).toFixed(2)+'%',Math.ceil(peak),'B peak TX');
  return packets;
 }
 try{
  const rows=Array.from({length:1200},(_,i)=>Buffer.from(raw.subarray(i*702+12,i*702+700)));
  const demo=encode(rows,'Demo');
  rows.forEach((r,i)=>{
   r.writeUInt32LE(i,160);
   for(let k=0;k<172;k++){
    if(k===40)continue;
    const moving=k<22&&![3,9,13,14].includes(k)||k>=68&&k<86||k>=89&&k<108;
    const value=moving?i*103+k:k>=108?Math.floor((i+172-k)/64):k===14&&i>=325?2:k===50&&i===412?1:0;
    r.writeUInt32LE(value,4*k);
   }
   r.writeUInt32LE(i%2?0x80000000:0x7fc01234,0);
  });
  const packets=encode(rows,'Synthetic');
  assert.equal(packets[325][1],100);assert.equal(packets[412][1],103);
  function verify(start,skip,corrupt,expected){
   const seen=[];
   const push=vm.runInNewContext(source+';accept=(r,f)=>save(f);feed',{...ctx,save:f=>{
    const b=Buffer.from(f),id=b.readUInt32LE(164);
    assert(b.subarray(4,692).equals(rows[id]));seen.push(id);
   }});
   for(let i=start;i<1200;i++){
    if(skip.includes(i))continue;
    const b=Buffer.from(packets[i]);
    if(corrupt.includes(i))b[30]^=4;
    for(let n=0;n<b.length;n+=37)push(b.subarray(n,n+37));
   }
   assert.deepEqual(seen,rows.map((_,i)=>i).filter(expected));
  }
  verify(0,[],[],()=>true);
  verify(0,[100,325,412],[25],i=>![25,100,325,412].includes(i));
  verify(13,[122,123,325,326],[],i=>i>=100&&(i<122||i>=130)&&(i<325||i>=400));
  console.log('PASS: exact payload, fragmented input, single loss, CRC, burst loss, cold start, config and events');
  return demo;
 }finally{fs.rmSync(dir,{recursive:true,force:true})}
};
