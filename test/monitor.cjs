const fs=require('node:fs'), vm=require('node:vm'), assert=require('node:assert/strict');
const html=fs.readFileSync('simulate/MonitorControl.html','utf8');
const js=html.split('<script>').pop().split('</script>')[0];
assert(!/getWriter|port\.writable/.test(js));
const ids=new Map();
function element(){
 return {value:'1',style:{},classList:{add(){},remove(){},replace(){},contains(){return false}},
 addEventListener(k,f){this['on'+k]=f}, dispatchEvent(){this.onchange({target:this})},
 click(){this.onclick?.()},getContext(){return {}},setAttribute(){}};
}
for (let [,id] of html.matchAll(/\bid="([^"]+)"/g)) ids.set(id,element());
class Chart{
 static defaults={scale:{grid:{}},font:{},elements:{point:{},line:{}}};
 constructor(ctx,c){this.data=c.data;this.options=c.options;for(const axis of Object.values(this.options.scales)){axis.ticks??={};axis.grid??={};axis.title??={}}}
 update(){}
}
let csv;
const context={console,Chart,Blob,URL:{createObjectURL(b){csv=b},revokeObjectURL(){}},
 window:{matchMedia:()=>({matches:false})},navigator:{serial:{}},localStorage:{getItem(){}},
 Event,setTimeout(){},setInterval(){},document:{documentElement:element(),getElementById:id=>ids.get(id),
 querySelectorAll:()=>[],createElement:element,body:{appendChild(){},removeChild(){}}}};
const frames=[];
for(let i=0;i<1000;i++){
 const b=Buffer.alloc(155);b[0]=170;b[1]=85;
 for(let k=0;k<38;k++) b.writeFloatLE(k===0?i/100:k===3?i%4:k+0.25,2+4*k);
 for(let k=2;k<154;k++) b[154]^=b[k];
 if(i===27){const bad=Buffer.from(b);bad[154]^=1;frames.push(bad)}
 frames.push(b);
}
const stream=Buffer.concat([Buffer.from('boot\n'),...frames]);
let pos=0;
context.mockPort={close:async()=>{},readable:{getReader:()=>({releaseLock(){},async read(){
 if(pos>=stream.length)return {done:true};
 const start=pos;pos+=1+(pos*13+3)%431;
 return {done:false,value:stream.subarray(start,pos)};
}})}};
(async()=>{
 const result=await vm.runInNewContext(js+`
 (async()=>{port=mockPort;isConnected=keepReading=needsSync=isRecording=true;
 await readLoop();document.getElementById("btnExportCSV").click();
 return [rxCount,crcErrCount,rxKeys];})()`,context);
 const [n,err,keys]=result;
 assert.equal(n,1000);assert.equal(err,1);assert.equal(keys.length,38);
 const [header,...rows]=(await csv.text()).trim().split('\n');
 assert.equal(rows.length,n);
 const cols=header.split(',');
 assert.equal(cols.length,39);
 for(const [i,row] of rows.entries()){
 const vals=row.split(',');
 keys.forEach((k,j)=>assert.equal(+vals[cols.indexOf(k)],j===0?Math.fround(i/100):j===3?i%4:j+.25,k));
 }
 console.log('PASS: 1000 rows x 38 fields + real_time, 4 modes, fragmented stream, 1 corrupt frame rejected');
})().catch(e=>{console.error(e);process.exitCode=1});

