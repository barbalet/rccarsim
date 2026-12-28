import { readFileSync } from 'node:fs';
import { strict as assert } from 'node:assert';
const bytes = readFileSync(new URL('../Web/physics.wasm', import.meta.url));
const { instance } = await WebAssembly.instantiate(bytes);
const c=instance.exports;
c._initialize();
c.init();
function snapshot() {
    const pointer=c.snapshot();
    const count=new Float32Array(c.memory.buffer,pointer,12)[11];
    return new Float32Array(c.memory.buffer,pointer,622+16*count);
}
const parts=new Set();
const record=()=>new Int32Array(c.memory.buffer,c.save(),c.recordLength());
const factory=record().slice();
for(let car=0;car<12;car++){
    c.start(car,0,0);
    assert.equal(snapshot()[12+56],0);
}
assert.equal(c.trade(0,0,0,1,1),1);
assert.equal(c.credits(),156);
assert.equal(c.trade(0,1,0,1,0),1);
assert.equal(c.credits(),156);
c.tune(0,-1,0);
c.start(0,0,0);
assert.equal(snapshot()[12+56],16);
assert.equal(new Float32Array(c.memory.buffer,c.stock(0,2,0),6)[2],1);
const upgraded=record().slice();
record().set(factory);
assert.equal(c.load(),1);
assert.equal(c.credits(),180);
record().set(upgraded);
assert.equal(c.load(),1);
c.start(0,0,0,1);
assert.equal(snapshot()[12+56],16);
assert.equal(c.trade(0,2,0,1,0),0);
c.start(0,0,0);
record().set(factory);
assert.equal(c.load(),1);
let sawDamage=false, sawService=false, sawRepair=false;
for(let course=0;course<3;course++){
    c.start(0,course,3);
    c.step(1799,0,0,0,0);
    assert.equal(snapshot()[0],0);
    for(let tick=0;tick<1800;tick++){
        assert.equal(c.audit(60),0, "Unresolved car overlap in course "+course);
        const frame=snapshot();
        assert(frame.every(Number.isFinite));
        for(let n=0;n<frame[11];n++)parts.add(frame[623+n*16]);
        for(let i=0;i<10;i++){
            const j=12+i*59;
            if(frame.subarray(j+52,j+56).some(x=>x!==0)) sawDamage=true;
            if(frame[j+57]>0) sawService=true;
            if(frame[j+58]>0) sawRepair=true;
        }
        if(frame[0]===2)break;
    }
    const f=snapshot(), ranks=new Set(), times=[];
    assert.equal(f[0],2);
    assert.equal(f[3],10);
    for(let i=0;i<10;i++){
        let j=12+i*59;
        assert.equal(f[j+57],0);
        for(let k=52;k<=56;k++) assert(Number.isInteger(f[j+k])&&f[j+k]>=0&&f[j+k]<16);
        assert.equal(f[j+3],3);
        assert.equal(f[j+11],1);
        ranks.add(f[j+2]);
        times[f[j+2]-1]=f[j+6];
    }
    assert.equal(ranks.size,10);
    assert.deepEqual(times,[...times].sort((a,b)=>a-b));
    assert(f[8]>0);
    console.log(['US','UK','JP'][course],times.map(t=>t.toFixed(2)).join(' '),'contacts',f[8],'rail',f[9]);
}
assert(sawDamage && sawService && sawRepair,'Missing damage or repair in the browser grids');

assert.deepEqual([...parts].sort(),[0,1,2]);
assert.deepEqual(record(),factory,'watching must preserve the garage');
