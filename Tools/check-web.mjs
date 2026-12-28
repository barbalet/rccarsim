import { readFileSync } from 'node:fs';
import { strict as assert } from 'node:assert';
const bytes = readFileSync(new URL('../Web/physics.wasm', import.meta.url));
const { instance } = await WebAssembly.instantiate(bytes);
const c=instance.exports;
c._initialize();
c.init();
function snapshot() {
    const pointer=c.snapshot();
    return new Float32Array(c.memory.buffer,pointer,532);
}
for(let course=0;course<3;course++){
    c.start(0,course,3);
    c.step(1799,0,0,0,0);
    assert.equal(snapshot()[0],0);
    for(let tick=0;tick<1800;tick++){
        assert.equal(c.audit(60),0, "Unresolved car overlap in course "+course);
        const frame=snapshot();
        assert(frame.every(Number.isFinite));
        if(frame[0]===2)break;
    }
    const f=snapshot(), ranks=new Set(), times=[];
    assert.equal(f[0],2);
    assert.equal(f[3],10);
    for(let i=0;i<10;i++){
        let j=12+i*52;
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
