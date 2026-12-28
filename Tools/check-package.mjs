// Validate the distributable without a DOM or network.
import { readFileSync } from 'node:fs';
import { gunzipSync } from 'node:zlib';
import { strict as assert } from 'node:assert';
const html=readFileSync(new URL('../Web/Tenfold.html',import.meta.url),'utf8');
const data=JSON.parse(html.match(/const data=(.+);\n/)[1]);
const wasm=Buffer.from(html.match(/encodedPhysics='([^']+)'/)[1],'base64');
assert.deepEqual(wasm,readFileSync(new URL('../Web/physics.wasm',import.meta.url)));
assert(WebAssembly.validate(wasm));
const mesh=gunzipSync(Buffer.from(html.match(/encodedGeometry='([^']+)'/)[1],'base64'));
for(let k=0;k<3;k++)assert.ok(data.meshes['track'+k]);
assert.equal(data.cars.length,12);
for(let k=0;k<12;k++){
    for(let j=0;j<4;j++) for(let p=0;p<=4;p++) for(let v=0;v<(p===4?2:4);v++)
        assert.ok(data.meshes['s'+k+'-'+j+'-'+p+'-'+v]);
    for(let tear=1;tear<=3;tear++)assert.ok(data.meshes['b'+k+'-'+tear]);
    for(const end of [0,1])assert.ok(data.meshes['panel'+k+'-'+end]);
    for(const bit of [1,2,4,8])assert.ok(data.meshes['fragment'+bit]);
    for(const id of ['b'+k,'o'+k,'w'+k+'-0','w'+k+'-1'])assert.ok(data.meshes[id]);
}
for(const [name,[index,count]] of Object.entries(data.meshes)){
    assert(count>0 && count%3===0 && (index+count)*20<=mesh.length,name);
    for(let v=index*20;v<(index+count)*20;v+=20){
        for(const p of [v,v+4,v+8])assert(Number.isFinite(mesh.readFloatLE(p)),name);
    }
}
console.log('Offline package OK,',Object.keys(data.meshes).length,'meshes,',mesh.length/60,'triangles and embedded WASM verified.');
