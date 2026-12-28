import {readFileSync,writeFileSync} from 'node:fs';
import {gzipSync} from 'node:zlib';
const file = path=>readFileSync(new URL(path,import.meta.url));
const html=file('index.template.html').toString()
    .replace('__METADATA__',()=>file('../.build/web/meta.json'))
    .replace('__WASM__',file('physics.wasm').toString('base64'))
    .replace('__MESH__',gzipSync(file('../.build/web/mesh.bin'),{level:9}).toString('base64'))
    .replace('__APP__',()=>file('app.js'));
writeFileSync(new URL('Tenfold.html', import.meta.url),html);
