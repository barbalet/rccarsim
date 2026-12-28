'use strict';
const $=q=>document.querySelector(q),canvas=$('#view');
const X=[1,0,0],Y=[0,1,0],Z=[0,0,1],O=[0,0,0];
const add=(a,b)=>[a[0]+b[0],a[1]+b[1],a[2]+b[2]],mul=(a,t)=>[a[0]*t,a[1]*t,a[2]*t],sub=(a,b)=>add(a,mul(b,-1));
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],unit=a=>mul(a,1/Math.max(1e-7,Math.sqrt(dot(a,a))));
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const {sin,cos,min,max,abs}=Math;
const matrix=(p=O,x=X,y=Y,z=Z)=>[...x,0,...y,0,...z,0,...p,1];
function product(a,b){
 const out=new Float32Array(16);
 for(let i=0;i<4;i++)for(let j=0;j<4;j++)for(let k=0;k<4;k++)out[4*i+j]+=a[4*k+j]*b[4*i+k];
 return out;
}
function viewProjection(eye,target,up,fov,aspect,dx,dy){
 const z=unit(sub(eye,target)),x=unit(cross(up,z)),y=cross(z,x),f=1/Math.tan(fov/2);
 const m=[x[0],y[0],z[0],0,x[1],y[1],z[1],0,x[2],y[2],z[2],0,-dot(eye,x),-dot(eye,y),-dot(eye,z),1];
 return product([f/aspect,0,0,0,0,f,0,0,-dx,-dy,-1.0003,-1,0,0,-.036,0],m);
}
const rgb=c=>[(c>>16&255)/255,(c>>8&255)/255,(c&255)/255],css=c=>'#'+c.toString(16).padStart(6,'0');
let gl,program,vpLoc,modelLoc,paintLoc,eyeLoc;
function initGL(bytes){
 gl=canvas.getContext('webgl2',{alpha:false,antialias:true});
 if(!gl)throw Error('Please enable WebGL 2 to view the races.');
 program=gl.createProgram();
 function shader(type,src){
    const s=gl.createShader(type);gl.shaderSource(s,'#version 300 es\n'+src);gl.compileShader(s);
    if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(s));
    gl.attachShader(program,s);
 }
 shader(gl.VERTEX_SHADER,`precision highp float;
 layout(location=0) in vec3 pos;
 layout(location=1) in vec4 normal;
 layout(location=2) in vec4 tint;
 uniform mat4 vp,model;
 uniform vec3 paint;
 out vec3 p,n,c;
 flat out int m;
 void main(){
   vec4 a=model*vec4(pos,1.0);gl_Position=vp*a;p=a.xyz;n=normalize(mat3(model)*normal.xyz);
   c=tint.w>0.5?paint:tint.rgb/255.;m=int(normal.w);
 }`);
 shader(gl.FRAGMENT_SHADER,`precision highp float;
 in vec3 p,n,c;
 uniform vec3 eye;
 flat in int m;
 out vec4 frag;
 void main(){
    float noise=fract(sin(dot(gl_FragCoord.xy,vec2(8.163,6.414)))*4375.31)-.5;
    if(m==5){
        vec2 d=abs(fract(p.xz*20.-.5)-.5)/max(fwidth(p.xz*20.),vec2(.0001));
        vec3 floorColor=mix(vec3(.19,.22,.26),vec3(.052,.066,.085),smoothstep(.05,.62,length(p.xz)));
        floorColor+=(1.-min(1.,min(d.x,d.y)))*.035+noise*.01;
        frag=vec4(floorColor*(1.-.77*exp(-dot(p.xz,p.xz)*37.)),1.);
    }else if(m==6){frag=vec4(.012,.017,.02,.64);}
    else if(m==7){frag=vec4(c,1.);}
    else{
        vec3 v=normalize(eye-p),N=normalize(n),l=normalize(vec3(.32,.85,.43));
        if(dot(N,v)<0.)N=-N;
        float rim=max(0.,dot(N,normalize(vec3(-.6,.44,-.82))));
        vec3 col=c*(.52+.36*max(0.,dot(l,N))+.21*rim+.13*N.y);
        if(m<5){
            float shine=pow(max(0.,dot(N,normalize(l+v))),65.);
            float edge=pow(max(0.,1.-dot(N,v)),4.);
            vec3 r=reflect(-v,N);
            float strip=smoothstep(.935,.98,r.y+.1*r.x);
            col+=vec3(.86,.93,1.)*(m==1?.75:m==2?.48:m==3?.12:.24)*(strip*.44+edge*.47+.56*shine+.14*rim*rim);
            if(m==1)col+=vec3(.06,.12,.21)*max(r.y,0.);
        }else col+=noise*.048;
        frag=vec4(col,1.);
    }
 }`);
 gl.linkProgram(program);if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(program));
 gl.useProgram(program);
 const loc=k=>gl.getUniformLocation(program,k);
 vpLoc=loc('vp');modelLoc=loc('model');paintLoc=loc('paint');eyeLoc=loc('eye');
 gl.bindBuffer(gl.ARRAY_BUFFER,gl.createBuffer());gl.bufferData(gl.ARRAY_BUFFER,bytes,gl.STATIC_DRAW);
 for(const [i,n,type,offset] of [[0,3,gl.FLOAT,0],[1,4,gl.BYTE,12],[2,4,gl.UNSIGNED_BYTE,16]]){
   gl.enableVertexAttribArray(i);gl.vertexAttribPointer(i,n,type,false,20,offset);
 }
 gl.enable(gl.DEPTH_TEST);gl.depthFunc(gl.LEQUAL);gl.enable(gl.BLEND);gl.blendFunc(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA);
}
function draw(mesh,m){
 const [start,n]=data.meshes[mesh];gl.uniformMatrix4fv(modelLoc,false,m);gl.drawArrays(gl.TRIANGLES,start,n);
}
let c,car=0,course=1,mode=3,camera=4,focus=4,garage=true,openBody=false,setup=-1;
let debris=[],debrisIndex=-1;
let impact=null,corner=-1,failures=[],failureIndex=-1;
function damageLabel(a){
 const labels=[],id=(a.byteOffset/4-12)/59;
 if(frame[603+2*id])labels.push('Torn shell');
 for(let j=0;j<4;j++)if(frame[602+2*id]&(1<<j))labels.push(['FL','FR','RL','RR'][j]+' wheel lost');
 for(let j=0;j<4;j++)for(let k=0;k<4;k++)if(a[52+j]&(1<<k))
    labels.push(['FL','FR','RL','RR'][j]+' '+['arm','toe link','shock eye','pivot'][k]+(a[56]&(1<<(j*4+k))?' bent':' split'));
 return labels.join(' · ');
}
let theta=1.0,pitch=.24,zoom=1,frame,recording=[],incidents=[],clock=0,speed=1,paused=false,assist=true,residual=0;
const keys=new Set(),modes=['Practice','Sprint','Club meet','Watch race'],cameras=['Chase','Rostrum','Overhead','Trackside','Field'];
const read=(p,n)=>new Float32Array(c.memory.buffer,p,n).slice(),snapshot=()=>{
 const pointer=c.snapshot();
 return read(pointer,622+16*new Float32Array(c.memory.buffer,pointer,12)[11]);
};
const field=i=>frame.subarray(12+i*59,71+i*59);
const spec=i=>read(c.spec(i),12);
function render(){
 const ratio=min(1.6,devicePixelRatio);
 const w=Math.round(innerWidth*ratio),h=Math.round(innerHeight*ratio);
 if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h;gl.viewport(0,0,w,h)}
 gl.clearColor(...(garage?[.055,.065,.085]:[.56,.71,.84]),1);
 gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
 let eye,target,up=Y,fov=.72,dx=0,dy=.02;
 const selected=spec(car);
 if(garage){
    target=[(.5-selected[3])*selected[2],selected[7]*.42,0];
    eye=add(target,mul([cos(theta)*cos(pitch),sin(pitch),sin(theta)*cos(pitch)],selected[8]*(setup<0?2.1:2.75)*max(1,1.66*h/w)*zoom*(1+max(0,pitch-.35)*.4)));
    fov=.65;dx=setup<0?.195:-.07;dy=.02;
 }else{
    const a=field(focus),p=a.slice(18,21),road=read(c.road(a[10]),13),f=road.slice(3,6),n=road.slice(6,9),r=road.slice(9,12);
    target=p;
    if(corner>=0){
        const s=spec(a[0]),j=corner,side=j%2?1:-1,front=j<2?1:-1,ax=a.slice(21,24);
        up=a.slice(24,27);
        target=add(p,add(mul(ax,s[2]*((j<2?1:0)-s[3])),add(mul(a.slice(27,30),side*s[4]*.28),mul(up,(j<2?s[6]:s[5])-s[1]+a[33+5*j]*.46+.004))));
        eye=add(target,mul(add(mul(ax,front),mul(up,.62)),s[4]*1.64));
        fov=.60;dy=0;
    }else if(impact){
        const a=field(impact[2]),b=field(impact[3]),d=read(c.road((a[10]+b[10])/2),13);
        const dpos=add(a.slice(18,21),b.slice(18,21));
        target=mul(dpos,.5);
        const z=d.slice(3,6),normal=d.slice(6,9),ax=d.slice(9,12);
        const distance=min(3.7,.76+Math.hypot(...sub(a.slice(18,21),b.slice(18,21)))*1.17);
        eye=add(target,mul(add(mul(normal,.84),add(mul(ax,.43),mul(z,.34))),distance));
        up=normal;fov=.72;
    }else if(camera===0){eye=add(sub(p,mul(f,1.27)),mul(n,.68));target=add(p,mul(f,.53));up=n;fov=.87;dy=.11}
    else if(camera===1){eye=[0,course===0?6:4,course===0?11:9];fov=max(.22,min(1,6/Math.hypot(...sub(eye,p))))}
    else if(camera===2){eye=[0,(course===0?1.41:1.05)*max(31,49*h/w),0];target=O;up=mul(Z,-1);fov=.8;dx=.15}
    else if(camera===3){eye=add(p,add(mul(r,.92),add(mul(n,.32),mul(f,.41))));up=n;fov=.62}
    else if(camera===4){const axis=unit([f[0],0,f[2]]),bank=min(1,road[12]*1.4);target=road.slice(0,3);eye=add(target,add(mul(cross(axis,Y),3.15+.31*bank),add(mul(Y,1.94-.85*bank),mul(axis,1.96))));fov=.77}
 }
 gl.uniform3fv(eyeLoc,eye);gl.uniformMatrix4fv(vpLoc,false,viewProjection(eye,target,up,fov,w/h,dx,dy));
 if(corner<0)draw(garage?'floor':'track'+course,matrix());
 for(let i=0;i<frame[3];i++){
    const a=field(i);if(a[11]||a[57]>0)continue;
    if(corner>=0&&i!==focus)continue;
    const id=a[0],s=spec(id),p=garage?[0,s[1],0]:a.slice(18,21),b=garage?matrix(p):matrix(p,a.slice(21,24),a.slice(24,27),a.slice(27,30));
    gl.uniform3fv(paintLoc,rgb(a[1]));
    if(!garage&&corner<0){
       const road=read(c.road(a[10]),13),u=road.slice(6,9),r=unit(cross(a.slice(21,24),u));
       const q=add(road.slice(0,3),add(mul(road.slice(9,12),a[51]),mul(u,.005)));
       draw('shadow',matrix(q,mul(cross(u,r),s[8]*.52),u,mul(r,s[9]*.52)));
    }
    const lost=frame[602+2*i],torn=frame[603+2*i];
    if(corner<0)draw(openBody?'o'+id:'b'+id+(torn?'-'+torn:''),b);
    for(let j=0;j<4;j++){
       if(corner>=0&&j!==corner)continue;
       const k=30+j*5,side=j%2?1:-1,r=j<2?s[6]:s[5],t=a[k+3],spin=a[k],steer=a[k+1],camber=garage?side*c.tune(id,16,0)*.01745:a[k+2];
       const p=[s[2]*((j<2?1:0)-s[3]),r-s[1]+t,side*s[4]*.5];
       const dir=[cos(steer),0,sin(steer)],right=cross(dir,Y),u=add(mul(Y,cos(camber)),mul(right,sin(camber)));
       const wheel=matrix(p,sub(mul(dir,cos(spin)),mul(u,sin(spin))),add(mul(dir,sin(spin)),mul(u,cos(spin))),cross(dir,u));
       if(!(lost&(1<<j)))draw('w'+id+'-'+(j<2?0:1),product(b,wheel));
       const links=product(b,matrix([0,-t*.112/.388,0],X,Y,[0,t*side/(s[4]*.388),1]));
       const failed=a[52+j],metal=(a[56]>>(4*j))&15;
       for(let k=0;k<=4;k++){
          const variant=k===4?Number(!!(failed&~metal&9)):((metal>>k&1)*2+(failed>>k&1));
          draw('s'+id+'-'+j+'-'+k+'-'+variant,links);
       }
    }
 }
 if(corner<0)for(let n=0;n<frame[11];n++){
    const p=frame.subarray(622+n*16,638+n*16),a=field(p[0]),id=a[0];
    const key=p[1]===0?'w'+id+'-'+(p[2]<2?0:1):p[1]===1?'fragment'+p[3]:'panel'+id+'-'+p[2];
    gl.uniform3fv(paintLoc,rgb(a[1]));
    draw(key,matrix(p.subarray(4,7),p.subarray(7,10),p.subarray(10,13),p.subarray(13,16)));
 }
}
function button(text,fn,on=false){
 const b=document.createElement('button');b.textContent=text;b.onclick=fn;b.classList.toggle('active',on);return b;
}
function section(){return document.createElement('section')}
const header=$('#controls'),foot=$('footer'),rows=$('#rows');
function launch(home=true){
 if(!home&&mode!==3&&c.needed(car)){
    home=true;setup=3;openBody=true;selectRepair();
 }
 garage=home;impact=null;corner=-1;failures=[];failureIndex=-1;focus=garage||mode!==3?0:4;camera=garage||mode===3?4:0;
 paused=false;speed=1;clock=0;residual=0;
 recording=[];incidents=[];debris=[];debrisIndex=-1;keys.clear();
 c.start(car,course,garage?0:mode,+!garage);frame=snapshot();
 if(garage){
    const pending=c.needed(car);
    frame[602]=(pending>>16)&15;frame[603]=c.torn(car);
    for(let j=0;j<4;j++)field(0)[52+j]=(pending>>(4*j))&15;
 }
 if(!garage&&mode===3){
    recording.push(frame);
    for(let i=0;i<108000;i++){
        c.step(1,0,0,0,0);
        const f=snapshot(),prev=recording[i];
        for(let id=0;id<f[3];id++)for(let j=0;j<4;j++){
           const k=12+59*id+52+j;
           if(f[k]&&f[k]!==prev[k])failures.push([i+1,id,j]);
        }
        const event=f[11]&&c.breakEvent();
        if(event)debris.push([i+1,...read(event,3)]);
        recording.push(f);
        if(f[0]===2)break;
    }
    const used=new Set();
    debris=debris.sort((a,b)=>b[2]-a[2]).filter(([,driver,,serial])=>{
        const key=serial*16+driver;
        if(used.has(key))return false;
        used.add(key);return true;
    });
    for(let i=0;i<c.incidentCount();i++)incidents.push(read(c.incident(i),11));
 }
 rebuild();
}
function go(){
 $('#message').textContent=mode===3?'Simulating ten cars …':'Preparing the grid …';$('#message').hidden=false;
 setup=-1;openBody=false;
 requestAnimationFrame(()=>requestAnimationFrame(()=>{launch(false);$('#message').hidden=true;last=performance.now()}))
}
function tune(i,d){
 const val=c.tune(car,i,d);
 if(i<0)return val;
 return (i===0?data.motors[val]:i===4?data.diffs[val]:i===15?data.tires[val]:Math.round(val*100)/100+' '+data.settings[i][1])
}
let pitCorner=0,buySpare=false,lastSave=-1,tradeNote='';
const saveKey='tenfold.parts.v1',corners=['FL','FR','RL','RR'];
function restoreStock(){
 try{
    const record=JSON.parse(localStorage.getItem(saveKey));
    if(Array.isArray(record)&&record.length===c.recordLength()&&record.every(n=>n===(n|0))){
        new Int32Array(c.memory.buffer,c.save(),record.length).set(record);
        c.load();
    }
 }catch{}
 lastSave=c.revision();
}
function saveStock(){
 if(lastSave===c.revision())return;
 try{
    const data=new Int32Array(c.memory.buffer,c.save(),c.recordLength());
    localStorage.setItem(saveKey,JSON.stringify(Array.from(data)));
 }catch{tradeNote='Session only'}
 lastSave=c.revision();
}
const inPit=()=>!garage&&mode!==3&&(field(0)[57]>0||(field(0)[11]&&frame[5]<frame[6]))&&c.needed(car)!==0;
const brokenCorner=j=>c.needed(car)&((15<<(4*j))|(1<<(16+j)));
function selectRepair(){
 pitCorner=max(0,corners.findIndex((_,j)=>brokenCorner(j)));
 buySpare=false;tradeNote='';
}
function shop(panel){
 const spare=garage&&buySpare;
 const text=document.createElement('p');
 text.innerHTML='<b class="accent">'+c.credits()+' cr</b> &nbsp; '+(tradeNote||(garage?'Earn 25 cr per lap':'Repair to rejoin'));
 panel.append(text);
 const tabs=section();
 corners.forEach((label,j)=>tabs.append(button(label+(brokenCorner(j)?' !':''),()=>{
    pitCorner=j;tradeNote='';updateSetup();
 },pitCorner===j)));
 panel.append(tabs);
 if(garage){
    const action=section();
    for(const value of [false,true])action.append(button(value?'Buy spare':'Fit to car',()=>{
       buySpare=value;tradeNote='';updateSetup()
    },spare===value));
    panel.append(action);
 }
 const grid=document.createElement('div');grid.className='shop';
 grid.innerHTML='<small>PART</small><small>PLASTIC</small><small>ALUMINUM</small>';
 ['Lower arm','Toe link','Shock eye','Arm pivot','Wheel','Body shell'].forEach((title,k)=>{
    const [metal,broken,nylon,alloy,price,upgrade]=read(c.stock(car,pitCorner,k),6);
    const row=document.createElement('label');
    row.innerHTML=title+'<br><small>'+(broken?'BROKEN ':'Stock ')+nylon+(k<4?' / '+alloy:'')+'</small>';
    if(broken)row.className='broken';
    grid.append(row);
    for(let m=0;m<(k<4?2:1);m++){
       const fitted=m===metal&&!broken,held=m?alloy:nylon,cost=m?upgrade:price;
       const b=button(!spare&&held?'Use 1':cost+' cr',()=>{
          const before=c.credits();
          if(c.trade(car,pitCorner,k,m,+spare)){
             const charge=before-c.credits();
             if(c.needed(car)&&!spare&&!brokenCorner(pitCorner))selectRepair();
             tradeNote=charge?(spare?'Stocked':'Fitted')+'  −'+charge+' cr':'Fitted from stock';
             saveStock();
             if(garage){launch();return}
          }else tradeNote='Insufficient credits';
          updateSetup();
       });
       if(!spare&&(fitted||(!garage&&!broken))){
          b.disabled=true;b.textContent=fitted?'Fitted':'—';
       }
       if(k>=4)b.style.gridColumn='span 2';
       grid.append(b);
    }
 });
 const help=document.createElement('small');
 help.textContent='Matching spares fit automatically. Plastic repairs can go on account.';
 panel.append(grid,help);
}
function updateSetup(){
 const panel=$('#setup');panel.hidden=garage?setup<0:!inPit();panel.replaceChildren();
 panel.classList.toggle('pit',!garage);
 const s=spec(car),a=data.cars[car];
 $('#spec').textContent=`${Math.round(s[0]*1000)} g   ·   ${Math.round(s[2]*1000)} mm WB   ·   ${tune(0,0)}   ·   ${tune(15,0)}`;
 if(panel.hidden)return;
 if(!garage){shop(panel);return}
 const tabs=['Power','Springs','Chassis','Parts'];tabs.forEach((label,i)=>panel.append(button(label,()=>{setup=i;if(i===3)selectRepair();updateSetup()},setup===i)));
 if(setup===3){shop(panel);return}
 const help=document.createElement('small');help.textContent=`Overall drive   ${s[10].toFixed(2)} : 1    /    ${s[11]} kV`;
 for(let i=[0,8,15][setup];i<[8,15,22][setup];i++){
    const line=section();line.title=data.settings[i][2];line.onmouseenter=()=>{help.textContent=line.title};
    line.innerHTML='<label>'+data.settings[i][0]+'</label><small>'+tune(i,0)+'</small>';
    if(i!==5||a.drive==='4WD')for(const d of [-1,1])line.append(button(d<0?'−':'+',()=>{tune(i,d);launch()}));
    panel.append(line);
 }
 panel.append(button('Reset build',()=>{tune(-1,0);launch()}),document.createElement('br'),help)
}
function rebuild(){
 const a=data.cars[car],track=data.tracks[course];
 header.replaceChildren();foot.replaceChildren();rows.replaceChildren();$('#banner').textContent='';
 $('#heading').hidden=$('#description').hidden=!garage;$('#map').hidden=$('#telemetry').hidden=garage;
 $('#session').textContent=garage?'1/10   •   WEBASSEMBLY':track.country+'  /  '+track.name.toUpperCase()+'  ·  '+modes[mode];
 $('#listTitle').textContent=garage?'VEHICLES  /  12':'RUNNING ORDER';
 $('#time').textContent='';
 if(garage){
    $('#family').textContent=a.family.toUpperCase()+'    /    '+a.drive;
    $('h1').textContent=a.name;
    $('#description').innerHTML=a.description+'<br><small>DRAG TO ROTATE  /  SCROLL TO ZOOM</small>';
    header.append(button(openBody?'Fit body':'Remove body',()=>{openBody=!openBody;rebuild()}),
      button('Garage',()=>{setup=-1;openBody=false;rebuild()},setup<0),
      button('Workbench',()=>{setup=0;openBody=true;rebuild()},setup>=0));
    data.cars.forEach((item,i)=>{
        const b=button('',()=>{car=i;zoom=1;launch()});b.className='row'+(i===car?' sel':'');
        b.innerHTML=`<span style="background:${css(item.paint)}"></span>${item.name}<small>${item.drive}</small>`;rows.append(b)
    });
    const spot=section();spot.innerHTML=`<b>${track.name}</b><br><small>${track.surface} · ${track.length.toFixed(1)} m</small>`;
    const areas=section(),formats=section();areas.id='track';formats.id='format';
    data.tracks.forEach((item,i)=>areas.append(button(item.country,()=>{course=i;launch()},i===course)));
    modes.forEach((label,i)=>formats.append(button(label,()=>{mode=i;rebuild()},i===mode)));
    const action=button(mode===3?'Watch 10 cars  →':c.needed(car)?'Repair car  →':'Start driving  →',go,true);action.className='go';
    foot.append(spot,areas,formats,action);
 }else{
    const cam=button(corner>=0?'C  Exit close-up':'C  '+cameras[camera],()=>{impact=null;
       if(corner>=0){speed=1;$('#rate').textContent='1×'}
       corner=-1;camera=(camera+1)%5;cam.textContent='C  '+cameras[camera]});cam.id='camera';
    const pause=button('Pause',()=>{paused=!paused;pause.textContent=paused?'Resume':'Pause'});pause.id='pause';
    header.append(cam,pause,button(openBody?'Fit body':'Remove body',()=>{openBody=!openBody;rebuild()}),button('Garage',()=>launch()));
    for(let i=0;i<frame[3];i++){const row=button('',()=>{impact=null;corner=-1;focus=i});row.className='row';rows.append(row)}
    if(mode===3){
        const t=document.createElement('input');t.type='range';t.id='timeline';t.min=0;t.max=recording.length-1;t.step=1;
        t.oninput=()=>{impact=null;seek(+t.value/600)};
        const cuts=incidents.map(a=>{const percent=a[0]*60000/recording.length;return `transparent ${percent}%, ${a[1]===0?'#ff7654':'#57c7ff'} ${percent}% ${percent+0.15}%, transparent ${percent+.15}%`});
        if(cuts.length)t.style.background='linear-gradient(90deg,'+cuts.join(',')+')';
        const rate=button(speed+'×',()=>{speed=speed===.05?.25:speed>=2?.25:speed*2;rate.textContent=speed+'×'});rate.id='rate';
        const jump=wheel=>{
            const valid=incidents.filter(a=>!wheel||a[1]===0&&a[5]<4&&a[6]<4);
            const a=valid.find(a=>a[0]>clock+.55)||valid[0];if(!a)return;
            corner=-1;impact=wheel?a:null;focus=a[2];seek(a[0]-.5);camera=4;cam.textContent='C  Field';
            if(wheel){paused=false;pause.textContent="Pause";speed=.25;rate.textContent='¼×'}
        };
        foot.append(t,button('Replay',()=>{corner=-1;speed=1;rate.textContent='1×';seek(0);paused=false;pause.textContent='Pause'}),rate,button('Next incident',()=>jump(false)),button('Wheel hit  ¼×',()=>jump(true)));
        if(debris.length){
           const jumpPart=button('F  Debris',()=>{
              debrisIndex=(debrisIndex+1)%debris.length;
              const [tick,id]=debris[debrisIndex];
              focus=id;corner=-1;camera=3;impact=null;seek((tick-36)/600);
              speed=.05;rate.textContent='1/20×';cam.textContent='C  Trackside';
              paused=false;pause.textContent='Pause';
           });
           jumpPart.id='debris';foot.append(jumpPart);
        }
        if(failures.length){
           const damage=button('D  Damage',()=>{
              failureIndex=corner>=0?(failureIndex+1)%failures.length:max(0,failures.findIndex(a=>a[0]>clock*600));
              const [tick,id,j]=failures[failureIndex];
              focus=id;corner=j;impact=null;seek((tick-24)/600);speed=.05;rate.textContent='1/20×';
              cam.textContent='C  Exit close-up';paused=false;pause.textContent='Pause';
           });
           damage.id='damage';foot.append(damage);
        }
    }else{
        let help=section();help.innerHTML='<small>W ↑ POWER  ·  S ↓ REVERSE  ·  A D STEER  ·  SPACE BRAKE</small>';
        const assistBtn=button(assist?'Assist on':'Assist off',()=>{assist=!assist;assistBtn.textContent=assist?'Assist on':'Assist off';assistBtn.classList.toggle('active',assist)},assist);
        foot.append(help,button('Marshal',()=>c.recover()),assistBtn,button('Restart',go))
    }
    let result=section();result.id='stats';result.className='mono';foot.append(result);
    const next=button('Next leg',()=>{c.next();frame=snapshot();paused=false;rebuild()});next.id='next';next.hidden=true;foot.append(next)
 }
 updateSetup();
}
const fmt=t=>Math.floor(t/60)+':'+(t%60).toFixed(2).padStart(5,'0');
function map(){
 const m=$('#map');m.hidden=camera===2;if(m.hidden)return;
 const ctx=m.getContext('2d'),track=data.tracks[course],k=[10,14,13][course];
 ctx.clearRect(0,0,m.width,m.height);ctx.strokeStyle='#768291';ctx.lineWidth=9;ctx.beginPath();
 for(const [x,z] of track.points)ctx.lineTo(200+x*k,135+z*k);
 ctx.closePath();ctx.stroke();
 for(let i=0;i<frame[3];i++){
    let a=field(i);if(a[11]||a[57]>0)continue;
    ctx.fillStyle=css(a[1]);ctx.beginPath();ctx.arc(200+k*a[18],135+k*a[20],i===focus?12:8,0,Math.PI*2);ctx.fill();
    ctx.lineWidth=2;ctx.strokeStyle=i===focus?'white':'black';ctx.stroke()
 }
}
function hud(){
 if(inPit()!==!$('#setup').hidden){
    if(inPit())selectRepair();
    updateSetup();
 }
 const s=field(focus);
 for(let i=0;i<frame[3];i++){
    const a=field(i),row=rows.children[i];
    row.style.order=a[2];row.className='row'+(focus===i?' sel':'')+(a[8]>0?' hit':'');
    const str=`${a[2]} <span style="background:${css(a[1])}"></span> ${data.cars[a[0]].name} <small>${a[11]?fmt(a[6]):a[57]?'PIT '+Math.ceil(a[57]):damageLabel(a)?'DAMAGE':frame[4]?(a[3]+1)+'/3':a[3]}</small>`;
    if(row.content!==str){row.content=str;row.innerHTML=str}
 }
 const tick=frame[1];$('#time').textContent=fmt(frame[7]?max(0,frame[7]-tick):tick);
 if(mode===3)$('#timeline').value=clock*600;
 $('#next').hidden=frame[0]!==2||frame[5]===frame[6];
 $('#stats').textContent=`${frame[8]} contacts  ·  ${frame[9]} rail  ·  Best ${fmt(s[5])}`;
 $('#telemetry').innerHTML=`<small class="accent">${data.cars[s[0]].name}</small><br><b>${(s[4]*3.6).toFixed(1)}</b> km/h<br><small>${Math.round(s[13])} RPM  ·  ${s[12].toFixed(2)} V<br>WHEEL LOAD / N<br>${[34,39,44,49].map(i=>s[i].toFixed(1)).join(' · ')}</small>`;
 let banner='';
 if(frame[0]===0)banner=Math.ceil(frame[2]);
 else if(frame[0]===2)banner=frame[3]===1?'Session complete':data.cars[field(frame[10])[0]].name+' wins';
 else if(s[57])banner='Repair   '+s[57].toFixed(1)+' s';
 else if(damageLabel(s))banner=damageLabel(s);
 else if(impact){
    const part=i=>['FL','FR','RL','RR'][i];
    banner=data.cars[field(impact[2])[0]].name+' '+part(impact[5])+' × '+part(impact[6])+' '+data.cars[field(impact[3])[0]].name+' · '+(clock-impact[0]).toFixed(3)+' s';
 }else if(s[8]>0){
    const a=incidents.findLast(a=>a[1]===0&&a[0]<=clock&&clock-a[0]<.4&&(a[2]===focus||a[3]===focus));
    const part=i=>['FL','FR','RL','RR'][i]||'Body';
    banner=a?`${part(a[5])} × ${part(a[6])}  ·  ${a[7].toFixed(2)} N·s`:'Contact';
 }else if(s[50]>.04)banner='Air  '+s[50].toFixed(2)+' s';
 $('#banner').textContent=banner;map()
}
function seek(t){
 clock=min((recording.length-1)/600,max(0,t));frame=recording[Math.round(clock*600)];
 if(impact&&abs(clock-impact[0])>.82)impact=null;
 if(field(focus)[11]||field(focus)[57]>0){
    corner=-1;
    for(let i=0;i<frame[3];i++)if(!field(i)[11]&&!field(i)[57]){focus=i;break}
 }
}
let last=0;
function loop(now){
 const dt=min(.1,(now-last)/1000);last=now;
 if(!garage&&!paused){
    if(mode===3)seek(clock+(impact&&abs(clock-impact[0])<.044?min(dt*speed,1/600):dt*speed));
    else{
        residual+=dt*600;let steps=Math.floor(residual);residual-=steps;
        const k=(a,b)=>keys.has(a)||keys.has(b)?1:0;
        c.step(steps,k('d','arrowright')-k('a','arrowleft'),k(' ',' ')?0:k('w','arrowup')-.6*k('s','arrowdown'),k(' ',' '),+assist);
        frame=snapshot();saveStock();
        if(frame[3]>1&&field(focus)[11])for(let i=0;i<frame[3];i++)if(!field(i)[11]&&!field(i)[57]){focus=i;break}
    }
 }
 render();if(!garage)hud();requestAnimationFrame(loop)
}
let dragging=false;
canvas.onpointerdown=e=>{dragging=true;canvas.setPointerCapture(e.pointerId)};
canvas.onpointermove=e=>{if(garage&&dragging){theta+=e.movementX*.009;pitch=min(1.5,max(.08,pitch+e.movementY*.01))}};
canvas.onlostpointercapture=canvas.onpointerup=()=>dragging=false;
canvas.onwheel=e=>{zoom=max(.7,min(1.6,zoom+e.deltaY*.001))};
onkeydown=e=>{
 const k=e.key.toLowerCase();keys.add(k);
 if(e.metaKey||e.ctrlKey||e.repeat)return;
 if(k==='escape')launch();
 else if(garage&&k==='enter')go();
 else if(!garage){
    if(k==='p'||mode===3&&k===' '){e.preventDefault();$('#pause').click()}
    if(k==='c')$('#camera').click();
    if(k==='b'){openBody=!openBody;rebuild()}
    if(k==='f'&&mode===3)$('#debris')?.click();
    if(k==='d'&&mode===3)$('#damage')?.click();
    if(k==='r'&&mode!==3)c.recover();
    if(k==='tab'&&mode===3){e.preventDefault();corner=-1;focus=(focus+1)%10}
    if(mode===3&&k.startsWith('arrow')){e.preventDefault();seek(clock+(k==='arrowleft'?-1:1))}
 }
};
onkeyup=e=>keys.delete(e.key.toLowerCase());onblur=()=>keys.clear();
async function init(){
 const decode=s=>Uint8Array.from(atob(s),v=>v.charCodeAt(0));
 c=(await WebAssembly.instantiate(decode(encodedPhysics))).instance.exports;
 c._initialize();c.init();restoreStock();
 const stream=new Blob([decode(encodedGeometry)]).stream().pipeThrough(new DecompressionStream('gzip'));
 initGL(await new Response(stream).arrayBuffer());
 launch();render();$('#message').hidden=true;requestAnimationFrame(loop)
}
init().catch(e=>{$('#message').hidden=false;$('#message').textContent=e.message;console.error(e)});

