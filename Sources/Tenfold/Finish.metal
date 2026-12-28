#include <metal_stdlib>
using namespace metal;
struct Vertex { float3 p,n; float4 color; };
struct Uniforms {float4x4 vp,model; float4 eye,params;};
struct Out {float4 pos [[position]]; float3 p,n; float4 tint; float4 eye,params;};
vertex Out vertexMain(device const Vertex *v [[buffer(0)]],constant Uniforms &u [[buffer(1)]],uint i [[vertex_id]]) {
    float4 p=u.model*float4(v[i].p,1);
    float4 clip=u.vp*p;
    clip.xy+=clip.w*u.params.xy;
    return {clip,p.xyz,(u.model*float4(v[i].n,0)).xyz,v[i].color,u.eye,u.params};
}
float hash(float2 p){
    float3 a=fract(p.xyx*.1031);
    a+=dot(a,a.yzx+33.33);
    return fract((a.x+a.y)*a.z);
}
float noise(float2 v){
    float2 f=fract(v),i=floor(v);
    f=f*f*(3-2*f);
    return mix(mix(hash(i),hash(i+float2(1,0)),f.x),mix(hash(i+float2(0,1)),hash(i+1),f.x),f.y);
}
float grid(float2 p){
    float2 q=abs(fract(p-.5)-.5)/max(fwidth(p),.00001);
    return 1-min(1.f,min(q.x,q.y));
}
fragment float4 finish(Out i [[stage_in]]) {
    int m=int(i.tint.w+.5);
    float3 c=i.tint.rgb,eye=i.eye.xyz,v=normalize(eye-i.p),n=normalize(i.n);
    if(dot(n,v)<0)n=-n;
    float2 p=i.p.xz;
    float grain=hash(i.pos.xy)-.5;
    if(m==5){
        float r=length(p);
        float3 floor=mix(float3(.185,.214,.244),float3(.054,.064,.084),smoothstep(.05,.61,r));
        floor+=grid(p*20)*.044*(1-smoothstep(.22,.55,r));
        floor+=(1-smoothstep(.00015,.001,abs(r-.297)))*.14;
        floor+=grain*.012;
        float2 d=p/float2(i.params.z*.39,i.params.w*.38);
        floor*=1-.75*exp(-dot(d,d)*.55);
        return float4(floor,1);
    }
    if(m==6)return float4(.008,.011,.018,.67);
    if(m==7)return float4(c,1);
    if(m==8||m==9){
        float2 uv=i.p.xz+i.p.y*float2(.34,1);
        float rough=noise(uv*3)*.08+noise(uv*29)*.04+grain*.055;
        if(m==8)c*=.89+rough+noise(uv*.72)*.14;
        else c+=.5*rough-.03+grid(uv*.5)*.01;
    }
    float3 l=normalize(float3(.32,.85,.43));
    float direct=saturate(dot(l,n)),rim=saturate(dot(normalize(float3(-.6,.44,-.82)),n));
    float3 r=reflect(-v,n);
    float edge=pow(1-saturate(dot(n,v)),4.f);
    float3 lit=c*(.52+.36*direct+.21*rim+.13*n.y);
    if(m<5) {
        float glaze=m==1?.75:m==2?.48:m==3?.12:.24;
        float shine=pow(saturate(dot(n,normalize(l+v))),m==2?42.f:105.f);
        float strip=smoothstep(.935,.98,r.y+.1*r.x)+.6*smoothstep(.976,.999,dot(r,normalize(float3(-.55,.46,.74))));
        lit+=glaze*(float3(.86,.93,1)*(strip*.44+edge*.47+.56*shine+.14*rim*rim));
        if(m==1)lit+=float3(.06,.12,.21)*saturate(r.y);
        if(m==3)lit+=grain*.014;
    }
    if(i.eye.w>0)lit=mix(lit,float3(.65,.73,.8),smoothstep(10.f,64.f,distance(eye,i.p))*.32);
    return float4(lit,1);
}
