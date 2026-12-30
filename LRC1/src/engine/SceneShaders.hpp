#pragma once
// Source shaders for the reconstruction. Both PAK dialects feed one material model.
// The original compiled techniques remain readable by the resource inspector.
namespace artyshock::shader {
constexpr char vertex[] = R"hlsl(
row_major float4x4 wvp : register(c0);
row_major float4x4 world : register(c4);
float4 lightPosition[3] : register(c8);
float4 lightColor[3] : register(c11);
float4 geometry : register(c14);
float4 towardSun : register(c15);
float4 sunColor : register(c16);
struct V { float4 position:POSITION; float3 normal:TEXCOORD0; float4 uv:TEXCOORD1;
           float2 lm:TEXCOORD2; float3 gi:TEXCOORD3; float3 pos:TEXCOORD4; float3 tangent:TEXCOORD5; };
V vsMain(float3 p:POSITION, float3 n:NORMAL, float4 col:COLOR0, float4 tangent:TANGENT0, float2 uv:TEXCOORD0,
         float2 uv1:TEXCOORD1, float2 uv2:TEXCOORD2) {
    V v;
    v.position=mul(float4(p,1),wvp);
    v.normal=mul(float4(n,0),world).xyz;
    v.pos=mul(float4(p,1),world).xyz;
    v.tangent=mul(float4(tangent.xyz,0),world).xyz;
    v.gi=col.rgb;
    if (geometry.x>.5) {
        v.normal=normalize(v.normal);
        if(geometry.y>.5) {
            v.gi=0;
            [unroll] for(int i=0;i<3;i++) {
                float3 d=lightPosition[i].xyz-v.pos;
                float r2=max(.001,dot(d,d));
                v.gi+=lightColor[i].rgb*max(0,dot(v.normal,d))*rsqrt(r2)/r2;
            }
        } else v.gi=saturate(dot(v.normal,towardSun.xyz))*sunColor.rgb;
        v.gi*=geometry.z;
    }
    v.uv=float4(uv,uv1);
    v.lm=uv2;
    return v;
}
)hlsl";
constexpr char pixel[] = R"hlsl(
sampler2D baseTex:register(s0);
sampler2D detailTex:register(s1);
sampler2D mapRGB:register(s2);
sampler2D mapL:register(s3);
samplerCUBE envRGB:register(s4);
samplerCUBE envL:register(s5);
sampler2D reflectionPlane:register(s6);
sampler2D shadowTex:register(s7);
float4 eye : register(c0);
float4 sunlight : register(c1);
float4 material : register(c2); // dynamic, lightmap, detail, alpha
float4 surface : register(c3); // normal reflectance, reflection flag, lightmap UV set, water
float4 player : register(c4); // x, z, sin, cos
float4 fx : register(c5); // car height, lamps, indicators, clock
float4 lamp : register(c6); // brake, headlight, body, reflection probe
float4 flags : register(c7); // receives sun shadow, flat colour, unused, alpha gloss
float4 params : register(c8); // detail UV, mask, translucent, current exposure
float4 terrain : register(c9); // projected shadow enabled in w
float4 lampPos : register(c10); // xyz and diffuse/pi
float4 lampColor : register(c11);
float4 attenuation : register(c12);
float4 specular : register(c13);
float4 emit : register(c14);
float4 ambient : register(c15);
float4 exposure : register(c16); // cone coefficient, rod coefficient, measuring, probe
float4 direct : register(c17);
float4 diffuseColor : register(c18);
row_major float4x4 flatVP:register(c19);
row_major float4x4 shadowVP:register(c23);
static const float3 rgbToS=float3(-.060205,.54364,.359775);
float3 expose(float3 c) {
    float s=max(0,dot(c,rgbToS));
    if (exposure.z>.5) return float3(dot(c,float3(.299,.587,.114)),s,0);
    if (eye.w>.5) return c*exposure.x*params.w;
    return (c*exposure.x + s*float3(1.05,.97,1.27)*exposure.y)*params.w;
}
float3 decodeLight(float3 chroma,float lum) {
    return chroma * (exp2(min(64*lum,24))-1);
}
// The 2005 render targets store exposed RGB and the overflow of the brightest
// channel in alpha. The two builds use different ranges for the glow pass.
float4 encodeLight(float3 radiance) {
    if(exposure.z>.5) return float4(radiance,1);
    float3 col=max(0,radiance);
    float excess=max(0,max(col.r,max(col.g,col.b))-1);
    return float4(saturate(col),saturate(excess*(eye.w>.5 ? .0625 : .125)));
}
float3 environment(float3 dir) {
    return expose(decodeLight(texCUBE(envRGB,dir).rgb,texCUBE(envL,dir).r));
}
float4 psShadow(float4 uv:TEXCOORD1):COLOR {
    float a=eye.x;
    if(eye.y>.5) a*=tex2D(baseTex,uv.xy).a;
    return float4(a,a,a,1);
}
float4 psSky(float3 p:TEXCOORD4):COLOR {
    return encodeLight(environment(p-eye.xyz));
}
float4 psMain(float3 n:TEXCOORD0,float4 uv:TEXCOORD1,float2 lm:TEXCOORD2,
              float3 gi:TEXCOORD3,float3 p:TEXCOORD4,float3 tangent:TEXCOORD5):COLOR {
    float4 base=tex2D(baseTex,uv.xy);
    // The luminance material writes one to alpha even for foliage.
    // Only the visible colour technique tests texture coverage.
    if (params.y>.5 && exposure.z<.5) clip(base.a-(127.5/255.));
    float3 dir=p-eye.xyz;
    float dist=length(dir);
    float3 ray=dir/max(dist,.001);
    n=normalize(n+float3(0,0.00001,0));
    float ndl=saturate(dot(n,sunlight.xyz));
    float interior=eye.w;
    float3 result;
    if (surface.w>0.5) {
        float3 t=normalize(tangent);
        float3 bitangent=normalize(cross(n,t));
        float3 wave=base.rgb*2-1;
        float3 normal=normalize(wave.x*t+wave.y*bitangent+wave.z*n*diffuseColor.w);
        float3 reflected=reflect(ray,normal);
        float4 proj=mul(float4(reflected,0),flatVP);
        float2 st=float2(.5,-.5)*proj.xy/max(.0001,proj.w)+.5;
        float fresnel=surface.x+(1-surface.x)*pow(1-saturate(-dot(ray,normal)),5);
        float3 diffuse=diffuseColor.rgb*lampPos.w*direct.rgb*(1-fresnel)*material.w;
        result=expose(diffuse)+tex2D(reflectionPlane,st).rgb*(256*fresnel*specular.w);
        return encodeLight(result);
    }
    // Even a material without a specular texture uses Fresnel for transmission.
    float f=1-saturate(-dot(n,ray));
    float fresnel=surface.x+(1-surface.x)*(f*f)*(f*f)*f;
    if (material.x>.5) {
        // Each car uses the same opaque and transparent material equations,
        // with a different direct light and exposure in each demo.
        float3 lighting=gi;
        if(interior>.5) {
            float3 l=lampPos.xyz-p;
            float d=max(.001,length(l));
            float att=dot(float3(1,d,d*d),attenuation.xyz);
            lighting+=lampColor.rgb*(lampPos.w*max(0,dot(n,l))/max(.001,d*att));
        } else if (flags.x>.5) {
            // The traffic variant has vertex sunlight only. Only the
            // receiver technique on the player adds a sky ambient term.
            lighting+=lampPos.w*ambient.rgb;
        }
        if(flags.y>.5) base.rgb=diffuseColor.rgb;
        result=expose(base.rgb*(lighting+emit.rgb*emit.w*base.a));
        if(surface.y>.5 && lamp.w>.5) {
            float3 env=texCUBE(envRGB,reflect(ray,n)).rgb*256;
            float gloss=flags.w>.5 ? base.a : 1;
            result+=env*specular.rgb*(specular.w*gloss*fresnel);
        }
        // The garage brake pedal leaves its lamp material untouched.
        // Manual lamp preview is only used by the optional SDK controls.
        if (interior>.5) {
            result+=lamp.y*float3(1,.93,.74)*saturate(min(base.g,base.b));
            float dx=dot(p.xz-player.xy,float2(player.w,-player.z));
            if(fx.z*dx>.23 && frac(fx.w*1.6)<.47 && lamp.z>.5)
                result+=float3(.95,.36,.025)*saturate(base.r-base.b);
        }
    } else {
        float3 light;
        float2 luv=surface.z<.5 ? uv.xy : (surface.z<1.5 ? uv.zw : lm);
        float2 duv=params.x<.5 ? uv.xy : (params.x<1.5 ? uv.zw : lm);
        float4 atlas=tex2D(mapRGB,luv);
        float3 chroma=atlas.rgb;
        float lum=tex2D(mapL,luv).r;
        float4 detail=tex2D(detailTex,duv);
        if(material.z>.5) base=saturate(base+2*(detail-.5));
        light=material.y>.5 ? decodeLight(chroma,lum) : gi;
        light+=emit.rgb*(emit.w*base.a);
        float2 dp=p.xz-player.xy;
        float2 rel=float2(dot(dp,float2(player.w,-player.z)),dot(dp,player.zw));
        if (terrain.w>.5) {
            float4 q=mul(float4(p,1),shadowVP);
            float2 st=float2(.5,-.5)*q.xy/max(.001,q.w)+.5;
            float mask=tex2D(shadowTex,st).r;
            // Keep the baked bounce and remove just the direct irradiance.
            float sunMask=material.y>.5 ? atlas.a : 1;
            light-=mask*sunMask*lampPos.w*ndl*direct.rgb;
        }
        float cone=saturate(1-abs(rel.x)/max(.25,1.2+rel.y*.27))*saturate(1-rel.y/27)*smoothstep(1,3,rel.y);
        light+=fx.y*cone*float3(1,.93,.71)*(interior>.5 ? 10500 : 138);
        result=expose(base.rgb*light);
    }
    // Exposure estimation always outputs a unit alpha, including for
    // blended draws. Their light is added to the previous sample.
    if(exposure.z>.5) return float4(result,1);
    if(params.z>.5 && params.y<.5) {
        float opacity=material.w*(direct.w>.5 ? base.a : 1);
        return float4(result,(1-opacity)*(1-fresnel));
    }
    return encodeLight(result);
}
)hlsl";
constexpr char postVertex[] = R"hlsl(
float4 delta:register(c0);
float4 main(float2 p:TEXCOORD0,out float2 uv:TEXCOORD0):POSITION {
    uv=p;
    return float4(p.x*2-1-delta.x,1-p.y*2+delta.y,0,1);
}
)hlsl";
constexpr char postPixel[] = R"hlsl(
sampler2D scene:register(s0);
sampler2D a:register(s1);
sampler2D b:register(s2);
sampler2D c:register(s3);
sampler2D d:register(s4);
sampler2D e:register(s5);
float4 args:register(c0);
float4 vision:register(c1);
float4 down(float2 uv:TEXCOORD0):COLOR {
    float2 s=args.xy;
    float4 col=0;
    if(args.z>.5) {
        [unroll] for(int y=0;y<4;y++) [unroll] for(int x=0;x<4;x++) {
            float4 t=tex2D(scene,uv+(float2(x,y)+.5)*s);
            if(args.z<1.5) t.rgb*=t.a;
            else if(args.z>2.5) t.rgb*=t.a+(1./16.);
            col+=t;
        }
        if(args.z>2.5)
            return float4(dot(col.rgb,float3(.299,.587,.114)),max(0,dot(col.rgb,float3(-.060205,.54364,.359775))),0,1);
        return col*(1./16.);
    }
    uv+=s;
    s*=.5;
    return (tex2D(scene,uv+s)+tex2D(scene,uv-s)+tex2D(scene,uv+s*float2(1,-1))+tex2D(scene,uv+s*float2(-1,1)))*.25;
}
float4 filterShadow(float2 uv:TEXCOORD0):COLOR {
    // Each legacy pass accumulated two pairs of taps with an 8-bit
    // texture factor. Preserve the asymmetric offsets of its screen grid.
    float s=args.x;
    float2 y0=uv-float2(0,2*s);
    float2 y1=uv-float2(0,s);
    float2 x=float2(s,0);
    float a=tex2D(scene,y0-x).r+tex2D(scene,y1-x).r;
    float b=tex2D(scene,y0).r+tex2D(scene,y1).r;
    float v=(round(a*64)+round(b*64))/255.;
    return float4(v,v,v,1);
}
float4 blur(float2 uv:TEXCOORD0):COLOR {
    float2 v=args.xy;
    // Bilinear sample pairs represent a symmetric 29-tap Gaussian.
    const float offsets[7]={1.4700359,3.4304535,5.3917408,7.3543434,9.3186464,11.284958,13.253506};
    const float weights[7]={.2045755,.1382282,.0682478,.024618,.0064861,.0012478,.0001752};
    float4 sum=.1128423*tex2D(scene,uv);
    [unroll] for(int i=0;i<7;i++) {
        float2 offset=v*offsets[i];
        sum+=weights[i]*(tex2D(scene,uv-offset)+tex2D(scene,uv+offset));
    }
    return sum;
}
float4 composite(float2 uv:TEXCOORD0):COLOR {
    float3 col=tex2D(scene,uv).rgb;
    float3 bloom=tex2D(a,uv).rgb*16+tex2D(b,uv).rgb*8+tex2D(c,uv).rgb*4+tex2D(d,uv).rgb*2+tex2D(e,uv).rgb;
    float3 x=col+bloom*((args.z>.5 ? 16. : 8.)/31.);
    if (args.z>.5) {
        float s=max(0,dot(x,float3(-.060205,.54364,.359775)));
        x=vision.x*x+s*vision.y*float3(1.05,.97,1.27);
    }
    return float4(saturate(x),1);
}
)hlsl";
}

