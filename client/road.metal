#include <metal_stdlib>
using namespace metal;
enum Material : int {
    Matte, Body, Glass, BlackGlass, Chrome, Rubber, WheelMetal, Lens, Tail, Led, Brake,
    Interior, Display, Mirror, Ground, Marking, Hill, Tree, Board, Building, Trackside,
    Fabric, TyreLetter, Dust, TrailMark, Cone, WetMark, Particle, DashLight, Reverse, Plate, Grill, Rotor, Rim, Trim, Leather, RimBlack, Foliage, Cover, Indicator, Diagram, SurveyFloor, Airbag, Primer, Conduit, Fins, ScreenMesh, Brushed, BeadFoam, GrassTip, LoopTrack, Spray, PivotDeck, DrivingTip, Precast, Prismatic, FloodLens
};
struct Vertex {
    packed_float3 p,n;
    uchar4 color;
    float kind;
    float2 uv;
    uint joints,weights;
};
struct View {
    float4x4 clip,shadow,farShadow;
    float4 eye,sun,right,up,forward,paint,lights,car,carX,carY,settings;
    float4 panes[7],crash,lamps,ages[2],stage,silhouette[3],outage;
    float4 extent,foot[18],shape[18],ground,atmosphere,curbs,inspectionLight,weather,motion,plane,blades;
    float4 lane,materials[2],passLimits,trailLimits,trailZones[8],plateTravel[2],beltTravel[8];
    float4 contact,tireCenter[4],tireAxle[4],photo;
    float4 filmInfo,film[60],projector[6],beamLens,beamScale,flood;
    ushort4 wear[32];
};
struct Object {
    float4x4 transform;
    float4 params; // bind, wheel, ghost, opacity
    float4 plane;
    float4 tire; // compression, runout, rotor temperature, dirt
    float4 pinch;
    float4 rimDent,fixture,rubber,thermogram;
};
struct Joint {float4 displacement,scratch;};
struct Source {float4 displacement,scratch,track;};
struct Imprint {float4 center,axis,normal;};
struct Varying {
    float4 position [[position]];
    float3 world,normal,local;
    float4 color;
    float2 uv;
    float4 damage;
    float kind [[flat]];
    float ghost [[flat]];
    float3 moved;
    uint code [[flat]];
    float4 stress;
};
constexpr sampler tile(address::repeat,filter::linear,mip_filter::linear);
constexpr sampler meadowRepeat(address::repeat,filter::linear,mip_filter::linear,max_anisotropy(4));
constexpr sampler image(address::clamp_to_edge,filter::linear,mip_filter::linear);
constexpr sampler nearestTex(address::clamp_to_edge,filter::nearest);
constexpr sampler sunfilter(coord::normalized,filter::linear,address::clamp_to_edge,compare_func::less_equal);
float ramp(float a,float b,float x){float q=saturate((x-a)/(b-a));return q*q*(3.-2.*q);}
bool highLoopPaving(float2 at){return at.x>=1300.&&at.x<=1890.&&at.y>=433.&&at.y<=516.;}
float3 srgb(float3 rgb){return pow(max(0.f,rgb),float3(2.2));}
float3 finish(float3 c,float exposure){
    c=max(c*exposure,0.f);
    float3 t=c*(2.08*c+.115)/(c*(1.93*c+.889)+.187);
    return pow(saturate(t),float3(.454545));
}
// Screen-colour details (glass droplets, emissive decals, instruments)
// enter a scene-linear exposure through the inverse of finish().
float3 unmapColor(float3 rgb){
    float3 t=srgb(saturate(rgb));
    float3 a=2.08-1.93*t,b=.115-.889*t;
    return (sqrt(b*b+.748*a*t)-b)/max(.001,2.*a);
}
float4 detailColor(float4 rgb,constant View& cam){
    return cam.photo.x>0.?float4(unmapColor(rgb.rgb),rgb.a):rgb;
}
// The exposure stores float32 sums, not successive 8-bit blends. A bright
// reflection crossing a pixel during the shutter interval contributes its
// light before the film curve, bloom, vignette and display transfer.
kernel void integratePhoto(texture2d<half,access::read> negative [[texture(0)]],
    texture2d<float,access::write> output [[texture(1)]],
    device packed_float3* exposure [[buffer(0)]],constant float4& info [[buffer(1)]],
    uint2 pos [[thread_position_in_grid]]){
    uint w=negative.get_width();
    if(pos.x>=w||pos.y>=negative.get_height())return;
    uint i=pos.y*w+pos.x;
    float3 total=clamp(float3(negative.read(pos).rgb),0.f,60000.f);
    if(info.x>0.)total+=float3(exposure[i]);
    exposure[i]=packed_float3(total);
    float3 rgb=total*info.y;
    float3 gray=float3(dot(rgb,float3(.2126,.7152,.0722)));
    output.write(float4(finish(mix(gray,rgb,info.z),info.w),1.),pos);
}
float3 mapCube(float3 v){return float3(v.x,v.z,-v.y);}
float3 horizonColor(int light,float d){
    if(light==4)return mix(float3(.019,.032,.063),float3(.076,.101,.147),pow(d,8.));
    if(light==1)return mix(float3(.55,.38,.35),float3(2.42,.825,.253),pow(d,4.4));
    if(light==2)return mix(float3(.59,.663,.75),float3(.953,.91,.84),pow(d,3.8));
    if(light==3)return mix(float3(.133,.18,.295),float3(.894,.318,.142),pow(d,7.));
    return mix(float3(.43,.652,.92),float3(.983,.908,.762),pow(d,5.));
}
// Same two slanted drainage fields as weather::depth. Film is in mm.
// The shader test compares both calculations at wheel and random positions.
float poolLobe(float2 p){
    float2 g=floor(p);
    float i=(g.x*173.+g.y*397.)*.001+.0005;
    float j=(g.x*613.-g.y*279.)*.001+.0005;
    float2 d=(p-g-float2(.38,.34)-float2(.24,.32)*fract(float2(i,j)))*float2(2.48,3.1);
    float q=saturate(1.38-1.42*dot(d,d));
    float end=min(1.,min(p.x-g.x,1.-(p.x-g.x))*24.);
    return q*q*(3.-2.*q)*end;
}
float2 basinOffset(int2 c){
    uint k=as_type<uint>(c.x)*0xbd6ee5du+as_type<uint>(c.y)*0x7d45c59u;
    k=(k^(k>>16))*0x7feb352du;k=(k^(k>>15))*0x846ca68bu;k^=k>>16;
    return float2(k&65535u,k>>16)*(1./32768.)-1.;
}
float2 basinRipple(float2 p){
    int2 cell=int2(floor(p));
    float2 w=fract(p);
    w=w*w*(3.-2.*w);
    return mix(mix(basinOffset(cell),basinOffset(cell+int2(1,0)),w.x),
               mix(basinOffset(cell+int2(0,1)),basinOffset(cell+int2(1,1)),w.x),w.y);
}
float waterDepth(float2 p){
    float x=p.x+33.,y=p.y;
    float2 wide=basinRipple(float2(x*.125+y*.046875,y*.25-x*.0625));
    float2 fine=basinRipple(float2(x*.375-y*.09375,y*.625+x*.1875));
    x+=3.81*wide.x+.87*fine.x;
    y+=1.17*wide.y+.27*fine.y;
    float a=poolLobe(float2(x*.0187+y*.0041+.34,y*.0867-x*.0076+.12));
    float b=poolLobe(float2(x*.0303-y*.0107+.46,y*.1561+x*.0124+.76));
    return .85+6.15*max(a,.78*b);
}
float3 weatherHorizon(int light,float d,int sky){
    float3 c=sky==1?float3(.426,.528,.649):sky==2?float3(.226,.307,.401):
             sky==3?float3(.677,.762,.886):float3(.635,.716,.808);
    float h=d*d*d;
    if(light==1)c=c*float3(.962,.731,.684)+h*float3(.417,.157,.041);
    else if(light==2)c=c*float3(1.04,1.016,.983);
    else if(light==3)c=c*float3(.172,.201,.272)+h*float3(.089,.037,.023);
    else if(light==4)c=c*float3(.019,.027,.049)+h*float3(.012,.018,.027);
    return c;
}
float3 cloudCover(float3 ray,float3 sun,texture2d<float> grain,int light,float4 weather){
    int sky=int(weather.x);
    float h=max(0.,ray.z),d=saturate(dot(ray,sun));
    float3 haze=weatherHorizon(light,d,sky);
    if(h<=.002)return haze;
    // Wind and a slower high ceiling move on simulation time. A wider,
    // darker lower shelf in a downpour keeps the outlines of the hills.
    float2 drift=(weather.zw+float2(2.3,.52))*.00026*weather.y;
    float2 at=ray.xy/(h+.115)*.093+float2(.135,.89)-drift;
    float4 a=grain.sample(tile,at,level(0));
    float b=grain.sample(tile,at*2.35+drift*.64,level(0)).g;
    float c=grain.sample(tile,at*float2(6.26,3.43)+drift*2.1,level(0)).g;
    float edge=grain.sample(tile,at+.013*sun.xy,level(0)).g;
    float band=ramp(.31,.67,a.g*.57+b*.29+c*.14);
    float shadow=mix(.88,.31,band)+.68*(a.g-edge);
    float beam=pow(d,14.)*ramp(.68,.27,a.g)*ramp(.6,.11,c);
    float3 color=haze*float3(.839,.903,1.)*max(.18,shadow);
    if(sky==3)color=mix(color,haze,.43);
    if(sky==4)color=mix(color,haze,.73);
    color+=haze*beam*(sky==1?1.27:sky==2?.59:.31);
    return mix(haze,color,1.-exp2(-h*(sky==4?3.6:9.)));
}
// Stereographic projection avoids a seam as the driver turns around.
// The star pattern and moon use direction, so the sky seen by the car,
// the camera and the wet ground agree. Filter small points in angle.
float3 moonSky(float3 ray,float3 sun,texture2d<float> grain){
    float h=max(0.,ray.z),d=saturate(dot(ray,sun));
    float3 horizon=horizonColor(4,d);
    float3 night=mix(horizon,float3(.0019,.0047,.0156),1.-exp2(-h*7.9));
    float2 at=ray.xy/(1.+h)*144.;
    uint2 cell=uint2(floor(at)+151.);
    uint seed=cell.x*121379u+cell.y*457019u+519479u;
    seed^=seed>>16;seed*=0x7feb352du;seed^=seed>>15;seed*=0x846ca68bu;seed^=seed>>16;
    float2 p=fract(at)-.16-.68*float2(seed&255u,(seed>>8)&255u)/255.;
    float2 dx=dfdx(at),dy=dfdy(at);
    float width2=clamp(.17*(dot(dx,dx)+dot(dy,dy)),.0016,.091);
    float power=float((seed>>16)&255u)/255.;
    float star=(seed>>24)<17u?exp2(-dot(p,p)/width2)*(.00013+.00113*power*power*power)/width2:0.;
    night+=star*ramp(.043,.244,h)*mix(float3(.71,.84,1.),float3(1.,.945,.84),power);
    float3 x=normalize(cross(sun,float3(0.,0.,1.))),z=cross(x,sun);
    float2 disk=float2(dot(ray,x),dot(ray,z))/.0087;
    float dist=length(disk);
    float edge=clamp(fwidth(dist)*.5,.018,.95);
    float limb=ramp(1.+edge,1.-edge,dist);
    float3 moon=float3(.82,.895,1.);
    float detail=grain.sample(tile,.097*disk+float2(.18,.67),level(0)).g;
    night+=moon*(limb*(.52+detail*1.35)+.17*exp2(-1.06*dist)+.033*exp2(-.14*dist)+.018*pow(d,46.));
    float2 uv=ray.xy/(h+.093)*float2(.077,.116)+float2(.175,.76);
    float a=grain.sample(tile,uv,level(0)).g;
    float b=grain.sample(tile,uv*2.35,level(0)).g;
    float c=grain.sample(tile,uv*6.28,level(0)).g;
    float cloud=ramp(.526,.648,.55*a+.31*b+.14*c)*ramp(0.,.086,h);
    float3 silver=moon*(.015+.009*a+.13*exp2(-.132*dist)+.046*pow(d,27.));
    night=mix(night,silver,.76*cloud);
    return mix(horizon*.83,night,ramp(-.08,.005,ray.z));
}
float3 sky(float3 ray,float3 sun,texture2d<float> grain,int light,float4 weather){
    if(weather.x>.5)return cloudCover(ray,sun,grain,light,weather);
    if(light==4)return moonSky(ray,sun,grain);
    float h=max(0.,ray.z),d=saturate(dot(ray,sun));
    bool low=light==1,grey=light==2,late=light==3;
    float3 zenith=low?float3(.037,.129,.288):grey?float3(.194,.265,.359):
                  late?float3(.009,.028,.091):float3(.029,.133,.378);
    float3 high=low?float3(.245,.275,.455):grey?float3(.509,.589,.679):
                late?float3(.056,.097,.225):float3(.197,.406,.72);
    float3 horizon=horizonColor(light,d);
    float t=1.-exp2(-h*5.45);
    float3 col=mix(mix(horizon,high,ramp(0.,.31,h)),zenith,t*t);
    float3 luma=low?float3(1.,.53,.174):late?float3(.032,.027,.02):float3(1.,.958,.897);
    float haze=pow(d,24.);
    if(!grey)col+=luma*((low?.64:.211)*haze+.82*pow(d,260.)+(late?0.:22.)*ramp(.999944,.999988,d));
    if(ray.z>.005){
        // Two cloud layers, projected at different heights and shears.
        // Constant world coordinates keep probe and camera reflections aligned.
        float2 uv=ray.xy/(h+.073)*.072+float2(.157,.468);
        float a=grain.sample(tile,uv,level(0)).g;
        float b=grain.sample(tile,uv*2.35,level(0)).g;
        float c=grain.sample(tile,uv*6.28,level(0)).g;
        float n=.585*a+.27*b+.145*c;
        float edge=grain.sample(tile,uv+.0036*sun.xy,level(0)).g;
        float wisps=grain.sample(tile,uv*float2(2.6,.59)+float2(.39,.17),level(0)).g;
        float density=ramp(grey?.199:.473,grey?.52:.608,n)*ramp(.007,.124,h);
        float3 tint=low?mix(float3(.403,.309,.356),float3(1.47,.72,.334),haze*.68+.21):
            late?mix(float3(.078,.093,.173),float3(.45,.192,.139),haze):
            grey?float3(.48,.519,.596):float3(.992,1.017,1.04);
        col+=tint*ramp(.455,.698,wisps)*.187*ramp(0.,.25,h);
        col=mix(col,tint*(1.46-n*.94+(grey?.43:.79)*haze+1.79*(a-edge)),density*.94);
        if(!grey&&!late)col+=luma*(haze*.69*4.*density*(1.-density));
    }
    return mix(col,horizon*.77,ramp(.008,-.11,ray.z));
}
// The studio is a small, analytic light stage in vehicle coordinates. The
// lighting cards have dimensions in metres so their reflections shift across
// the clearcoat and glazing as the camera moves close to the car.
float3 bodyVector(constant View& view,float3 d){
    return float3(dot(d,view.carX.xyz),dot(d,view.carY.xyz),dot(d,cross(view.carX.xyz,view.carY.xyz)));
}
float softbox(float2 q,float2 halfSize,float blur){
    float2 margin=halfSize-abs(q);
    float d=min(margin.x,margin.y);
    return ramp(-blur,blur,d);
}
float3 stage(float3 p,float3 d,float blur){
    float3 col=mix(float3(.018,.021,.027),float3(.194,.227,.268),ramp(-.51,.59,d.z));
    float warm=d.x>0.?1.:.77;
    float2 ceil=p.xy+d.xy*((4.85-p.z)/max(.001,d.z));
    float2 wall=p.xz+d.xz*((6.5-sign(d.y)*p.y)/max(.001,abs(d.y)));
    float2 end=p.yz+d.yz*((7.65-sign(d.x)*p.x)/max(.001,abs(d.x)));
    float b=.08+4.*blur;
    float panel=softbox(ceil-float2(.35,-.65),float2(3.65,1.35),b+.36);
    float rim=softbox(ceil-float2(.1,2.4),float2(4.5,.235),b);
    float strip=softbox(wall-float2(-1.6,2.82),float2(4.4,.38),b+.19);
    float fill=softbox(wall-float2(4.78,1.8),float2(.89,2.1),b+.42);
    float key=softbox(end-float2(-.5,2.96),float2(3.8,.74),b+.79);
    float edge=softbox(end-float2(3.7,2.58),float2(.205,2.65),b);
    col+=float3(1.,.976,.93)*(panel*3.93+key*warm*2.7+fill*1.52);
    col+=float3(.83,.913,1.)*(rim*4.64+strip*2.1+edge*2.88);
    col+=float3(.139,.17,.22)*exp(-23.*(d.z-.14)*(d.z-.14));
    return col;
}
float3 studioBackground(constant View& cam,float3 dir,float2 uv,texture2d<float> grain,texture2d<float> reflection){
    float3 d=bodyVector(cam,dir);
    float3 p=bodyVector(cam,cam.eye.xyz-cam.car.xyz)+float3(0,0,.465);
    float h=d.z;
    float3 horizon=float3(.102,.133,.178);
    float azimuth=.63+.37*dot(normalize(d.xy+float2(.0001)),float2(-.838,-.546));
    float3 backdrop=horizon*azimuth*(.06+.94*exp(-45.*(h-.03)*(h-.03)));
    backdrop+=float3(.023,.026,.034);
    backdrop+=float3(.071,.061,.055)*exp(-43.*(h+.08)*(h+.08))*azimuth;
    backdrop+=float3(.182,.216,.268)*exp(-1060.*(h+.073)*(h+.073))*azimuth;
    if(h>-.002)return backdrop;
    float3 point=p+d*max(0.,-p.z/h);
    float2 q=point.xy;
    float radius=length(q);
    float reach=ramp(max(11.25,cam.extent.y+6.5),max(4.2,cam.extent.y),radius);
    if(reach<=0.)return backdrop;
    float2 textureUV=q*float2(.47,.37);
    float pat=grain.sample(tile,textureUV).r-.5;
    float grit=grain.sample(tile,q*.076).g-.5;
    float3 floor=mix(float3(.072,.083,.101),float3(.128,.146,.169),ramp(0.,6.,radius));
    floor*=.71+.28*exp(-.094*dot(q-float2(-1.3,-1.7),q-float2(-1.3,-1.7)));
    floor*=1.+pat*.074+grit*.092;
    if(cam.car.w>1.5){
        float2 delta=cam.stage.xy+q.x*cam.carX.xy+q.y*cam.carY.xy;
        float2 relative=float2(dot(delta,cam.stage.zw),dot(delta,float2(-cam.stage.w,cam.stage.z)));
        // A fixed metre grid and ten-centimetre registration marks. Leave
        // only a hint of the lines behind the body so local folds read first.
        float2 grad=clamp(fwidth(relative),float2(.001),float2(.6));
        float2 m=abs(relative-round(relative));
        float2 grid=saturate(.64+(.0025-m)/grad)*saturate(.012/grad);
        float2 tick=abs(relative*10.-round(relative*10.))*.1;
        float2 ticks=saturate(.54+(.0015-tick)/grad)*saturate(.007/grad);
        float ticksVisible=max(ticks.x*ramp(.043,.008,m.y),ticks.y*ramp(.043,.008,m.x));
        float center=max(grid.x*ramp(.08,.02,m.y),grid.y*ramp(.08,.02,m.x));
        floor+=float3(.86,.95,1.)*(.028*max(grid.x,grid.y)+.076*ticksVisible+.064*center);
    }
    float2 f=abs(q)-float2(1.435,.792);
    float2 a=max(abs(q)-float2(1.67,.536),0.);
    float broad=exp(-dot(a,a)*1.24);
    float2 w=max(abs(f)-float2(.086,.091),0.);
    float tire=exp(-dot(w,w)*127.);
    float2 under=max(abs(q)-float2(1.64,.498),0.);
    float core=exp(-dot(under,under)*5.8);
    float ao=(1.-.72*broad)*(1.-.855*core)*(1.-.95*tire);
    for(int i=0;i<int(cam.extent.x);i++){
        float4 shadow=cam.shape[i];
        float2 delta=q-cam.foot[i].xy;
        if(dot(delta,delta)>shadow.w*shadow.w)continue;
        float2 rel=float2(dot(delta,shadow.xy),dot(delta,float2(-shadow.y,shadow.x)));
        rel*=cam.foot[i].zw;
        float r=dot(rel,rel);
        ao*=1.-shadow.z*(.67*exp(-2.61*r)+.33*exp(-1.04*r));
    }
    floor*=ao;
    float4 ref=reflection.sample(image,float2(uv.x,1.-uv.y),level(1.775+.84*abs(h)));
    float weight=(.416+.41*pow(1.-abs(h),6.))*sqrt(ao);
    float3 ghost=srgb(ref.rgb/max(.2,ref.a))*.365;
    floor=mix(floor,ghost,saturate(weight*ref.a));
    return mix(backdrop,floor,reach);
}


struct Full {float4 p [[position]];float2 uv;};
vertex Full fullScreen(uint id [[vertex_id]]){
    float2 coord=float2((id<<1)&2,id&2);
    return {float4(coord*2.-1.,1.,1.),float2(coord.x,1.-coord.y)};
}
// Integrate a single scatter along the visible camera segment.
// The optical centre and axes come from the physical assembly. Clip
// against the four bright sides of the projector frustum first so a
// camera far from the car also samples the narrow shaft accurately.
float shaft(constant View& v,depth2d<float> depth,int lamp,float3 eye,float3 dir,
            float distance,float sigma,float output){
    if(output<.0005)return 0.;
    constant float4* row=v.projector+3*lamp;
    float4 at=float4(eye,1.);
    float3 o=float3(dot(row[0],at),dot(row[1],at),dot(row[2],at));
    float3 r=float3(dot(row[0].xyz,dir),dot(row[1].xyz,dir),dot(row[2].xyz,dir));
    bool high=v.beamScale.w>.5;
    float rise=high?.19:.054;
    float4 k=float4(.62,.62,.48,rise);
    float4 planes=k*o.x+float4(o.y,-o.y,o.z,-o.z);
    float4 rates=k*r.x+float4(r.y,-r.y,r.z,-r.z);
    // Keep an exactly parallel ray on the visible side of each
    // plane. Eye and range use the same metre units as scene depth.
    const float top=1e6;
    float4 cuts=-planes/select(max(rates,1e-8),min(rates,-1e-8),rates<0.);
    float4 a=select(float4(0.),cuts,rates>=0.);
    float4 b=select(float4(top),cuts,rates<0.);
    float enter=max(max(a.x,a.y),max(a.z,a.w));
    float leave=min(min(b.x,b.y),min(b.z,b.w));
    float2 axial=(float2(.75,high?84.:61.)-o.x)/(r.x<0.?min(-1.e-8,r.x):max(1.e-8,r.x));
    enter=max(max(enter,min(axial.x,axial.y)),0.);
    leave=min(min(leave,max(axial.x,axial.y)),distance);
    if(enter>=leave)return 0.;
    constexpr int count=7;
    // Forward scattering is brighter towards the lens. Light loses
    // energy on both legs, from source to sample and sample to eye.
    float phase=.54+.62/(1.28+1.04*r.x);
    float dt=(leave-enter)/count;
    float sum=0.;
    for(int i=0;i<count;++i){
        float t=enter+(float(i)+.5)*dt;
        float3 p=o+t*r;
        float2 uv=float2(-p.y,p.z+p.x*v.beamLens.z)/(p.x*v.beamLens.xy);
        float ref=v.beamScale.z*(1.-v.beamLens.w/p.x)-.000002;
        float exposed=depth.sample_compare(sunfilter,uv*float2(.5,-.5)+.5,ref);
        float y=p.y/(.68+.313*p.x),z=p.z/p.x;
        float cap=.013*smoothstep(.132,.598,-y);
        float level=smoothstep(-.63,-.17,z)*(1.-smoothstep(cap-.008,cap+.041,z));
        float low=level*exp2(-1.86*y*y)/(1.+.0065*p.x*p.x);
        float focus=z-.003;
        float far=high?exp2(-4.85*y*y-153.*focus*focus)*smoothstep(2.5,8.,p.x)*1.12/(1.+.0022*p.x*p.x):0.;
        float edge=max(abs(uv.x),abs(uv.y));
        sum+=exposed*ramp(1.,.68,edge)*(low+far)*exp(-sigma*(p.x+t));
    }
    return output*phase*sigma*dt*sum;
}
float3 suspendedLight(constant View& v,depth2d<float> left,depth2d<float> right,
                      float3 ray,float distance){
    if(v.beamScale.x<=0.||v.weather.x<.5||v.eye.w==1.||v.lights.w<=0.)return float3(0.);
    float3 eye=bodyVector(v,v.eye.xyz-v.car.xyz);
    float3 dir=bodyVector(v,ray);
    if(max(eye.x,eye.x+dir.x*distance)<1.76)return float3(0.);
    float sigma=v.weather.x==4.?.0267:v.weather.x==3.?.0105:v.weather.x==2.?.0084:.00272;
    float2 current=(1.-v.outage.xy)*(1.-.94*v.lamps.xy)*v.lights.w;
    float leftEnergy=shaft(v,left,0,eye,dir,distance,sigma,current.x);
    float rightEnergy=shaft(v,right,1,eye,dir,distance,sigma,current.y);
    return float3(.19,.225,.275)*(leftEnergy+rightEnergy);
}
fragment float4 skyPass(Full in [[stage_in]],constant View& cam [[buffer(1)]],texture2d<float> grain [[texture(0)]],texture2d<float> floorImage [[texture(9)]],
                        depth2d<float> leftDepth [[texture(14)]],depth2d<float> rightDepth [[texture(15)]]){
    float2 uv=in.uv*2.-1.;
    float3 dir=normalize(cam.forward.xyz+uv.x*cam.right.xyz-uv.y*cam.up.xyz);
    float3 rgb=cam.car.w>.5?studioBackground(cam,dir,in.uv,grain,floorImage):sky(dir,cam.sun.xyz,grain,int(cam.atmosphere.x),cam.weather);
    rgb+=suspendedLight(cam,leftDepth,rightDepth,dir,20000.);
    return float4((cam.eye.w==1.||cam.photo.x>0.)?rgb:finish(rgb,cam.settings.x),1);
}
// Rain and snow occupy a 32 m repeat volume. Wrap only outside the
// visible sphere so moving the eye never replaces a live droplet.
uint fallHash(uint x){
    x^=x>>16;x*=0x7feb352du;x^=x>>15;x*=0x846ca68bu;x^=x>>16;
    return x;
}
struct Fall {
    float4 position [[position]];
    float2 corner;
    half4 color [[flat]];
    half snow [[flat]];
};
float shaftVisibility(constant View& v,depth2d<float> depth,float3 p){
    if(p.x<.56)return 0.;
    float2 s=float2(-p.y,p.z+p.x*v.beamLens.z)/(p.x*v.beamLens.xy);
    float ref=v.beamScale.z*(1.-v.beamLens.w/p.x)-.00001;
    float visible=depth.sample_compare(sunfilter,s*float2(.5,-.5)+.5,ref,level(0.));
    return visible*ramp(1.,.75,max(abs(s.x),abs(s.y)));
}
float particleLight(constant View& v,depth2d<float> depth,float4 point,int lamp){
    constant float4* row=v.projector+3*lamp;
    float3 p=float3(dot(row[0],point),dot(row[1],point),dot(row[2],point));
    float exposure=shaftVisibility(v,depth,p)*(1.-v.outage[lamp])*(1.-.94*v.lamps[lamp]);
    float lateral=p.y/(.68+.313*max(p.x,0.));
    float slope=p.z/max(.1,p.x);
    float cap=.013*smoothstep(.132,.598,-lateral);
    float dipped=exp2(-1.86*lateral*lateral)*ramp(cap+.041,cap-.008,slope);
    float spot=exp2(-4.85*lateral*lateral-153.*slope*slope);
    return exposure*(dipped+v.beamScale.w*spot)*.55;
}
vertex Fall fallVertex(uint i [[vertex_id]],uint index [[instance_id]],constant View& cam [[buffer(1)]],
                       depth2d<float> left [[texture(0)]],depth2d<float> right [[texture(1)]]){
    uint a=fallHash(index+1093u),b=fallHash(a+117u),c=fallHash(b+219u);
    float3 seed=float3(a&65535u,b&65535u,c&65535u)*(1./65536.);
    float3 r=float3(a>>16,b>>16,c>>16)*(1./65536.);
    bool snow=cam.weather.x==3.,storm=cam.weather.x==2.;
    float t=cam.weather.y;
    float speed=snow?1.12+1.23*r.z:7.8+3.46*r.z;
    float2 wind=cam.weather.zw*(snow?.84:.68);
    float3 velocity=float3(wind,-speed);
    float3 travel=velocity*t;
    if(snow){
        float phase=(1.03+1.34*r.x)*t+seed.y*6.28;
        travel.xy+=.26*float2(sin(phase),cos(phase*.93));
    }
    float3 center=(fract(seed+(travel-cam.eye.xyz)/32.+.5)-.5)*32.;
    float dist=length(center);
    float range=ramp(15.85,9.,dist)*ramp(.38,1.71,dist);
    float3 toCar=center+(cam.eye.xyz-cam.car.xyz);
    float3 local=bodyVector(cam,toCar);
    bool sheltered=abs(local.x+.21)<1.46&&abs(local.y)<.767&&local.z<.96&&local.z>-.28;
    float2 q=float2((i&1u)*2u,(i>>1)*2u)-1.;
    if(range<=.001||sheltered||dot(center,cam.forward.xyz)<.035){
        return {float4(2.,2.,.5,1.),q,half4(0.h),0.h};
    }
    float3 across=normalize(cam.right.xyz);
    float3 above=normalize(cam.up.xyz);
    float follow=cam.settings.z>=5.?0.:ramp(25.,9.,length(cam.eye.xyz-cam.car.xyz));
    float3 drift=velocity-cam.motion.xyz*follow;
    float3 view=center/max(dist,.001);
    float3 projected=drift-view*dot(view,drift);
    float d=length(projected);
    float exposure=snow?.00148:.0091;
    float size=(snow?.012+.016*r.y:.0028+.0025*r.y);
    float radius=size+dist*(snow?.00026:.00032);
    float3 axis=d>.001?projected/d:above;
    float3 side=normalize(cross(view,axis)+.0001*across);
    float extent=radius+min(snow?.038:.22,d*exposure)*.5;
    float3 point=center+radius*side*q.x+extent*axis*q.y;
    float4 clip=cam.clip*float4(point,1.);
    float alpha=(snow?.67:storm?.31:.24)*range*(.44+.56*r.x);
    if(!snow)alpha*=mix(.96,.57,ramp(8.,40.,d));
    if(cam.atmosphere.x>=3.){
        float beam=0.;
        if(cam.beamScale.x>0.){
            float4 at=float4(local,1.);
            beam=particleLight(cam,left,at,0)+particleLight(cam,right,at,1);
        }
        alpha*=(cam.atmosphere.x==4.?.21:.57)+.66*beam;
    }
    float3 rgb=snow?float3(.945,.965,1.):float3(.791,.878,.96);
    if(cam.photo.x>0.)rgb=unmapColor(rgb);
    return {clip,q,half4(half3(rgb),half(alpha)),half(snow)};
}
struct Glint {
    float4 position [[position]];
    float2 corner;
    float energy [[flat]];
    half3 tint [[flat]];
};
// This is glare in the lens, drawn only for a camera that can see the
// front of the assembly. It shares the main depth test, and never
// enters the car's reflection cube or the rear view mirrors.
vertex Glint glareVertex(uint i [[vertex_id]],uint index [[instance_id]],
                         constant View& v [[buffer(1)]],constant float& bloom [[buffer(6)]],
                         depth2d<float> left [[texture(0)]],depth2d<float> right [[texture(1)]]){
    float2 q=float2((i&1u)*2u,(i>>1)*2u)-1.;
    constant float4* row=v.projector+3*index;
    float3 x=row[0].xyz,y=row[1].xyz,z=row[2].xyz;
    float3 at=x*(.436-row[0].w)+y*((index==0?-.061:.061)-row[1].w)+z*(.012-row[2].w);
    float3 relative=v.car.xyz-v.eye.xyz+v.carX.xyz*at.x+v.carY.xyz*at.y+cross(v.carX.xyz,v.carY.xyz)*at.z;
    float dist=length(relative);
    float3 ray=bodyVector(v,-relative/max(.001,dist));
    float high=v.beamScale.w;
    float3 angle=float3(dot(x,ray),dot(y,ray),dot(z,ray));
    float active=v.lights.w*(1.-v.outage[index])*(1.-.94*v.lamps[index]);
    float direct=exp2(-angle.y*angle.y*11.-angle.z*angle.z*47.);
    float upper=ramp(.121,-.015,angle.z);
    active*=bloom*(.178+direct*mix(.19+.545*upper,1.,high))*ramp(.42,.93,angle.x);
    // Even the faint diffraction spikes disappear behind a narrow
    // post when that post blocks the direct path from source to eye.
    float3 sampleAt=angle*dist+float3(.436,index==0?-.061:.061,.012);
    active*=index==0?shaftVisibility(v,left,sampleAt):shaftVisibility(v,right,sampleAt);
    active*=ramp(.36,.88,dist)*ramp(143.,92.,dist);
    float sigma=v.weather.x==4.?.0267:v.weather.x==3.?.0105:v.weather.x==2.?.0084:.00067;
    active*=exp(-sigma*dist);
    if(active<.005||dot(relative,v.forward.xyz)<.18)
        return {float4(2.,2.,.5,1.),q,0.,half3(0.h)};
    float radius=.119+.078*min(dist,17.);
    float3 point=relative+radius*(q.x*normalize(v.right.xyz)+q.y*normalize(v.up.xyz));
    float3 tint=float3(.883,.945,1.);
    if(v.photo.x>0.)tint=unmapColor(tint);
    return {v.clip*float4(point,1.),q,active,half3(tint)};
}
fragment half4 glareFragment(Glint in [[stage_in]]){
    float2 q=in.corner;
    float r=dot(q,q);
    float star=.19*exp2(-q.y*q.y*1215.)+.071*exp2(-q.x*q.x*784.);
    float spread=.55/(1.+r*39.)+.64*exp2(-r*294.)+star;
    float alpha=in.energy*spread*ramp(1.,.04,r);
    return half4(in.tint,half(saturate(alpha)));
}
fragment half4 fallFragment(Fall in [[stage_in]]){
    half2 uv=half2(in.corner);
    half falloff=in.snow>.5h?1.h-smoothstep(.15h,1.h,dot(uv,uv)):
               (1.h-abs(uv.x))*(1.h-uv.y*uv.y);
    return half4(in.color.rgb,in.color.a*max(0.h,falloff));
}
fragment float4 overlayPass(Full in [[stage_in]],texture2d<float> canvas [[texture(0)]]){
    return canvas.sample(image,in.uv);
}
// Bright-pass and separable blur run at one quarter of the scene
// dimensions. Neither pass sees the instruments, menus or text.
fragment half4 glareExtract(Full i [[stage_in]],constant float4& pixel [[buffer(0)]],texture2d<half> color [[texture(0)]]){
    float2 d=pixel.xy;
    half3 col=color.sample(image,i.uv+d).rgb+color.sample(image,i.uv-d).rgb+
        color.sample(image,i.uv+float2(d.x,-d.y)).rgb+color.sample(image,i.uv+float2(-d.x,d.y)).rgb;
    col*=.25h;
    half peak=max(max(col.r,col.g),col.b);
    half shine=smoothstep(.745h,1.h,peak);
    return half4(col*col*shine,1.h);
}
fragment half4 glareBlur(Full i [[stage_in]],constant float4& step [[buffer(0)]],texture2d<half> color [[texture(0)]]){
    half3 col=color.sample(image,i.uv).rgb*.227027h;
    float2 a=step.xy*1.384615,b=step.xy*3.230769;
    col+=(color.sample(image,i.uv+a).rgb+color.sample(image,i.uv-a).rgb)*.316216h;
    col+=(color.sample(image,i.uv+b).rgb+color.sample(image,i.uv-b).rgb)*.070270h;
    return half4(col,1.h);
}
fragment half4 sceneFinish(Full i [[stage_in]],constant float4& grade [[buffer(0)]],
    texture2d<half> color [[texture(0)]],texture2d<half> glow [[texture(1)]]){
    float2 p=i.uv;
    half3 c=color.sample(image,p).rgb;
    if(grade.x>.001){
        float2 t=1./float2(color.get_width(),color.get_height());
        half3 l=color.sample(image,p-float2(t.x,0)).rgb,r=color.sample(image,p+float2(t.x,0)).rgb;
        half3 up=color.sample(image,p-float2(0,t.y)).rgb,down=color.sample(image,p+float2(0,t.y)).rgb;
        half3 lo=min(min(l,r),min(up,down)),hi=max(max(l,r),max(up,down));
        half3 amount=1.h-smoothstep(half3(.09h),half3(.62h),hi-lo);
        half3 unsharp=clamp(c-.25h*(l+r+up+down),half3(-.12h),half3(.12h));
        c+=unsharp*amount*half(grade.x)*1.47h;
    }
    if(grade.z>0.)c+=glow.sample(image,p).rgb*half(grade.z)*(1.h-c*.69h);
    half2 uv=half2(p*2.-1.);
    half q=dot(uv,uv);
    c*=1.h-half(grade.y)*smoothstep(.17h,1.9h,q);
    return half4(saturate(c),1.h);
}
struct Binding {
    packed_float3 p;
    uint code;
    ushort4 patch[4],weight[4];
    uchar4 joints,weights;
    float gain,distance;
};
struct ToolShape {float4 at,x,y,z,extent;};
struct Buckle {
    float4 hood[17],front,back,mode,tires[4];
    float4 plates[102],axles[4],frontEdge[23];
    float4x4 housings[2];
    float4 plateTilt;
    float4 modules[4];
    float4 returns[4];
    ToolShape dies[5];
    float4 flats[6];
    float4 arches[4][9];
    float4 beam[15];
};
// Project the material point against the same finite tools as the patch
// solver. The thin film preserves depth order between adjacent layers.
// Spread out the last millimetres of movement to avoid facets exactly on
// the same plane. For curved tools leave the sagitta of a mesh edge clear.
struct PanelTransform {
    float4x4 pose;
    float4 plane,motion;
};
bool isMoving(uint code,constant Buckle& folds){
    return (uint(folds.plateTilt.z)&(1u<<((code>>11)&31)))!=0;
}
float3 conform(float3 p,float3 q,int group,int kind,constant Buckle& folds,bool loose=false,float3 origin=float3(0.)){
    for(int k=0;k<int(folds.mode.w);++k){
        ToolShape tool=folds.dies[k];
        float3 c=q-tool.at.xyz;
        float3 v=float3(dot(c,tool.x.xyz),dot(c,tool.y.xyz),dot(c,tool.z.xyz));
        float3 delta=abs(v)-tool.extent.xyz;
        if(delta.z>.058||(tool.extent.w!=2.&&max(delta.x,delta.y)>.058))continue;
        float mode=tool.extent.w;
        // The bottom of a ground-mounted tool has no free space under
        // it. Keep a crushed valance on the side until the upper rim.
        float gap=v.z<0.&&tool.z.w>0.?-1.e5:delta.z;
        float3 n=float3(0.,0.,v.z<0.?-1.:1.);
        float3 draw=0.;
        float margin=.00085;
        if(mode==2.){
            float radius=tool.extent.x;
            // The piece carries its own side of the contact. Facing
            // each vertex radially can split a fold straight through
            // the pole when its middle crosses the cylinder axis.
            float2 heading=float2(tool.x.w,tool.y.w);
            if(loose&&group==9){
                // Small parts can tumble entirely around a post. Let
                // them pass on either side, away from the contact.
                float len=length(v.xy);
                heading=len>.0001?v.xy/len:heading;
            }else if(loose){
                float3 d=origin-tool.at.xyz;
                float2 h=float2(dot(d,tool.x.xyz),dot(d,tool.y.xyz));
                if(dot(h,h)>.0001)heading=normalize(h);
            }
            float2 side=float2(-heading.y,heading.x);
            // Select a continuous family of support planes around the
            // incoming hemisphere. A deep fold across the centreline
            // must not flip the face onto the far side of the tool.
            float t=clamp(dot(side,v.xy)/radius,-.852,.852);
            float2 radial=heading*sqrt(1.-t*t)+side*t;
            float d=dot(v.xy,radial)-radius;
            if(d>gap){
                // Allow for the sagitta of a released 80 mm wide fold
                // spanning a 127 mm radius. Fixed parts are corrected
                // by the fibre pass on their deformed edge lengths.
                margin=loose?(group==13||group==2?.0074:.0052):.00265;
                gap=d;n=float3(radial,0.);
                draw=float3(heading,0.);
            }
        }else if(mode!=0.){
            margin=.0046;
            float2 xy=float2(v.x,v.y*mode);
            float2 a=xy+tool.extent.xy-.15;
            if(a.y<=0.&&.90630779*a.x+.42261826*a.y<=0.){
                float len=length(a);
                if(len-.15>gap){
                    gap=len-.15;
                    n=len>1.e-6?float3(a.x,a.y*mode,0.)/len:float3(-1.,0.,0.);
                }
            }
            for(int j=0;j<6;++j){
                float4 plane=folds.flats[j];
                float d=dot(plane.xy,xy)-plane.w;
                if(d>gap){gap=d;n=float3(plane.x,plane.y*mode,0.);}
            }
        }else{
            float2 s=sign(v.xy);
            float2 h=float2(tool.x.w,tool.y.w);
            float t=ramp(-.072,.072,delta.x-delta.y);
            float2 direction=normalize(float2(t,1.-t))*s;
            float d=dot(delta.xy,abs(direction));
            if(d>gap){
                gap=d;n=float3(direction,0.);
                if(!loose&&dot(direction,h)>.32)draw=float3(h,0.);
                margin+=.006*4.*t*(1.-t);
            }
        }
        float backing=0.;
        if(group==14||group==15){
            if(kind!=Plate&&kind!=WheelMetal)backing=.0034;
        }else if(p.x>3.32||p.x<-.665){
            float z=p.x>0.?.444:.747;
            backing=.036*ramp(.376,.286,abs(p.y))*ramp(.16,.085,abs(p.z-z));
        }
        if(group==20)backing=max(backing,.047);
        if(group==18)backing=max(backing,.068);
        if(group==1&&kind!=Chrome){
            float badge=ramp(.055,.042,abs(p.y))*ramp(.060,.039,abs(p.x-3.593));
            backing=max(backing,.0068*badge);
            if(kind==Interior)backing+=.00125;
            if(kind!=Body&&kind!=Interior)backing+=.014;
            if(kind==Body){
                float t=saturate((p.x-2.683)/(.95-.66*p.y*p.y));
                float crest=.438-.07*abs(p.y);
                backing+=.013*ramp(.322,.51,abs(p.y));
                backing+=.050*ramp(crest+.157,.0,t)+.028*ramp(crest+.089,crest-.093,t);
            }
        }
        margin+=backing;
        float free=gap-margin;
        if(free<.006){
            float h=.006*exp(free/.006-1.);
            float3 dir=n+draw*2.7;
            q+=(h-free)/dot(n,dir)*(tool.x.xyz*dir.x+tool.y.xyz*dir.y+tool.z.xyz*dir.z);
        }
    }
    return q;
}
// A loose surface still has neighbours. Project in the moving sheet's
// frame before measuring tension, or a single final projection against a
// pole can stretch a diffuser rib across the entire contact footprint.
float3 heldClear(float3 p,float3 q,uint code,constant Buckle& folds,constant PanelTransform* assembly){
    uint carrier=(code>>11)&31;
    int group=code&255,kind=(code>>16)&255;
    if(!isMoving(code,folds))return conform(p,q,group,kind,folds);
    constant PanelTransform& part=assembly[carrier];
    float3 before=(part.pose*float4(q,1.)).xyz;
    float3 origin=(part.pose*float4(1.38,0.,.75,1.)).xyz;
    float3 after=conform(p,before,group,kind,folds,true,origin);
    return q+(float4(after-before,0.)*part.pose).xyz;
}
// The displacement and marks are gathered only once. The eye, reflection,
// depth and shadow draws all use the same material points for this pose.
kernel void deformSkin(device const Binding* input [[buffer(0)]],device const Source* src [[buffer(1)]],
                       device Joint* result [[buffer(2)]],constant Buckle& folds [[buffer(3)]],
                       device const Imprint* imprints [[buffer(4)]],
                       constant PanelTransform* assembly [[buffer(7)]],
                       uint i [[thread_position_in_grid]]){
    const Binding b=input[i];
    float4 coarse=0;
    for(int k=0;k<4;k++){
        Source node=src[b.joints[k]];
        coarse+=node.displacement*(float(b.weights[k])/255.);
    }
    float4 delta=0,stamp=0,track=0;
    float second=0;
    if(folds.mode.x>.5){
        for(int block=0;block<4;block++)for(int k=0;k<4;k++){
            Source a=src[b.patch[block][k]];
            float w=float(b.weight[block][k])/65535.;
            delta+=w*a.displacement;
            stamp+=w*a.scratch;
            track+=w*a.track;
            second+=w*dot(a.displacement.xyz,a.displacement.xyz);
        }
    }
    uint carrier=(b.code>>11)&31;
    bool loose=isMoving(b.code,folds);
    float release=loose?assembly[carrier].motion.x:0.;
    float3 carried=delta.xyz;
    float spread=sqrt(max(0.,second-dot(delta.xyz,delta.xyz)))*b.gain;
    delta*=b.gain;stamp*=b.gain;
    float3 p=b.p,d=delta.xyz+coarse.xyz;
    int group=b.code&255,kind=(b.code>>16)&255;
    float side=p.y<0.?-1.:1.;
    int j=side<0.?1:0;
    float ay=abs(p.y);
    if(group==4&&folds.housings[j][3].w>.5){
        float3 position=(folds.housings[j]*float4(p,1.)).xyz;
        result[i]=Joint{float4(position-p,delta.w),float4(stamp.x,1.,0.,0.)};
        return;
    }
    float amount=length(d),dent=ramp(.009,.17,amount);
    float peel=folds.front[j],lamp=folds.front[j+2],tail=folds.back[j];
    if((group==14||group==15)&&folds.mode.x>.5){
        float s=25.+p.y*(50./.518);
        int lo=clamp(int(s),0,49),k=(group-14)*51+lo;
        float4 a=folds.plates[k],z=folds.plates[k+1];
        float3 mid=mix(a.xyz,z.xyz,s-float(lo));
        float2 n=mix(float2(cos(a.w),sin(a.w)),float2(cos(z.w),sin(z.w)),s-float(lo));
        n*=rsqrt(max(.001,dot(n,n)));
        float pitch=group==14?.207:.275;
        float2 pivot=group==14?float2(3.738,.444):float2(-.893,.747);
        float2 old=p.xz-pivot-float2(cos(pitch),-sin(pitch))*(group==14?.0118:-.0118);
        float thickness=dot(old,float2(cos(pitch),-sin(pitch)));
        float height=dot(old,float2(sin(pitch),cos(pitch)));
        float angle=folds.plateTilt[group-14];
        // Parallel generators preserve each row of the folded sheet.
        d.xy=mid.xy+thickness*cos(angle)*n+float2(height*sin(angle),0.)-p.xy;
        d.z=mid.z+height*cos(angle)-thickness*sin(angle)-p.z;
    }else if(group==1&&folds.mode.x>.5){
        float band=clamp(8.+p.y/.087,0.,16.);
        int ix=min(15,int(band));
        float4 mode=mix(folds.hood[ix],folds.hood[ix+1],band-float(ix));
        float t=saturate((p.x-2.683)/(.95-.66*p.y*p.y));
        float peak=.438-.07*ay;
        float crease=t<peak?t/peak:(1.-t)/(1.-peak);
        // Keep the edge on the contact surface, then gather excess length
        // into the rib and a narrow return at the latch.
        float shift=ramp(.004,.06,mode.x);
        // Keep the rear seam on the cowl, including when one side of it
        // is driven back. Blend into the strip solution towards the latch.
        d.x=mix(d.x,-mode.x*t*(.22+.78*t),shift*.59*ramp(.194,.771,t));
        d.z+=mode.y*crease;
        d.z+=mode.y*.175*crease*ramp(.055,.269,-d.x);
        float pinched=ramp(.49,.89,mode.x/(.95-.66*p.y*p.y));
        d.x-=pinched*.044*ramp(.11,.34,t)*ramp(peak+.118,peak-.093,t);
        d.y=mix(d.y,.058*tanh(10.*d.y),pinched);
        d.y*=1.-.48*shift;
        float fold=.48-abs(t-.742-.085*ay);
        float pleat=mode.y*(.052*sin(11.*p.y+6.*t)-.08*abs(sin(t*4.3+p.y*.54)));
        d.z+=pleat*ramp(.00,.38,t)*(.24+.76*t)-.029*shift*ramp(.36,.48,fold);
        float kink=abs(t-peak-.037*sin(15.*p.y+.6));
        d.z+=shift*(.031*ramp(.098,0.,kink)-.023*ramp(.15,.024,abs(kink-.062)));
        float crushed=shift*ramp(.74,.97,t);
        d.z+=crushed*(.013*sin(23.*p.y+11.*t)-.015*abs(sin(29.*p.y-5.*t)));
        d.y+=crushed*.009*sin(18.*p.y+12.*t);
        float lip=ramp(.768,.989,t);
        delta.w*=lip;
        if(kind!=Body&&kind!=Chrome)d.z-=.002*shift;
    }else if(group==16){
        // Carry the moulded liner on the flange of the wheel opening.
        // A strip folds back on itself when its two ends come together.
        bool front=p.x>1.47;
        int wheel=j+(front?0:2);
        float4 hub=folds.tires[wheel];
        float signX=front?1.:-1.;
        float end=signX*(p.x-(front?2.875:0.));
        float2 offset=float2(end,p.z-.337);
        // The spokes of the inner splash shield meet at x=0 below
        // the axle. atan2(0,0) is undefined on fast-math GPU targets.
        float a=atan2(max(.00001,offset.y),offset.x)*2.546479;
        int k=min(7,int(a));
        float4 first=folds.arches[wheel][k],last=folds.arches[wheel][k+1];
        float4 clip=mix(first,last,a-float(k));
        float inner=ramp(.89,.508,ay);
        float bow=ramp(.04,.17,length(last.xyz-first.xyz));
        float relief=sin(23.*a+sin(11.*p.y)+2.6*p.z)*(.012+.014*inner);
        float3 radial=normalize(float3(signX*end,.001,p.z-.337));
        float3 bend=clip.xyz+bow*relief*radial;
        bend.y+=side*inner*ramp(.079,.332,-clip.y*side)*.24;
        bend.z-=inner*bow*.036;
        float flange=ramp(.21,.396,length(offset));
        d=mix(.59*d,bend,flange);
        if(hub.w>.001){
            float3 r=p+d-hub.xyz;
            float3 axis=folds.axles[wheel].xyz;
            float u=dot(axis,r);
            float3 plane=r-axis*u;
            float len=length(plane);
            float reach=(hub.w+.022)*ramp(.155,.103,abs(u));
            if(len>.1&&len<reach)d+=plane*(reach/len-1.)*flange;
        }
        stamp.z=max(stamp.z,clip.w);
    }else if(group==17){
        d.y-=side*.054*ramp(.012,.067,amount)*ramp(.44,.627,ay);
        d.z+=.012*ramp(.002,.06,amount);
    }else if(group==20||group==19){
        float band=clamp(8.+p.y/.087,0.,16.);
        int ix=min(15,int(band));
        float pull=mix(folds.hood[ix].x,folds.hood[ix+1].x,band-float(ix));
        float deep=ramp(.009,.186,max(pull,amount));
        float nose=ramp(2.656,2.975,p.x);
        d.z=mix(d.z,min(d.z,p.z*.06-(group==20?.132:.157)),nose*deep*ramp(.474,.704,p.z));
        if(group==19){
            float crush=ramp(2.96,3.396,p.x)*deep;
            d.x-=.206*crush;
            d.y-=side*.097*crush;
            d.z-=.068*deep*nose*ramp(.621,.736,p.z);
            d.x-=.097*deep*ramp(2.708,2.966,p.x);
        }
        if(group==20)d.x-=.042*deep;
        if(group==19)d.z-=.022*deep*ramp(2.64,2.52,p.x);
    }else if(group==21){
        float b=clamp(8.+p.y/.087,0.,16.);
        int ix=min(15,int(b));
        float pull=mix(folds.hood[ix].x,folds.hood[ix+1].x,b-float(ix));
        float drop=max(pull,amount);
        d.z-=.069*ramp(2.60,2.97,p.x)*ramp(.08,.292,drop);
        d.x-=.234*ramp(2.63,2.946,p.x)*ramp(.18,.514,drop);
    }else if(group==12){
        // The moulded tub is below the striker and the two longitudinal
        // crush boxes. Its upper lip collapses down with those boxes.
        float band=clamp(8.+p.y/.087,0.,16.);
        int ix=min(15,int(band));
        float shortening=mix(folds.hood[ix].x,folds.hood[ix+1].x,band-float(ix));
        float t=ramp(2.49,3.55,p.x);
        float force=ramp(.004,.142,max(shortening,amount));
        d.x=mix(d.x,min(-shortening*t-.023*t,d.x),force);
        d.z=mix(d.z,min(d.z,-.138*t-.038),force);
        d.y*=1.-.52*force;
    }else if(group==2||group==11){
        float3 unrolled=d;
        // Interrupted flanges and wrinkling at the stretched ends of the
        // fascia. The local coordinates are material coordinates.
        float ripple=sin(21.*p.y+11.*p.z+12.*p.x+sin(9.*p.z));
        d.x+=dent*(.002*ripple-.007*ramp(.494,.28,p.z));
        d.y+=side*dent*.003*sin(24.*p.z+p.x*5.);
        d.z+=dent*.004*ripple;
        if(folds.mode.x>.5&&p.x>2.91&&p.z<.67){
            float s=clamp(11.+p.y/.075,0.,22.);
            int k=min(21,int(s));
            float4 section=mix(folds.frontEdge[k],folds.frontEdge[k+1],s-float(k));
            float2 edge=mix(section.xy,section.zw,ramp(.231,.452,p.z));
            float shrink=ramp(.004,.099,-edge.y);
            float lip=ramp(.586,.858,ay);
            float support=edge.x+edge.y;
            if(group==11){
                // Undertray hinge runs behind the lowest fasteners. The
                // grille buckles and recedes between its outer fasteners.
                float tray=ramp(.228,.177,p.z);
                float grill=1.-tray;
                float theta=24.*p.y+17.*p.x+sin(87.*p.z+3.*p.y);
                float fold=abs(sin(theta));
                float backing=.047+.021*fold+.053*tray;
                float travel=p.x-edge.x;
                float limit=support-backing+min(0.,travel+.046)*.52;
                d.x=mix(d.x,min(d.x,limit-p.x),shrink);
                d.y-=side*shrink*lip*tray*.091;
                d.z+=shrink*(tray*(.038+.013*fold)+grill*.014*(fold-.49));
            }else{
                float depth=p.x-edge.x;
                float face=ramp(-.13,-.028,depth)*ramp(.658,.494,p.z)*ramp(.859,.61,ay);
                float seal=mix(.006,-.007,ramp(.487,.657,p.z));
                d.x=mix(d.x,min(d.x,support-p.x+seal+.35*min(.0,depth)),shrink*face);
                // The thin central beam cover creases at the tow-eye
                // recess and along the upper edge of the air inlet.
                float bend=abs(p.z-.357+.034*cos(9.*p.y)-.08*p.y);
                d.x-=shrink*(.012*ramp(.043,0.,bend)+.013*ramp(.011,.0,abs(bend-.021)))*ramp(.72,.24,ay);
            }
        }
        if(group==2&&p.z>.59){
            float arch=lamp*ramp(2.788,3.265,p.x)*ramp(.592,.78,p.z);
            d.z+=arch*(.066+.026*sin(p.x*24.+p.y*7.));
            d.y+=side*arch*(.039+.028*sin(29.*p.z));
            d.x-=arch*.058;
        }
        // Free end of the bumper. The lower and upper tabs close by
        // different amounts in an offset hit. Rotate the developed strip
        // around the measured inner edge instead of stretching it across
        // the casing. Let the tyre support it once it reaches the tread.
        if(peel>.002&&ay>.545&&p.x>3.055&&p.z<.636){
            float t=ramp(.205,.497,p.z);
            float4 pin=mix(folds.returns[j*2],folds.returns[j*2+1],t);
            float3 relative=float3(p.x-pin.w,ay-.6,0.);
            float arm=length(relative.xy);
            float active=ramp(.545,.716,ay)*ramp(3.055,3.236,p.x)*ramp(.636,.497,p.z);
            float open=ramp(.09,.86,peel);
            float a=peel*(.67-.173*t+.11*sin(16.*p.z+.78)+.069*sin(33.*arm));
            float2 q=float2(dot(relative.xy,float2(cos(a),sin(a))),dot(relative.xy,float2(-sin(a),cos(a))));
            float3 tip=float3(pin.w+q.x,side*(.6+q.y),p.z)+pin.xyz;
            float4 tyre=folds.tires[j];
            float z=p.z-tyre.z;
            float radius=tyre.w+.015;
            float lead=tyre.x+min(radius-folds.axles[j].w,sqrt(max(.0,radius*radius-z*z)));
            float coverage=ramp(.611,.735,abs(tip.y))*ramp(.971,.852,abs(tip.y));
            if(tyre.w>.01)tip.x+=coverage*max(0.,lead-tip.x);
            // Return flange and diagonal stress whitening along the hinge.
            float wave=sin(31.*p.z+19.*arm+sin(54.*arm));
            float narrow=ramp(.05,0.,abs(arm-.236+.13*(p.z-.35)));
            float unlatched=ramp(.05,.42,arm);
            tip.x+=peel*(.023*narrow+.014*wave-.021)*unlatched;
            tip.y+=side*peel*(.019*wave+.077*(1.-t)+.015)*unlatched;
            tip.z-=peel*(.035+.014*wave+.021*narrow)*unlatched;
            // The loosened return is still connected to its clips. When
            // the entire corner travels sideways it carries the strip.
            float twist=1.-ramp(.042,.23,abs(unrolled.y));
            d=mix(d,tip-p,active*(.225*peel+.743*open)*twist);
        }
        if(group==11)d=mix(unrolled,d,ramp(2.91,3.302,p.x)*ramp(.664,.562,p.z));
    }else if(group==9||group==10){
        // The reflector, light strip and cover travel together. The
        // unresolved swing about the last bracket has its own inertia.
        bool front=group==9;
        float4 mounts=folds.modules[j+(front?0:2)];
        float flange=ramp(front?.482:.406,front?.79:.774,ay);
        float bend=ramp(.086,.861,mounts.w);
        float arm=(front?.305:.375)*flange;
        float open=mounts.x;
        d.y+=side*arm*sin(open*.68);
        d.x-=(front?1.:-1.)*arm*(1.-cos(open*.68));
        d.z-=arm*sin(open*.58);
        float crease=abs(sin(29.*p.y+4.*p.x+sin(76.*p.z)));
        float surface=(kind==Cover||kind==Chrome)?.009:0.;
        d.x-=(front?1.:-1.)*(mounts.y*(.004+.009*flange)+surface*bend*crease);
        d.z-=mounts.y*(.001+.008*flange)+bend*(surface+.008)*(crease-.45);
        d.y+=side*mounts.y*.009;
        d.y-=side*surface*bend*abs(sin(124.*p.x+22.*p.y));
    }else if(group==13){
        float torn=tail*ramp(.44,.8,ay)*ramp(-.39,-.758,p.x)*ramp(.661,.512,p.z);
        d.y+=side*torn*.103;d.z-=torn*.076;d.x+=torn*.141;
    }else if(group==4){
        float hinge=folds.back[j+2]*ramp(.866,.989,ay);
        d.x-=.119*hinge;d.z-=.067*hinge;d.y-=side*.039*hinge;
    }
    if(group==18||group==20){
        // The plastic airbox and the lock carrier fold behind the
        // reinforcing beam. Sample its actual moving centreline to keep
        // the inlet, reservoir and their hoses under the front flange.
        float u=clamp(7.+(p.y+.6*d.y)*(7./.681),0.,14.);
        int k=min(13,int(u));
        float4 edge=mix(folds.beam[k],folds.beam[k+1],u-float(k));
        float pinch=ramp(.015,.117,edge.w);
        float gap=edge.x-p.x-d.x;
        float cover=group==18?.068:.052;
        float below=group==18?1.:ramp(.132,.043,p.z+d.z-edge.z);
        float excess=cover-gap;
        float fold=.5*(excess+sqrt(excess*excess+.000129));
        d.x-=pinch*below*fold;
    }
    bool handle=group==3&&kind==Trim&&ay>.853&&p.z>.81&&p.z<.91;
    if((kind==Body||handle)&&group!=1&&group!=11){
        // Compressive folds form along the boundary of the loaded patch.
        float seams=stamp.y;
        float ridge=1.-abs(2.*fract(2.41*p.x+2.17*p.y+3.82*p.z+.19*sin(14.*p.x-4.*p.z)) - 1.);
        float edge=ramp(.003,.051,amount)*ramp(.33,.096,amount)*(.52+seams);
        float shift=(ridge*ridge-.276)*edge*(group==3?.012:.006);
        // Folds arise on the shoulder of a dent, where neighbouring
        // material points have moved by different amounts. A panel
        // translating as one piece should retain its original curvature.
        float strain=ramp(.005,.046,spread)*ramp(.0004,.027,amount);
        float lateral=p.x-1.42;
        float around=abs(lateral)>1.65?p.y:p.x;
        float chord=1.-abs(2.*fract(4.4*around+3.1*p.z+.19*sin(9.*around+2.*p.z)+.037*sin(16.*p.z)) - 1.);
        float wave=1.-abs(2.*fract(1.7*around-5.3*p.z+.16*sin(22.*p.z-4.*around)) - 1.);
        float wrinkle=.023*(chord*chord-.32)-.018*(wave*wave-.32);
        float narrow=ramp(.004,.19,track.w)*ramp(.6,.81,ay);
        float axis=p.x-track.z/max(.001,track.w);
        float diagonal=abs(abs(axis)-.146-.18*abs(p.z-.681)+.015*sin(p.z*18.));
        wrinkle+=narrow*(.033*ramp(.067,0.,diagonal)-.019*ramp(.043,0.,abs(diagonal-.049)));
        shift+=strain*(1.-.66*stamp.x)*wrinkle;
        d.y+=side*shift*ramp(.55,.88,ay);
        d.x+=shift*sign(p.x-1.42)*ramp(1.47,2.1,abs(p.x-1.42));
        d.z+=.29*shift;
        if(handle){
            // The flush pull follows the crease of its supporting door.
            // Its proud lip and the rear pivot unload a little as it folds.
            float pivot=ramp(.025,.19,p.x-(p.x>.75?1.26:.25));
            d.y+=side*dent*(.009+.009*pivot);
            d.z-=dent*.005*pivot;
        }
    }
    if(loose&&group!=14&&group!=15&&group!=1&&group!=22){
        // The bent carrier now has its own six rigid modes. Fade out
        // unresolved clip swing and displacement from the old wheel well.
        float relax=group==9||group==10||group==11||group==13?.97:.82;
        d=mix(d,carried,release*relax);
    }
    if(!loose&&(p.x>3.03||p.x<-.153)&&ay>.43&&p.z<.74&&amount>.002&&group!=16){
        // A torn skin must wrap the tyre, not go through the tread.
        int which=j+(p.x<0.?2:0);
        float4 hub=folds.tires[which];
        float3 q=p+d-hub.xyz;
        float3 axis=folds.axles[which].xyz;
        float lateral=dot(q,axis);
        float3 radial=q-axis*lateral;
        float forward=p.x>0.?1.:-1.;
        float clear=kind==Body?.018:kind==Grill?-.008:.003;
        float radialRatio=length(radial)/max(.001,hub.w+clear);
        float faceRatio=forward*q.x/max(.001,hub.w+clear-folds.axles[which].w);
        float across=abs(lateral)/(.119+clear);
        // The soft shoulder and the detached lip bridge the tyre's edge.
        // Taper the envelope inboard instead of creasing a rectangle at
        // the abrupt change from the tread to a compressed front face.
        float collar=max(radialRatio,faceRatio);
        float span=.267;
        float fillet=max(collar,across)+.25*span*pow(max(0.,1.-abs(collar-across)/span),2.);
        float softness=.122;
        if(hub.w>.01&&fillet<1.+softness){
            float push=max(0.,1.-fillet)+.25*softness*pow(max(0.,1.-abs(1.-fillet)/softness),2.);
            d+=q*(push/max(.16,fillet));
        }
    }
    // Interpolate the witness marks in material coordinates. The sheet
    // tangent to the pin bends around it. The imprint then follows the
    // springback of that piece, even after the pin is no longer nearby.
    if(track.w>.018&&group!=14&&group!=15&&group!=16&&(b.code>>24)==0){
        float4 press=0.;
        float3 axis=0.,face=0.;
        for(int block=0;block<4;block++)for(int k=0;k<4;k++){
            uint j=b.patch[block][k];
            if(src[j].track.w>0.){
                Imprint h=imprints[j];
                float w=float(b.weight[block][k])/65535.;
                press+=w*h.center;
                axis+=w*h.axis.xyz;face+=w*h.normal.xyz;
            }
        }
        float3 tangent=cross(axis,face);
        if(dot(tangent,tangent)>1.e-10&&press.w>.01){
            tangent=normalize(tangent);
            float3 n=normalize(cross(tangent,axis));
            float3 u=p+d-press.xyz/press.w;
            float across=dot(u,tangent);
            float t=clamp(across/.127,-.87,.87);
            float3 normal=n*sqrt(1.-t*t)+tangent*t;
            float bend=clamp(.127-dot(u,normal),0.,.071);
            float plastic=group==11||group==13?.53:group==3?.96:.81;
            float retained=ramp(.018,.58,press.w)*plastic*ramp(.28,.155,abs(across));
            d+=retained*bend*normal;
        }
    }
    if(folds.mode.w>0.&&kind!=Plate&&(!loose||(group!=14&&group!=15))){
        float3 pushed=heldClear(p,p+d,b.code,folds,assembly)-p;
        if(!loose&&group==1&&ay>.32){
            // A lateral intrusion rolls the free edge back on itself.
            // Convert the arrested transverse travel into a rising lip.
            float arrest=max(0.,-side*(pushed.y-d.y));
            float returnLip=(.059*ramp(.418,.752,ay)+.052*ramp(.596,.778,ay))*ramp(.01,.109,-side*pushed.y);
            pushed.z+=.087*log(1.+9.*arrest)*ramp(.32,.54,ay)+returnLip*ramp(3.13,2.77,p.x);
        }
        d=pushed;
    }
    Joint out;
    out.displacement=float4(d,saturate(delta.w+coarse.w));
    out.scratch=float4(stamp.x,stamp.y,as_type<float>(half2(track.xy)),stamp.w-4.*stamp.z);
    result[i]=out;
}
struct Fibre {uint next;float slack;};
// A chord of a curved surface lies inside it. Clear the complete segment
// on the final pass, including the long, low-density edges inside the
// lining. Welded shading splits share a row of neighbours and thus the
// same correction. Both ends are read from the previous complete pass.
float3 clearSpans(float3 p,uint2 list,device const Binding* input,device const float4* previous,
                  device const Fibre* edge,constant Buckle& folds){
    for(int k=0;k<int(folds.mode.w);++k){
        ToolShape tool=folds.dies[k];
        float3 c=p-tool.at.xyz;
        if(abs(dot(c,tool.z.xyz))>tool.extent.z+.003)continue;
        float2 v=float2(dot(c,tool.x.xyz),dot(c,tool.y.xyz));
        float mode=tool.extent.w;
        float2 delta=abs(v)-tool.extent.xy;
        if(max(delta.x,delta.y)>.16)continue;
        if(mode!=0.){
            float radius=mode==2.?tool.extent.x:.15;
            float2 u=v;
            if(mode!=2.)u+=(tool.extent.xy-.15)*float2(1.,mode);
            if(dot(u,u)>(radius+.147)*(radius+.147))continue;
            float reach=radius+(mode==2.?.0012:.005);
            float minimum=reach*reach;
            for(uint j=list.x;j<list.x+list.y;++j){
                uint index=edge[j].next;
                float3 d=float3(input[index].p)+previous[index].xyz-p;
                float2 r=float2(dot(d,tool.x.xyz),dot(d,tool.y.xyz));
                float t=saturate(-dot(u,r)/max(1.e-12,dot(r,r)));
                float2 q=u+t*r;
                if(mode!=2.&&(mode*q.y>.05||.90630779*q.x+.42261826*q.y*mode>.05))continue;
                minimum=min(minimum,dot(q,q));
            }
            p+=(u.x*tool.x.xyz+u.y*tool.y.xyz)*min(.32,reach*rsqrt(max(minimum,1e-8))-1.);
        }else if(min(delta.x,delta.y)>-.157){
            float2 s=sign(v);
            float shift=0.;
            for(uint j=list.x;j<list.x+list.y;++j){
                uint index=edge[j].next;
                float3 d=float3(input[index].p)+previous[index].xyz-p;
                float2 r=float2(dot(d,tool.x.xyz),dot(d,tool.y.xyz))*s;
                if(abs(r.x-r.y)<1.e-8)continue;
                float t=saturate((delta.y-delta.x)/(r.x-r.y));
                float2 q=delta+t*r;
                shift=max(shift,.0008-max(q.x,q.y));
            }
            p+=shift*(tool.x.xyz*s.x+tool.y.xyz*s.y);
        }
    }
    return p;
}
// The support network is much coarser than the sheet. Project tensile
// outliers along the welded render mesh. Short or compressed edges keep
// their creases. Jacobi pairs reuse the normal buffer before normals exist.
kernel void relieveStretch(device const Binding* input [[buffer(0)]],device Joint* skin [[buffer(1)]],
                           device float4* temporary [[buffer(2)]],device const uint2* row [[buffer(3)]],
                           device const Fibre* edge [[buffer(4)]],constant uint& phase [[buffer(5)]],
                           constant Buckle& folds [[buffer(6)]],
                           constant PanelTransform* assembly [[buffer(7)]],
                           uint i [[thread_position_in_grid]]){
    bool back=(phase&1)!=0;
    float4 d=back?temporary[i]:skin[i].displacement;
    uint2 list=row[i];
    uint spans=list.y>>16;
    list.y&=65535;
    if(dot(d.xyz,d.xyz)>.000001&&list.y>0){
        float3 p=float3(input[i].p)+d.xyz,move=0.;
        float sum=0.;
        bool skinFold=(input[i].code&0xff00ff)==0x10001&&!(phase&256);
        float3 bend=0.;
        float weight=0.;
        uint extra=phase<3?spans:0;
        for(uint k=list.x;k<list.x+list.y+extra;++k){
            Fibre f=edge[k];
            uint j=f.next;
            float3 q=float3(input[j].p)+(back?temporary[j].xyz:skin[j].displacement.xyz);
            float3 r=q-p;
            float l=dot(r,r);
            if(skinFold&&k<list.x+list.y){
                float w=1./max(.009,f.slack);
                bend+=w*(r+float3(input[i].p)-float3(input[j].p));
                weight+=w;
            }
            if(l>f.slack*f.slack){
                float len=sqrt(l),excess=len-f.slack;
                move+=r*((excess*excess)/len);
                sum+=excess;
            }
        }
        if((phase&256)&&!isMoving(input[i].code,folds)){
            float3 q=clearSpans(p,list,input,temporary,edge,folds);
            if(dot(q-p,q-p)>1e-12){
                d.xyz+=q-p;sum=0.;
            }
        }
        if(sum>0.||weight>0.){
            if(weight>0.){
                float x=input[i].p.x;
                float rolling=.63*ramp(.002,.028,abs(d.y))*ramp(2.536,2.592,x);
                float curl=.72*ramp(2.708,2.781,x)*ramp(3.579,3.456,x)*ramp(.002,.118,length(d.xyz));
                d.xyz+=bend*(max(rolling,curl)/weight);
            }
            if(sum>0.)d.xyz+=move*(.51/sum);
            if(folds.mode.w>0.){
                float3 old=input[i].p;
                uint code=input[i].code;
                d.xyz=heldClear(old,old+d.xyz,code,folds,assembly)-old;
            }
        }
    }
    if(back)skin[i].displacement=d;
    else temporary[i]=d;
}
struct ClothMotion {
    float4 age[7];
    float intrusion[2][21];
    float2 padding;
};
struct ClothPin {
    float4 a,b,c,d;
    packed_float3 offset;
    uint piece;
    uint4 adjacent;
};
// The flat pattern supplies fixed coefficients along the channels and
// seams. Age, inflation and all 42 window displacements are live samples.
kernel void inflateFabric(device const ClothPin* pins [[buffer(0)]],device const Vertex* pattern [[buffer(1)]],
                          device Vertex* cloth [[buffer(2)]],constant ClothMotion& motion [[buffer(3)]],
                          uint i [[thread_position_in_grid]]){
    ClothPin p=pins[i];
    float4 m=motion.age[p.piece];
    if(m.x<=0.)return;
    float3 pos;
    if(p.piece<2){
        uint k=uint(p.d.x);
        float dent=mix(motion.intrusion[p.piece][k],motion.intrusion[p.piece][k+1],p.d.x-float(k));
        float hand=p.piece==0?1.:-1.;
        float t=m.y*p.a.z;
        float w=.0023+(.014+.048*m.x-.005*m.z)*p.a.w;
        float fold=(.0011+.0033*(1.-m.x))*p.b.x+m.z*p.b.y;
        float z=mix(p.b.z,p.b.w-.038*m.z,t)+p.c.x*t*t+m.z*(p.c.y+p.c.z*t*t)*t;
        float y=p.c.w+.15*t-dent*(.56+.48*t)-.012*m.w+fold*(.7+m.z*.67);
        float x=p.a.x+m.z*p.a.y;
        float h=z-.96;
        float inside=.773-.275*h-.235*h*h-.059*(x-1.397)*(x-1.397);
        inside-=.038*ramp(.172,.05,abs(x-1.095))+dent*(.82+.319*t);
        float excess=y+w-inside;
        y-=.5*(excess+sqrt(excess*excess+.0001));
        pos=float3(x,hand*(y+p.d.y*w),z);
    }else{
        pos=p.d.xyz+m.x*(p.a.xyz+m.y*(p.b.xyz+m.y*p.c.xyz));
        pos.z-=p.a.w*m.y;
    }
    Vertex point=pattern[i];
    point.p=pos+float3(p.offset);
    cloth[i]=point;
}
kernel void weaveNormals(device const ClothPin* pins [[buffer(0)]],
                         device Vertex* cloth [[buffer(2)]],constant ClothMotion& motion [[buffer(3)]],
                         uint i [[thread_position_in_grid]]){
    if(motion.age[pins[i].piece].x<=0.)return;
    uint4 q=pins[i].adjacent;
    if(q.x==q.y)return;
    float3 a=float3(cloth[q.y].p)-float3(cloth[q.x].p);
    float3 b=float3(cloth[q.w].p)-float3(cloth[q.z].p);
    float3 n=cross(a,b);
    cloth[i].n=dot(n,n)>1.e-20?normalize(n):float3(0.,0.,1.);
}
struct Fan {packed_float3 normal;uint start,count;};
kernel void foldNormals(device const Binding* input [[buffer(0)]],device const Joint* skin [[buffer(1)]],
                        device const Fan* fan [[buffer(2)]],device const uint2* edges [[buffer(3)]],
                        device float4* output [[buffer(4)]],uint i [[thread_position_in_grid]]){
    float3 d=skin[i].displacement.xyz;
    float3 u=fan[i].normal;
    float tension=0.;
    if(dot(d,d)>1.e-10){
        float3 p=input[i].p,r=0.,s=0.;
        uint end=fan[i].start+fan[i].count;
        for(uint k=fan[i].start;k<end;k++){
            uint2 pair=edges[k];
            float3 a=float3(input[pair.x].p)-p,b=float3(input[pair.y].p)-p;
            float3 n=cross(a,b);
            float w=dot(n,u)<0.?-1.:1.;
            r+=w*n;
            float3 deformed=a+skin[pair.x].displacement.xyz-d;
            s+=w*cross(deformed,b+skin[pair.y].displacement.xyz-d);
            float l=dot(a,a);
            // Crack paint only when the surface actually stretches.
            // Suppress tiny sliver edges in the imported bodywork.
            tension=max(tension,(dot(deformed,deformed)-l)/max(8.e-5,l));
        }
        float r2=dot(r,r),s2=dot(s,s);
        if(min(r2,s2)>1.e-22){
            r*=rsqrt(r2);s*=rsqrt(s2);
            float3 axis=cross(r,s);
            float c=dot(r,s);
            float3 rotated=c<-.995?-u:u+cross(axis,u)+cross(axis,cross(axis,u))/(1.+c);
            u=mix(u,rotated,ramp(.00005,.002,length(d)));
        }
    }
    // Keep material strain and local dent depth separate from the
    // carrier motion applied later. Swinging a door cannot scuff it.
    output[i]=float4(u,as_type<float>(half2(saturate(sqrt(1.+tension)-1.),length(d))));
}

struct Hem {
    uint target,a,b,c;
    packed_float3 weights,normal;
};
float3 followSheet(float3 u,float3 n,float3 direction){
    float3 spin=cross(n,direction);
    float c=dot(n,direction);
    return c<-.995?-u:u+cross(spin,u)+cross(spin,cross(spin,u))/(1.+c);
}
// All three sources are on the outside panel. No destination is read by
// another thread in this pass. Transport the thickness with the moving
// normal instead of adding it along the undeformed car's vertical axis.
kernel void bondPressing(device const Binding* input [[buffer(0)]],device Joint* skin [[buffer(1)]],
                         device const Fan* fan [[buffer(2)]],device const Hem* hem [[buffer(3)]],
                         device float4* normals [[buffer(4)]],constant Buckle& folds [[buffer(5)]],
                         uint k [[thread_position_in_grid]]){
    Hem e=hem[k];
    uint i=e.target;
    float3 b=e.weights,n=e.normal;
    float3 dis=skin[e.a].displacement.xyz*b.x+skin[e.b].displacement.xyz*b.y+skin[e.c].displacement.xyz*b.z;
    float shift=length(dis);
    if(shift<1.e-6)return;
    float3 d=normals[e.a].xyz*b.x+normals[e.b].xyz*b.y+normals[e.c].xyz*b.z;
    float len=length(d);
    d=len<.01?n:d/len;
    float3 p=input[i].p;
    float invert=ramp(.31,.47,abs(p.y))*ramp(.18,.115,shift)*ramp(2.94,3.126,p.x);
    if(invert>0.){
        d.z=mix(d.z,max(d.z,.81),invert);
        d=dot(d,d)>.0001?normalize(d):n;
    }
    float3 anchor=float3(input[e.a].p)*b.x+float3(input[e.b].p)*b.y+float3(input[e.c].p)*b.z;
    float3 delta=followSheet(p-anchor,n,d);
    int kind=(input[i].code>>16)&255;
    float load=ramp(.00008,.004,shift);
    // Keep a small gap between the two sheets at pinched-off flanges.
    // The stamped recesses flatten on the inside of a tight radius.
    float deep=ramp(.012,.153,shift);
    float gap=dot(delta,d);
    if(kind==Interior){
        float side=min(-.0014-.0057*deep-.003*ramp(.37,.95,abs(d.y)),gap*(1.-.67*deep));
        side=mix(side,min(side,-.007),invert);
        delta+=d*(side-gap)*load;
    }else if(kind==Chrome){
        delta+=d*(.0011+.0030*deep)*load;
    }else if(p.x<2.755){
        delta-=d*(.006*load+.012*deep);
    }
    float3 q=anchor+dis+delta;
    if(folds.mode.w>0.&&!(uint(folds.plateTilt.z)&32u))q=conform(p,q,1,kind,folds);
    skin[i].displacement.xyz=q-p;
    normals[i].xyz=followSheet(fan[i].normal,n,d);
}

struct GasSpring {uint first,count,upper,lower;};
kernel void fitSprings(device const Binding* input [[buffer(0)]],device Joint* skin [[buffer(1)]],
                       device const Fan* fan [[buffer(2)]],constant GasSpring* springs [[buffer(3)]],
                       device float4* normals [[buffer(4)]],constant Buckle& folds [[buffer(5)]],
                       uint2 ix [[thread_position_in_grid]]){
    GasSpring arm=springs[ix.y];
    if(ix.x>=arm.count)return;
    uint i=arm.first+ix.x;
    float3 a=input[arm.upper].p,b=input[arm.lower].p;
    float3 top=a+skin[arm.upper].displacement.xyz;
    float3 foot=b+skin[arm.lower].displacement.xyz;
    float3 p=input[i].p,axis=normalize(b-a);
    float rest=length(b-a),span=length(foot-top);
    float3 dir=span<1.e-6?axis:(foot-top)/span;
    float axial=dot(p-a,axis);
    float3 radial=p-a-axis*axial;
    // The thin shaft slides in the barrel. Only end shortening beyond
    // the available stroke bends the barrel. Both eyes stay on the studs.
    float stroke=max(.404,span);
    float slip=saturate((axial-.363)/(rest-.388));
    float station=axial+slip*(stroke-rest);
    float t=station/stroke;
    float bend=min(.162,.44*sqrt(max(0.,.404*.404-span*span)));
    float3 down=float3(0.,p.y<0.?.37:-.37,-1.);
    float3 perpendicular=down-dot(down,dir)*dir;
    if(length(perpendicular)<.002)perpendicular=float3(1.,0.,0.);
    down=normalize(perpendicular);
    float3 r=mix(top,foot,t)+down*(bend*4.*t*(1.-t));
    float3 tangent=dir*max(.0001,span)+down*(bend*4.*(1.-2.*t));
    // A diagonal fold draws the lower ball under the cowl.
    // Buckle the sleeve next to the upper eye as its swivel binds.
    float bind=ramp(0.72,0.188,dir.x)*ramp(.132,.377,abs(foot.y-top.y));
    float x=saturate(t/0.32);
    float curve=6.75*x*(1.-x)*(1.-x);
    float slope=6.75*(1.-x)*(1.-3.*x)/0.32;
    float3 knee=float3(0.035,(p.y<0.?-1.:1.)*0.031,-0.052)*bind;
    r+=knee*curve;tangent+=knee*slope;
    float3 up=dot(tangent,tangent)<1.e-10?dir:normalize(tangent);
    float3 q=r+followSheet(radial,axis,up);
    if(folds.mode.w>0.)q=conform(p,q,22,(input[i].code>>16)&255,folds);
    skin[i].displacement.xyz=q-p;
    normals[i].xyz=followSheet(fan[i].normal,axis,up);
}
// Finish bending each sheet in its material frame, then place the whole
// assembly. Its inner return, glass, seal and trim share one transform.
kernel void placePanels(device const Binding* input [[buffer(0)]],device Joint* skin [[buffer(1)]],
                        device float4* normals [[buffer(2)]],constant PanelTransform* assembly [[buffer(7)]],
                        constant Buckle& folds [[buffer(5)]],
                        uint i [[thread_position_in_grid]]){
    uint carrier=(input[i].code>>11)&31;
    if(!carrier||assembly[carrier].pose[3].w<.5)return;
    constant PanelTransform& part=assembly[carrier];
    float3 p=input[i].p;
    int group=input[i].code&255;
    if(group==4&&folds.housings[p.y<0.?1:0][3].w>.5)return;
    float3 q=(part.pose*float4(p+skin[i].displacement.xyz,1.)).xyz;
    if(part.motion.y>.5&&group!=14&&group!=15){
        if(folds.mode.w>0.)q=conform(p,q,group,(input[i].code>>16)&255,folds,true,(part.pose*float4(1.38,0.,.75,1.)).xyz);
        float gap=dot(q,part.plane.xyz)+part.plane.w-.001;
        if(gap<.012)q+=part.plane.xyz*(.012*exp(gap/.012-1.)-gap);
    }
    skin[i].displacement.xyz=q-p;
    normals[i].xyz=(part.pose*float4(normals[i].xyz,0.)).xyz;
}
// The same mesh is mirrored onto the right hubs. Positive y is always
// the outer shoulder, matching the strip order in the tire integrator.
float treadDepth(float y,float3 band){
    return mix(band.y,y<0.?band.x:band.z,saturate(abs(y)/.0775));
}
float landHeight(float r,float y){
    float crown=.33435-.12*y*y;
    return abs(y)<.063?saturate((r-crown+.0071)/.0071):ramp(.310,.330,r);
}
float wornRadius(float r,float y,float depth){
    return r-max(0.,.0071-depth)*landHeight(r,y);
}
float3 deformation(Vertex v,constant Object& obj,const device Joint* joints,thread float4& damage){
    float3 p=float3(v.p);
    if(obj.params.x>0.){
        Joint data=joints[v.joints];
        p+=data.displacement.xyz;
        damage=float4(data.displacement.w,length(data.displacement.xyz),data.scratch.xy);
    }
    if(obj.params.y>0.&&(int(v.kind)==Rubber||int(v.kind)==TyreLetter)){
        float radius=length(p.xz);
        float amount=ramp(.226,.331,radius);
        if(amount>0.f){
            float3 n=obj.plane.xyz;
            float depth=treadDepth(p.y,obj.rubber.xyz);
            bool lug=obj.params.y>1.5&&v.uv.x<-.5;
            float worn=lug?radius-max(0.,.0071-depth)*v.uv.y:wornRadius(radius,p.y,depth);
            p.xz*=worn/radius+obj.tire.y*amount;
            float contact=dot(p,n)+obj.plane.w;
            float cut=abs(p.y)<.063&&radius>.325?(1.-landHeight(radius,p.y))*depth:0.;
            if(lug)cut=abs(p.y)<.101?(1.-saturate(v.uv.y))*depth:0.;
            p+=n*(amount*max(cut-contact,0.f));
            p.y*=1.+saturate(obj.tire.x*3.1)*ramp(.14,.009,contact);
            if(obj.pinch.w>0.){
                float folded=max(0.,dot(p,obj.pinch.xyz)-obj.pinch.w);
                p-=obj.pinch.xyz*folded*amount;
                p.y*=1.+.118*ramp(.002,.055,folded);
            }
        }
    }
    if(obj.params.y>0.&&(obj.rimDent.w>0.||obj.fixture.w>0.)){
        // The permanent sector travels with the rim. Only the additional
        // squeeze at the current contact stays in the fixture's frame.
        float crush=max(0.,dot(p,obj.rimDent.xyz)-.085)*obj.rimDent.w;
        p-=obj.rimDent.xyz*crush;
        if(obj.fixture.w>0.){
            float closing=max(0.,dot(p,obj.fixture.xyz)-obj.fixture.w);
            p-=obj.fixture.xyz*(closing*.981);
        }
        damage.y=crush;
    }
    return p;
}
// Curb profile is linear in its height. Transform both passes and
// the painted edge from the same world-space strip. Preserve the 1 mm
// paint offset and leave ground-level lane markings alone.
float curbScale(float3 p,float kind,constant View& cam){
    if(cam.curbs.z<.5f||p.x<1122.9f||p.x>1127.7f||
       (kind!=float(Ground)&&kind!=float(Marking)))return 1.f;
    if(abs(p.y-390.f)<2.6f)return cam.curbs.x;
    if(abs(p.y-350.f)<2.6f)return cam.curbs.y;
    return 1.f;
}
float3 curbVertex(float3 p,float kind,float scale){
    if(scale!=1.f){
        if(kind==float(Ground))p.z*=scale;
        else if(p.z>.04f)p.z=.001f+(p.z-.001f)*scale;
    }
    return p;
}
vertex Varying meshPass(uint i [[vertex_id]],device const Vertex* vtx [[buffer(0)]],
    constant View& view [[buffer(1)]],constant Object& obj [[buffer(2)]],device const Joint* joints [[buffer(3)]],
    device const float4* normals [[buffer(4)]]){
    Vertex v=vtx[i];float4 damage=0;
    float3 local=deformation(v,obj,joints,damage);
    float curb=curbScale(local,v.kind,view);
    local=curbVertex(local,v.kind,curb);
    float4 world=obj.transform*float4(local,1.);
    float3 relative=(obj.transform[3].xyz-view.eye.xyz)+(obj.transform*float4(local,0.)).xyz;
    float4 clip=view.clip*float4(relative,1.);
    if(v.kind==float(Marking)||v.kind==float(TrailMark)||v.kind==float(WetMark))clip.z+=min(.000003*clip.w,.00086);
    float4 direction=obj.params.x>0.?normals[v.joints]:float4(float3(v.n),0.);
    if(obj.params.y>0.){
        if(damage.y>0.){
            float3 u=obj.rimDent.xyz;
            direction.xyz=normalize(direction.xyz+u*(dot(u,direction.xyz)*obj.rimDent.w/(1.-obj.rimDent.w)));
        }
        if(obj.fixture.w>0.&&dot(obj.fixture.xyz,local)>obj.fixture.w-.0002)
            direction.xyz=normalize(direction.xyz+obj.fixture.xyz*dot(direction.xyz,obj.fixture.xyz)*16.);
    }
    if(curb!=1.f&&v.kind==float(Ground))direction.xyz=normalize(float3(direction.xy*curb,direction.z));
    float3 n=(obj.transform*float4(direction.xyz,0.)).xyz;
    float4 color=float4(v.color)/255.;
    color.a*=obj.params.w;
    if(v.kind==float(Rotor))damage.w=ramp(450.,830.,obj.tire.z);
    float4 stress=0;
    if(obj.params.y>0.&&(int(v.kind)==Rubber||int(v.kind)==TyreLetter)){
        float depth=treadDepth(v.p.y,obj.rubber.xyz);
        stress=float4(depth/.0071,obj.tire.w,obj.rubber.w,obj.params.y);
        // Only the inspection overlay replaces the scuff channels.
        // Leave the strip readings intact across a large casing triangle.
        if(obj.thermogram.w>1.5)damage=obj.thermogram;
    }
    if(obj.params.x>0.){
        float4 src=joints[v.joints].scratch;
        float2 localDamage=float2(as_type<half2>(direction.w));
        damage.y=localDamage.y;
        stress=float4(float2(as_type<half2>(src.z)),localDamage.x,src.w);
    }
    float2 uv=v.uv;
    // The right hub mirrors the mesh. Reverse the lettering within its
    // own sign tile so names and sizes still read left to right.
    if(int(v.kind)==TyreLetter&&dot(cross(obj.transform[0].xyz,obj.transform[1].xyz),obj.transform[2].xyz)<0.){
        constexpr float columns=4.; // boardCols in mesh.hpp
        uv.x=(2.*floor(uv.x*columns)+1.)/columns-uv.x;
    }
    return {clip,world.xyz,n,float3(v.p),color,uv,damage,v.kind,obj.params.z,local,v.weights,stress};
}
// The terrain is opaque. It has no cut-away data, joints or alpha masks.
struct RoadVertex {packed_float3 p,n;};
vertex float4 roadShadow(uint i [[vertex_id]],device const RoadVertex* vtx [[buffer(0)]],constant View& cam [[buffer(1)]]){
    float3 p=vtx[i].p;
    p=curbVertex(p,float(Ground),curbScale(p,float(Ground),cam));
    return cam.clip*float4(p,1.);
}
vertex float4 solidShadow(uint i [[vertex_id]],device const Vertex* vtx [[buffer(0)]],
    constant View& view [[buffer(1)]],constant Object& obj [[buffer(2)]],device const Joint* joints [[buffer(3)]]){
    float4 dummy=0;
    float3 local=deformation(vtx[i],obj,joints,dummy);
    return view.clip*obj.transform*float4(local,1.);
}
// The same placements and branch transforms feed the colour and
// shadow maps. Root geometry stays at the simulated contact radius.
struct Sapling {float4 base,rotation,dye;};
struct Crown {float3 p,n,local;float2 uv;float tint;};
Crown plantTree(Vertex v,Sapling s,float clock,float2 wind){
    bool far=s.dye.z<0.;
    float2 spin=s.rotation.xy;
    float2x2 rotate=float2x2(spin,float2(-spin.y,spin.x));
    float h=s.base.w;
    float3 q=float3(v.p)*h;
    q.xy*=s.rotation.z;
    if(v.joints>0){
        q.xy=float3(v.p).xy*(s.rotation.w/.0157);
        if(v.joints==1)q.z=-.85;
        if(v.joints==2)q.z=2.15;
    }
    float3 p=float3(rotate*q.xy,q.z);
    float3 normal=float3(rotate*float3(v.n).xy,v.n.z);
    float strength=min(1.,.04+.069*length(wind));
    float phase=clock*1.72+s.dye.w;
    float2 push=float2(.713,.3)+wind*.21;
    float lean=strength*sin(phase)*.034*h;
    float lever=v.joints==0?saturate(v.p.z-.18):0.;
    p.xy+=push*(lean*lever*lever);
    float2 uv=v.uv;
    float brightness=s.dye.y;
    if(far){
        int kind=int(s.dye.x);
        uv=(float2(kind%4,kind/4)+uv)*float2(.25,.375);
    }else if(v.kind==float(Foliage)){
        // Make small surfaces respond at their own phase. A paused
        // or saved scene always returns to the same instant of motion.
        float sway=sin(phase*1.53+v.p.z*22.+v.p.x*6.66);
        p.z+=strength*h*.019*length(float3(v.p).xy)*sway;
    }
    return {s.base.xyz+p,normal,q,uv,brightness};
}
vertex Varying crownPass(uint i [[vertex_id]],uint k [[instance_id]],device const Vertex* vtx [[buffer(0)]],
    constant View& view [[buffer(1)]],constant Sapling* plants [[buffer(6)]]){
    Vertex v=vtx[i];Sapling s=plants[k];
    auto tree=plantTree(v,s,view.weather.y,view.weather.zw);
    float4 clip=view.clip*float4(tree.p-view.eye.xyz,1.);
    float3 colour=float3(v.color.rgb)*(tree.tint/255.);
    return {clip,tree.p,tree.n,tree.local,float4(colour,1.),tree.uv,float4(s.dye.z,v.p.z,0.,0.),
            v.kind,0.,tree.local,0u,float4(0.)};
}
struct GrassRoot {
    packed_float3 at;
    uchar4 tint;
    float cosine,sine,dx,dy;
};
struct Blade {
    float3 p,n;
    float fade;
};
Blade curveBlade(Vertex v,GrassRoot seed,constant View& cam){
    float3 at=seed.at;
    float range=v.uv.x*cam.atmosphere.w;
    float grow=ramp(range,.68*range,distance(at,cam.eye.xyz));
    float size=float(seed.tint.a)/255.;
    if(grow<=0.)return {at,float3(0.,0.,1.),0.};
    if(v.joints>0u){
        float clover=sin(dot(at.xy,float2(.71,-.34)))+sin(dot(at.xy,float2(.19,.62)));
        if(size<.30||seed.sine>.02+.34*clover||clover<.19||cam.weather.x>=3.)
            return {at,float3(0.,0.,1.),0.};
    }
    float2x2 rotate=float2x2(float2(seed.cosine,seed.sine),float2(-seed.sine,seed.cosine));
    float3 n=float3(rotate*float3(v.n).xy,v.n.z);
    float2 offset=rotate*float3(v.p).xy*(.67+.55*size);
    // Rotate, change the fan and vary the lean independently per plant.
    float2 lay=float2(seed.cosine*seed.sine,seed.cosine*seed.cosine-.5);
    float fan=.21*seed.sine;
    offset*=float2(1.+fan,1.-fan);
    offset+=lay*(.116*v.uv.y*size);
    float2 slope=float2(seed.dx,seed.dy);
    float time=cam.weather.y;
    float2 wind=cam.weather.zw;
    float lean=min(1.,.04+.052*length(wind));
    // A passing gust bends the long blades more. The phase uses scene
    // time so a pause, photo or replay cannot change the arrangement.
    float wave=.70*sin(dot(at.xy,float2(.89,-1.34))-3.3*time)+
               .30*sin(dot(at.xy,float2(-3.43,-1.27))-5.6*time);
    float2 bend=(wind*.00295+float2(.013,.001))*(.33+.67*lean+wave);
    float3 tip=float3(offset,dot(slope,offset));
    float h=v.p.z*(.108+.892*size);
    float press=0.;
    if(length(at-cam.car.xyz)<5.4){
        for(int i=0;i<4;i++){
            float4 hub=cam.tireCenter[i],axle=cam.tireAxle[i];
            float3 d=at+tip-hub.xyz;
            float lateral=dot(d,axle.xyz);
            float2 gap=float2(length(d-axle.xyz*lateral)-hub.w,abs(lateral)-axle.w);
            press=max(press,ramp(.157,.012,max(gap.x,gap.y)));
        }
        // Draw the rubber over folded stems. This is purely visual.
        // Grass drag and wheel loading still use the tire solver.
        bend+=press*cam.motion.xy*(.064/max(.6,length(cam.motion.xy)));
    }
    float blade=v.uv.y;
    tip.xy+=bend*(blade*blade);
    tip.z+=min(0.,h)+max(0.,h)*grow*(1.-.978*press)-.032*(1.-grow);
    return {at+tip,normalize(n+float3(-slope,0.)*.29+float3(-bend*blade,0.)),grow};
}
vertex Varying grassPass(uint i [[vertex_id]],uint k [[instance_id]],device const Vertex* vtx [[buffer(0)]],
    constant View& view [[buffer(1)]],device const GrassRoot* roots [[buffer(6)]]){
    Vertex v=vtx[i];GrassRoot seed=roots[k];
    Blade blade=curveBlade(v,seed,view);
    float4 clip=view.clip*float4(blade.p-view.eye.xyz,1.);
    float3 color=float3(seed.tint.rgb)*(1./255.)*float3(v.color.rgb)*(1./164.);
    if(v.joints>=2u){
        color=float3(v.color.rgb)*(1./255.);
        if(v.joints==2u&&seed.cosine<0.)color*=float3(.98,.78,.26);
    }
    return {clip,blade.p,blade.n,float3(v.p),float4(color,1.),float2(blade.fade,v.uv.y),
            float4(0.),v.kind,0.,float3(v.p),0u,float4(0.)};
}
vertex float4 grassShadow(uint i [[vertex_id]],uint k [[instance_id]],device const Vertex* vtx [[buffer(0)]],
    constant View& view [[buffer(1)]],device const GrassRoot* roots [[buffer(6)]]){
    return view.clip*float4(curveBlade(vtx[i],roots[k],view).p,1.);
}
float crownNoise(float2 pixel){
    return fract(52.982f*fract(dot(floor(pixel),float2(.06711056,.00583715))));
}
bool shed(float2 pixel,float visibility){
    return visibility<0.?crownNoise(pixel)<1.+visibility:crownNoise(pixel)>visibility;
}
struct DepthOut {float4 p [[position]];float2 uv;float kind [[flat]];float cut;};
vertex DepthOut crownShadow(uint i [[vertex_id]],uint k [[instance_id]],device const Vertex* vtx [[buffer(0)]],
    constant View& view [[buffer(1)]],constant Sapling* plants [[buffer(6)]]){
    Vertex v=vtx[i];Sapling s=plants[k];
    auto tree=plantTree(v,s,view.weather.y,view.weather.zw);
    return {view.clip*float4(tree.p,1.),tree.uv,v.kind,s.dye.z};
}
vertex DepthOut shadowPass(uint i [[vertex_id]],device const Vertex* vtx [[buffer(0)]],
    constant View& view [[buffer(1)]],constant Object& obj [[buffer(2)]],device const Joint* joints [[buffer(3)]]){
    float4 dummy=0;
    float cut=obj.params.x>0.?joints[vtx[i].joints].scratch.w:0.;
    float3 local=deformation(vtx[i],obj,joints,dummy);
    local=curbVertex(local,vtx[i].kind,curbScale(local,vtx[i].kind,view));
    return {view.clip*obj.transform*float4(local,1.),vtx[i].uv,vtx[i].kind,cut};
}
fragment void shadowMask(DepthOut v [[stage_in]],texture2d<float> foliage [[texture(8)]]){
    if(v.cut< -1.55)discard_fragment();
    if((int(v.kind)==Foliage||int(v.kind)==Tree)&&shed(v.p.xy,v.cut))discard_fragment();
    if(int(v.kind)==Foliage&&foliage.sample(image,v.uv).a<.45)discard_fragment();
}
// Compare in the optical frame of the emitting lamp. The near
// plane, vertical offset and aspect match the depth draw. Four
// bilinear tests soften the penumbra without a full-screen filter.
float lampVisibility(constant View& view,depth2d<float> map,float d,float y,float z){
    if(d<=.45)return 0.;
    float4 lens=view.beamLens;
    float2 s=float2(-y,z+d*lens.z)/(d*lens.xy);
    float edge=max(abs(s.x),abs(s.y));
    if(edge>=1.)return 0.;
    float2 t=s*float2(.5,-.5)+.5;
    float ref=view.beamScale.z*(1.-lens.w/d)-.000002;
    float2 k=view.beamScale.xy*.64;
    float a=map.sample_compare(sunfilter,t+k*float2(1.,.31),ref);
    float b=map.sample_compare(sunfilter,t+k*float2(-.31,1.),ref);
    float c=map.sample_compare(sunfilter,t-k*float2(1.,.31),ref);
    float e=map.sample_compare(sunfilter,t-k*float2(-.31,1.),ref);
    return .25*(a+b+c+e)*ramp(1.,.68,edge);
}
float occlusion(depth2d<float> map,float4 p,float bias,float texel){
    float3 s=p.xyz/p.w;
    float2 t=s.xy*float2(.5,-.5)+.5;
    float ref=s.z-bias;
    float k=texel*.74;
    float a=map.sample_compare(sunfilter,t+float2(k,.37*k),ref);
    float b=map.sample_compare(sunfilter,t+float2(-.37*k,k),ref);
    float c=map.sample_compare(sunfilter,t+float2(-k,-.37*k),ref);
    float d=map.sample_compare(sunfilter,t+float2(.37*k,-k),ref);
    return .25*(a+b+c+d);
}
float shadows(constant View& view,float3 p,float3 n,float lambert,depth2d<float> near,depth2d<float> far){
    float4 close=view.shadow*float4(p+n*.008,1.);
    float3 a=abs(close.xyz);
    float boundary=max(a.x,a.y);
    float b=.000044+.000148*(1-lambert);
    if(boundary<.953)return occlusion(near,close,b,view.atmosphere.y);
    float4 distant=view.farShadow*float4(p+n*.039,1.);
    float fade=max(abs(distant.x),abs(distant.y));
    if(fade>.99)return 1.;
    float value=occlusion(far,distant,.00021+.00025*(1.-lambert),view.atmosphere.y);
    if(boundary<.99)value=mix(occlusion(near,close,b,view.atmosphere.y),value,ramp(.953,.99,boundary));
    return mix(value,1.f,ramp(.86,.99,fade));
}
float3 ggx(float3 N,float3 V,float3 L,float3 f0,float rough){
    float3 H=normalize(V+L);
    float NV=max(.0001,dot(N,V)),NL=max(.0,dot(N,L)),NH=max(0.,dot(N,H));
    float a=rough*rough,a2=a*a;
    float denom=NH*NH*(a2-1.)+1.;
    float D=a2/(3.141593*denom*denom+.000001);
    float k=.5*a;
    float G=NL/(NL*(1.-k)+k);
    float3 F=mix(f0,float3(1),pow(1.-saturate(dot(V,H)),5.));
    return F*D*G/(4.*(NV*(1.-k)+k)+.0001);
}
// A rounded cylinder follows the actual axle, including steering, droop
// and detached wheels. Both distances are in metres. Only the small area
// near the tread loses the last bit of indirect sky light at contact.
float tireCover(float3 toHub,float3 receiver,float radius,float3 axis,float halfWidth){
    float dd=dot(toHub,toHub);
    if(dd>1.)return 0.;
    float across=abs(dot(toHub,axis));
    float radial=sqrt(max(0.,dd-across*across));
    float2 q=max(float2(radial-radius,across-halfWidth)+.029,0.);
    float gap=max(0.,length(q)-.029);
    float facing=ramp(-.04,.26,dot(receiver,toHub));
    float core=exp(-gap*29.),halo=exp(-gap*8.);
    return (.58*core+.28*halo)*facing*ramp(1.,.51,dd);
}
float groundAO(float3 p,float3 normal,constant View& view){
    if(view.contact.x==0.)return 1.;
    float3 d=p-view.car.xyz;
    float dd=dot(d,d);
    if(dd>25.&&view.contact.y==0.)return 1.;
    float cover=0.;
    if(dd<25.){
        float3 local=float3(dot(d,view.carX.xyz),dot(d,view.carY.xyz),dot(d,cross(view.carX.xyz,view.carY.xyz)));
        // Rounded lower shell and greenhouse. The roof can be the nearest
        // part of the car after a rollover. The same applies upside down on
        // the loop, where a world-space height would put the shadow above it.
        float3 sill=max(abs(local-float3(0.,0.,.079))-float3(2.07,.712,.30),0.);
        float3 roof=max(abs(local-float3(-.11,0.,.62))-float3(1.09,.62,.18),0.);
        float gap=sqrt(min(dot(sill,sill),dot(roof,roof)));
        float weight=ramp(-.06,.31,-dot(d,normal));
        cover=weight*min(.89,.82*exp(1.81*(.22-gap)))*ramp(25.,14.,dd);
    }
    for(int i=0;i<4;i++){
        float4 hub=view.tireCenter[i],axle=view.tireAxle[i];
        float wheel=tireCover(hub.xyz-p,normal,hub.w,axle.xyz,axle.w);
        cover+=wheel*(1.-cover);
    }
    return max(.034,1.-cover);
}
// Concentric capillary waves around individual impacts. The phase of
// each cell is absolute. Rewinding never depends on a frame delta.
float3 capillary(float2 uv,float t){
    float2 g=floor(uv);
    uint key=fallHash(as_type<uint>(int(g.x))*1729u+as_type<uint>(int(g.y))*8191u);
    float phase=fract(t*(2.63+float(key&1023u)*.000832)+float(key&65535u)*(1./65536.));
    float2 jitter=float2((key>>16)&255u,key>>24)/255.;
    float2 p=fract(uv)-.31-.38*jitter;
    float d=length(p);
    float crest=phase*(.191+.078*fract(jitter.y*17.37));
    float front=d-crest;
    float rim=(1.-ramp(.003,.026,abs(front)))-.43*(1.-ramp(.001,.043,abs(front+.048)));
    float a=ramp(.015,.13,phase)*ramp(.92,.31,phase)*(.28+.72*fract(17.91*jitter.x));
    return float3(p/max(d,.01)*rim,max(rim,0.))*a;
}
// Driver and passenger links have different pivots, lengths and travel.
// Solve the last crossing time on each half-stroke, then the blade's
// footprint. The result is a field on the actual laminated glass.
float3 sweepArc(float2 at,float4 cycle,bool passenger,float aa){
    float2 q=at-(passenger?float2(-.109,-.164):float2(-.578,-.18));
    float low=passenger?.232:.207,high=passenger?1.557:1.518;
    float start=passenger?.228:.397,end=passenger?.777:1.108;
    float blade=low+(high-low)*cycle.w;
    float2 arm=float2(cos(blade),sin(blade));
    float s=dot(q,arm),lat=dot(q,float2(-arm.y,arm.x));
    float foot=mix(start,end,.491);
    float3 shape=float3(abs(lat),abs(lat+.012),abs(lat-.003));
    float d=max(shape.x-.0082,max(start-s,s-end));
    float neck=max(shape.y-.007,max(.025-s,s-foot));
    float clip=max(shape.z-.015,abs(s-foot)-.033);
    float dark=ramp(aa,-aa,min(clip,min(d,neck)));
    float lip=(1.-ramp(.0004,.0016+aa,abs(lat-.0052)))*ramp(start,start+.014,s)*ramp(end,end-.024,s);
    float age=10.;
    float r=length(q);
    if(q.y>=0.&&r>start&&r<end){
        float angle=(atan2(q.y,q.x)-low)/(high-low);
        if(angle>=0.&&angle<=1.){
            float lead=acos(clamp(1.-angle*2.,-1.,1.))*.15915494*cycle.y;
            float trail=cycle.y-lead;
            float last=cycle.x>=trail?trail:cycle.x>=lead?lead:trail-cycle.z;
            age=cycle.x-last;
        }
    }
    return float3(age,dark,lip);
}
// Independent birth times per patch. Drops collect, lengthen and
// slide up under airflow, then fade before another drop takes over.
float3 glassDrop(float2 at,float pitch,float age,float t,float air,float density,float aa){
    float2 uv=at/pitch;
    int2 cell=int2(floor(uv));
    uint hash=fallHash(as_type<uint>(cell.x)*107u+as_type<uint>(cell.y)*8191u);
    float seconds=t*(.461+.61*density+.25*air)+float(hash&65535u)*(1./65536.);
    float birth=fract(seconds);
    uint serial=fallHash(hash+uint(floor(seconds))*7313u);
    float2 seed=float2(serial&255u,(serial>>8)&255u)/255.;
    float scale=float((serial>>16)&65535u)/65536.;
    float trail=ramp(.36,.79,birth);
    float2 p=fract(uv)-(.242+.516*seed);
    p.y-=(air*.35-.128)*trail;
    p.y/=1.+.897*trail+.38*air;
    float size=(.037+.099*scale)*ramp(.02,.23,birth)*ramp(1.,.817,birth);
    float present=ramp(.027,.162,age-(.032+.786*scale)*(1.39-.703*density));
    float edge=max(.009,aa/pitch);
    float coverage=ramp(size+edge,size-edge,length(p))*present*ramp(.002,.05,size);
    float2 v=p/max(size,.02);
    float shine=1.-ramp(.172,.502+edge,length(v-float2(-.287,.416)));
    float rim=ramp(.448,.844,length(v));
    return float3(coverage,.22+.56*rim+.53*shine,.105+.783*shine+.615*ramp(.022,-.789,v.y));
}
float4 paneMoisture(float3 at,int pane,constant View& cam,float dist){
    bool front=pane==4;
    bool snow=cam.weather.x==3.;
    float density=cam.weather.x==2.?1.:snow?.36:.52;
    float2 uv=front?float2(-at.y,(2.62-at.x)*.89+(at.z-.9)*.456-.271*at.y*at.y):
              pane<4?at.xz:pane==5?at.xy:float2(at.y,dot(at.xz,float2(.865,.502)));
    float aa=clamp(.65*max(length(dfdx(uv)),length(dfdy(uv))),.000148,.024);
    float3 wipe=float3(10.,0.,0.);
    if(front){
        float3 lead=sweepArc(uv,cam.blades,false,aa);
        float3 follow=sweepArc(uv,cam.blades,true,aa);
        wipe=float3(min(lead.x,follow.x),max(lead.yz,follow.yz));
    }
    float air=front?ramp(1.,32.,dot(cam.motion.xyz,cam.carX.xyz)):0.;
    float opacity=0.;
    float3 tone=float3(.791,.869,.942);
    if(aa<.012&&dist<8.){
        float3 a=glassDrop(uv,.036, wipe.x,cam.weather.y,air,density,aa);
        float3 b=glassDrop(uv+float2(.451,.719),.014, wipe.x,cam.weather.y*.77,air,density,aa);
        float weight=a.x*a.y;
        float speck=b.x*b.y*ramp(.007,.001,aa)*.73;
        float strength=max(weight,speck);
        opacity=saturate(strength*(.449+.48*density))*ramp(8.,3.,dist);
        tone*=snow?.98:mix(b.z,a.z,step(speck,weight));
        if(front){
            float wetEdge=ramp(.005,.016,wipe.x)*ramp(.093,.016,wipe.x);
            // The film in the blade wake is independent of the bead
            // color. Empty cells must never imprint their random tint.
            float smear=wetEdge*(.034+.058*density);
            float accumulated=opacity+(1.-opacity)*smear;
            tone=mix(float3(.512,.625,.699),tone,opacity/max(.0001,accumulated));
            opacity=accumulated;
        }
    }
    if(cam.atmosphere.x>=3.)tone*=cam.atmosphere.x==4.?.39:.67;
    float3 blade=float3(.054,.064,.071)+float3(.136,.161,.193)*wipe.z;
    tone=mix(tone,blade,wipe.y);
    return float4(tone,mix(opacity,.988,wipe.y));
}
// Stencilled section numbers. In lane coordinates +X is up the road
// and +Y is the driver's left. The two sides read the same way.
float bayDigit(float2 p,int slot,float2 aa){
    constexpr int mask[8]={6,91,79,102,109,125,7,127};
    int bits=mask[slot];
    // Filter the seven strokes separately. At a grazing angle a pixel
    // can span a gap between strokes or cover an entire crossbar.
    float2 halfStroke=float2(.082f,.083f);
    float3 z=p.y-float3(.82f,0.f,-.82f);
    float3 row=smoothstep(-aa.y,aa.y,z+halfStroke.y)-smoothstep(-aa.y,aa.y,z-halfStroke.y);
    float band=max(max((bits&1)?row.x:0.f,(bits&64)?row.y:0.f),(bits&8)?row.z:0.f);
    float across=band*(1.f-smoothstep(-aa.x,aa.x,abs(p.x)-.36f));
    float col=abs(p.x)-.38f;
    float width=smoothstep(-aa.x,aa.x,col+halfStroke.x)-smoothstep(-aa.x,aa.x,col-halfStroke.x);
    float2 height=1.f-smoothstep(-aa.y,aa.y,abs(p.y-float2(.41f,-.41f))-.35f);
    float along=width*max((bits&(p.x>0.f?2:32))?height.x:0.f,(bits&(p.x>0.f?4:16))?height.y:0.f);
    return max(across,along);
}
// Water beads are evaluated in the panel's original chart. A screen-space
// tangent frame keeps the highlights attached when that panel folds or
// tears off. Integrate small beads into the coat as they become subpixel.
void droplets(float3 p,float3 world,float rain,float clock,thread float3& N,
              thread float3& color,thread float& rough){
    float3 a=dfdx(p),b=dfdy(p);
    float3 n=abs(cross(a,b));
    bool flat=n.z>max(n.x,n.y),side=n.y>n.x;
    float2 uv=flat?p.xy:side?p.xz:p.yz;
    float2 du=flat?a.xy:side?a.xz:a.yz;
    float2 dv=flat?b.xy:side?b.xz:b.yz;
    float aa=max(length(du),length(dv));
    float3 tx=dfdx(world),ty=dfdy(world);
    constexpr float pitch=.0125;
    float weight=rain*ramp(.005,.0013,aa);
    if(weight<.003)return;
    float2 st=uv/pitch;
    int2 cell=int2(floor(st));
    uint hash=fallHash(as_type<uint>(cell.x)*4787u+as_type<uint>(cell.y)*47599u);
    float t=clock*(.28+.41*rain)+float(hash&65535u)*(1./65536.);
    float birth=fract(t);
    uint seed=fallHash(hash+uint(floor(t))*593u);
    float2 jitter=float2(seed&255u,(seed>>8)&255u)/255.;
    float size=mix(.020,.214,pow(float((seed>>16)&65535u)/65536.,1.72));
    float pad=size+.045;
    float2 radial=fract(st)-mix(float2(pad),float2(1.-pad),jitter);
    float run=ramp(.57,.98,birth)*saturate(1.-abs(N.z));
    radial.y+=run*.049;
    radial.y*=1.-.32*run;
    float r=length(radial);
    float pixel=max(.004,.56*aa/pitch);
    float present=ramp(.01,.08,birth)*ramp(.996,.81,birth);
    float mask=ramp(size+pixel,size-pixel,r)*weight*present*ramp(.12,.87,size/pixel);
    float2 slope=radial/size;
    float3 rx=cross(ty,N),ry=cross(N,tx);
    float3 x=rx*du.x+ry*dv.x,y=rx*du.y+ry*dv.y;
    float3 perturb=(x*slope.x+y*slope.y)*rsqrt(max(1.e-20,max(dot(x,x),dot(y,y))));
    N=normalize(N+mask*.61*sign(dot(rx,tx))*perturb);
    float rim=ramp(.45,1.04,r/size);
    color=mix(color*(1.-.195*mask*rim),float3(.697,.756,.825),.08*mask*ramp(-.16,.71,slope.y));
    rough=mix(rough,.126,mask);
}
// Material-space spray. The front wheel throws along the sill and
// lower doors. The rear wheel loads the rear arch and the bumper.
// Wheel left/right is taken from the patch before deformation.
void roadSpray(float3 p,uint part,float density,constant View& cam,texture2d<float> grain,
               thread float3& color,thread float& rough,thread float& coat,thread float& metal){
    uint sample=min(part,14u)*4u;
    float side=ramp(-.17,.17,p.y);
    float4 fore=mix(cam.film[sample+1],cam.film[sample],side);
    float4 rear=mix(cam.film[sample+3],cam.film[sample+2],side);
    float x=p.x,z=p.z;
    float flank=ramp(.36,.78,abs(p.y));
    float stern=ramp(-.22,-.76,x);
    float nose=ramp(3.21,3.54,x);
    float reach=ramp(.12,.59,x);
    float4 residue=mix(rear,fore,reach);
    float area=saturate(dot(residue.xyz,float3(1.)));
    float film=residue.w;
    float rain=cam.weather.x==2.?1.:cam.weather.x==1.?.59:0.;
    float toward=x+.70*p.y;
    float2 uv=float2(toward-.22*z,z);
    if(area+film+rain<.003)return;
    // A smooth analytic pixel footprint keeps the mip choice stable
    // on thin bumper triangles, including derivatives across MSAA edges.
    float lod=log2(max(.01f,density*float(grain.get_width())));
    const float2 a=float2(.75,1.56),b=float2(2.91,4.07),c=float2(5.42,1.61);
    float3 large=grain.sample(tile,uv*a,level(lod+.52)).rgb;
    float3 fine=grain.sample(tile,(uv+float2(.018*large.g,.021*large.b))*b,level(lod+1.94)).rgb;
    float3 run=grain.sample(tile,uv*c,level(lod+2.18)).rgb;
    float variation=.81*(large.g-.5)+.57*(large.b-.5)+.65*(fine.b-.5);
    float height=z+variation*.137+.048*(run.b-.5);
    float water=saturate(rain+film*ramp(1.14,.28,z));
    float dFront=abs(length(float2(x-2.875,z-.338))-.389);
    float dRear=abs(length(float2(x,z-.338))-.389);
    float arch=ramp(.225,.007,min(dFront,dRear))*flank*ramp(.813,.48,height);
    float fromFront=ramp(.38,2.4,x)*ramp(2.97,2.45,x)*flank;
    float sill=ramp(.58,.184,height)*flank;
    float fly=ramp(.87,.244,height)*(.49*fromFront+.21*flank+.62*stern);
    float lip=ramp(.37,.131,height)*nose;
    float landing=saturate(arch*.96+.87*sill+fly+.64*lip+.42*ramp(.60,.17,height)*stern);
    float layer=area*landing;
    float grains=.65*fine.b+.35*fine.r;
    float spots=ramp(.728-.36*layer,.888-.37*layer,grains);
    float broad=ramp(.28,.92,layer+.38*variation)*ramp(.0,.08,layer);
    float coverage=saturate(layer*(.31+.64*spots)+.55*broad+.46*spots*sqrt(layer));
    float tint=clamp(.731+.48*large.g+.524*(run.b-.5)+.35*(fine.r-.5),.44,1.6);
    float3 clay=mix(float3(.184,.088,.034),float3(.074,.035,.017),water);
    float3 ash=float3(.288,.224,.151)*(1.-.4*water);
    float3 ice=float3(.884,.927,.968);
    float3 powder=(residue.x*clay+residue.y*ash+residue.z*ice)/max(area,.0001);
    color=mix(color*(1.-.16*water),powder*tint,coverage);
    metal*=1.-coverage;
    rough=mix(rough-.09*water,.76-.17*water,coverage);
    coat*=1.-.94*coverage;
}

// Ray transmission through the two faces of a pane. The refracted
// path length increases towards the edge of the glass. Use the original
// local material coordinate so the print follows a door or a bent lid.
float glazing(float3 p,int group,float cosine,thread float3& tint){
    const float r=.043+.957*pow(1.-cosine,5.);
    float path=rsqrt(.57+.43*cosine*cosine);
    bool rear=group==7,front=group==5;
    float pass=front?.80:rear?.288:p.x<1.074?.49:.702;
    float width=clamp(fwidth(p.x),.00008,.065);
    float side=abs(p.y),edge=1.;
    if(front){
        float top=p.x-1.632+.175*side*side;
        float border=.629+.129*(p.x-1.56)-side;
        edge=min(min(top,border),2.677-.392*side*side-p.x);
        // Faint shade band across the top of the windscreen.
        pass*=.78+.22*ramp(.032,.145,top);
    }
    if(rear){
        // The tint deepens above the rear seat.
        pass*=1.-.49*ramp(-.08,.61,p.x);
        edge=min(.804-p.x,min(.537+.055*p.x-side,p.x+.606-.46*side*side));
        // Fine heater traces on the inner surface of the backlight.
        // Integrate over the pixel footprint before they become subpixel.
        float pitch=.039;
        float x=abs(fract((p.x+.48)/pitch+.5)-.5)*pitch;
        float line=saturate(.5+(.00038-x)/width)-saturate(.5+(-.00038-x)/width);
        float demist=line*ramp(.021,.043,edge)*ramp(.155,.121,p.x)*ramp(.018,.006,width);
        tint=mix(tint,float3(.36,.20,.093),demist*.65);
    }
    if(front||rear){
        // Ceramic edge with a taper of screen-printed dots.
        float aa=clamp(max(width,fwidth(p.y)),.00025,.06);
        float seal=1.-ramp(.014-aa*.6,.014+aa*.6,edge);
        float2 at=float2(p.x,p.y)*333.333;
        float dots=length(fract(at)-.5);
        float fade=ramp(.034,.012,edge);
        float mark=1.-ramp(.41*fade-.13,.41*fade+.13,dots);
        seal=max(seal,mix(.32*fade*fade,mark*fade,ramp(.0037,.001,aa)));
        pass*=1.-seal;
        tint*=1.-seal*.83;
    }
    return 1.-pow(pass,path)*(1.-r)/(1.+r);
}

// A raised test bay and its neighbour meet at zero height. A pixel
// straddling a joint can contain both materials. Filter coverage before
// lighting, including a split surface continuing through a joint.
float plateShift(float2 course,int i,constant View& view){
    float x=course.x-float(i)*view.lane.z;
    return x>=13.22f&&x<15.78f&&abs(course.y)<=3.74f?view.plateTravel[i>>2][i&3]:0.f;
}
int bayType(float2 course,int id,constant View& view){
    if(view.lane.z>0.f && course.x>=0.f && course.x<8.f*view.lane.z && abs(course.y)<=view.lane.w){
        int bay=clamp(int(course.x/view.lane.z),0,7);
        int sides=int(view.materials[bay>>2][bay&3]);
        id=course.y>=plateShift(course,bay,view)?(sides&15):((sides>>4)&15);
    }
    return id;
}
struct Surfacing {
    int4 section;
    float4 share;
    int count;
};
Surfacing coverage(float2 at,float2 radius,int base,int background,constant View& view){
    Surfacing result={int4(base),float4(1.,0.,0.,0.),1};
    if(view.lane.z==0.f||at.x< -radius.x||at.x>8.f*view.lane.z+radius.x||
       abs(at.y)>view.lane.w+radius.y)return result;
    float2 pitch=view.lane.zw;
    float2 d=at-pitch*round(at/pitch);
    // Filter the split where it actually lies. The moving surface also
    // meets the stationary split at two additional transverse seams.
    int i=clamp(int(at.x/pitch.x),0,7);
    if(view.plateTravel[i>>2][i&3]!=0.f){
        float x=at.x-pitch.x*float(i);
        float seam=x-(x<14.5f?13.22f:15.78f);
        if(abs(seam)<abs(d.x))d.x=seam;
        if(abs(at.y)<2.f)d.y=at.y-plateShift(at,i,view);
    }
    if(all(abs(d)>=radius))return result;
    float2 cross=at+select(radius,-radius,d>0.f);
    float2 w=0.5f*saturate(1.f-abs(d)/radius);
    int bx=w.x>0.f?bayType(float2(cross.x,at.y),background,view):base;
    int by=w.y>0.f?bayType(float2(at.x,cross.y),background,view):base;
    int bxy=w.x>0.f&&w.y>0.f?bayType(cross,background,view):base;
    if(base==bx&&base==by&&base==bxy)return result;
    result.section=int4(base,bx,by,bxy);
    result.share=float4(1.f-w.x,w.x,1.f-w.x,w.x)*float4(1.f-w.y,1.f-w.y,w.y,w.y);
    result.count=w.y>0.f?4:2;
    return result;
}
struct Coat {
    int id;
    float film;
};
Coat coatAt(int baseId,float2 at,float3 N,int season,bool raining){
    int id=baseId;
    float film=0.;
    if(season==4){
        id=id==5||id==6||id==9||id==10?9:8;
    }else if(season==3){
        if(id!=8&&id!=11)id=9;
    }else if(raining){
        if(id<=2){
            // Leave concrete expansion joints and aggregate visible.
            film=season==2&&N.z>=.995?waterDepth(at):.65;
        }else if(id==5||id==6)id=10;
        else if(id==7||id==12)film=.65;
        else if(id==11)film=7.;
    }
    return {id,film};
}

// Resolve the nearest visible needles before evaluating lighting,
// shadow taps and rain. This mask also handles trunk transitions.
// Colour draws the same geometry again with a read-only Equal test.
bool clippedLeaf(Varying in,constant View& view,float alpha,float dist){
    float cutoff=in.damage.x<0.?.303:.278;
    bool clip=alpha<cutoff||shed(in.position.xy,in.damage.x);
    if(view.eye.w==0.){
        bool rig=view.settings.z==0.||view.settings.z==3.;
        float visibility=rig?ramp(1.15,3.8,dist):ramp(.18,.78,dist);
        clip=clip||crownNoise(in.position.xy+13.)>visibility;
    }
    return clip;
}
fragment void leafMask(Varying in [[stage_in]],constant View& view [[buffer(1)]],texture2d<float> foliage [[texture(8)]]){
    if(in.kind==float(Foliage)){
        float alpha=foliage.sample(image,in.uv).a;
        if(clippedLeaf(in,view,alpha,length(view.eye.xyz-in.world)))discard_fragment();
    }else if(shed(in.position.xy,in.damage.x))discard_fragment();
}

template<bool masked,bool bays=false>
__attribute__((always_inline)) inline float4 shadeSample(Varying in,constant View& view,
    texture2d<float> grain,texture2d<float> surfaces,
    depth2d<float> nearShadow,depth2d<float> distantShadow,
    texture2d<float> signs,texturecube<float> probe,
    texture2d<float> mirror,texture2d<float> display,texture2d<float> foliage,
    texture2d<float> planeImage,texture2d<float> cracks,texture2d<float> aggregate,texture2d<float> binder,
    texture2d<float> sward,depth2d<float> leftDepth,depth2d<float> rightDepth){
    float3 P=in.world;
    float3 delta=view.eye.xyz-P;
    float dist=length(delta);
    float3 V=delta/max(dist,.001);
    float3 N=normalize(in.normal);
    // The survey can switch between paved road, gravel and slope within
    // a single pixel quad. Resolve the world footprint before that split.
    float terrainLod=log2(max(.01f,512.f*max(length(dfdx(P)),length(dfdy(P)))));
    float2 meadowDx=dfdx(P.xy)*.397,meadowDy=dfdy(P.xy)*.397;
    int kind=int(in.kind);
    if(kind==FloodLens)kind=Trackside;
    // Values 2 and 3 carry the stop lamps from a prior mountain run.
    // The live driver's pedals and blown bulbs cannot change that car.
    bool rival=in.ghost>1.5;
    float4 lamps=rival?float4(in.ghost>2.5?1.:0.,0.,0.,view.lights.w):view.lights;
    int season=int(view.weather.x);
    bool raining=season==1||season==2;
    int group=in.code&255;
    uint carrier=(in.code>>11)&31;
    bool insideCover=kind==Body&&(carrier==7||carrier==8)&&dot(V,N)<0.;
    bool pressing=(kind==Interior&&group==1)||kind==Primer;
    // The survey stores road metres and signed distance in the hill
    // mesh. Reject samples interpolated between unrelated hairpins.
    bool access=kind==Ground&&view.passLimits.w>0.&&P.y>=1146.&&P.y<=1200.&&abs(P.x-view.passLimits.w)<8.;
    bool passField=kind==Hill&&view.passLimits.w>0.&&in.uv.x>0.&&in.color.r<.76;
    float passWidth=passField?4.5+11.5*in.color.g:4.5;
    float2 route=access?float2(P.y-1140.,view.passLimits.w-P.x):in.uv;
    // Fray the lip of the gravel rather than painting a band of infield
    // grass on the alpine hillside. The median edge stays at 1.9 m.
    float shoulder=abs(route.y)-passWidth;
    float fray=0.;
    if(passField&&abs(shoulder-1.9)<1.&&dist<175.){
        float4 edge=grain.sample(tile,P.xy*.147,level(terrainLod+log2(.147f)));
        fray=(.38*(edge.r-.5)+.78*(edge.g-.5)+.38*(edge.b-.5))*ramp(175.,79.,dist);
    }
    bool onPass=access||(passField&&shoulder<1.9+fray);
    // Signed chainage is negative over Timber Run and positive on
    // North Pass. Resolve the common straight at the T in world metres.
    bool hasTrack=kind==Hill&&view.trailLimits.w>0.;
    bool fork=hasTrack&&P.x>1401.&&P.x<1441.&&abs(P.y-1246.)<23.;
    float2 trail=fork?float2(1440.-P.x,1246.-P.y):float2(-in.uv.x-1.,in.uv.y);
    float trailWidth=fork?3.45:3.45+10.55*in.color.g;
    float trailEdge=abs(trail.y)-trailWidth;
    bool gravelField=hasTrack&&trail.x>=0.&&(fork||in.color.r<(trailWidth+2.35)/32.);
    if(fork&&P.x<=1433.6&&abs(P.y-1246.)<18.)onPass=false;
    float ragged=0.;
    if(gravelField&&trailEdge>.49&&dist<170.){
        float4 edge=grain.sample(tile,P.xy*.154,level(terrainLod+log2(.154f)));
        ragged=(.39*(edge.r-.5)+.74*(edge.g-.5)+.563*(edge.b-.5))*ramp(170.,65.,dist);
    }
    bool onTrail=gravelField&&!onPass&&trailEdge<1.2+ragged;
    float2 trailAA=clamp(.65*fwidth(trail),.007,.275);
    if(onPass||onTrail)kind=Ground;
    bool ground=kind==Ground,mark=kind==Marking||kind==TrailMark||kind==WetMark;
    if(dot(V,N)<0.)N=-N;
    if((ground||mark||kind==Hill)&&N.z<0.)N=-N;
    float3 L=view.sun.xyz;
    bool studio=view.car.w>.5;
    bool main=view.eye.w==0.||view.eye.w==3.;
    float alpha=in.color.a;
    if(kind==DrivingTip){
        // The procedural ink stays sharp as the road tilts. Brake and
        // handbrake have two stripes so hue alone need not carry the cue.
        float x=abs(in.uv.x),y=in.uv.y;
        float edge=max(.008,.44*min(1.7,fwidth(x)+fwidth(y)));
        bool stop=in.color.r>in.color.g*1.35;
        float cut=stop?abs(abs(y)-.38)-.205:abs(y-.46+1.12*x)-.32;
        float field=max(cut,x-.81);
        float fill=1.-smoothstep(-edge,edge,field);
        float width=1.-smoothstep(.085-edge,.085+edge,field);
        float3 rgb=mix(float3(.016,.022,.035),in.color.rgb*1.38,fill);
        return detailColor(float4(rgb,alpha*width),view);
    }
    if(kind==Diagram)return detailColor(float4(in.color.rgb*(.64+.35*abs(dot(N,normalize(float3(.45,.22,.85))))),1.),view);
    if(kind==SurveyFloor){
        float2 gradient=clamp(fwidth(P.xy),float2(.0001),float2(.07));
        float2 grid=abs(P.xy-round(P.xy)),small=abs(P.xy*10.-round(P.xy*10.))*.1;
        float2 line=saturate(.58+(.004-grid)/gradient);
        float2 marks=saturate(.64+(.0027-small)/gradient)*saturate((.03-grid.yx)/gradient.yx);
        float3 tint=mix(float3(.23,.266,.290),float3(.373,.425,.475),smoothstep(.20,1.0,abs(N.z)));
        tint+=.106*max(line.x,line.y)+.185*max(marks.x,marks.y);
        float3 diff=P-view.silhouette[0].xyz;
        float3 x=view.silhouette[1].xyz,y=view.silhouette[2].xyz;
        float3 local=float3(dot(diff,x),dot(diff,y),dot(diff,cross(x,y)));
        float3 clearance=max(abs(local)-float3(1.75,.585,.412),0.);
        float shadow=exp(-dot(clearance,clearance)*1.69);
        float core=exp(-dot(clearance,clearance)*12.);
        return detailColor(float4(tint*(1.-.69*shadow)*(1.-.68*core),1.),view);
    }
    float3 color=in.color.rgb;
    if(insideCover){
        // The paint is confined to the outside of the moulding. Once
        // turned over, the exposed return is unpainted polymer.
        kind=Trim;
        color=float3(.224,.230,.238);
    }
    if(kind==Board||kind==Plate||kind==TyreLetter){
        float4 tex=signs.sample(image,in.uv);
        if(masked&&(tex.a<.32))discard_fragment();
        color*=tex.rgb/max(tex.a,.15);
    }
    if(kind==Display&&main){
        float scale=view.atmosphere.x==4.?.61:view.atmosphere.x==3.?.79:.95;
        return detailColor(float4(display.sample(image,in.uv).rgb*scale,1.),view);
    }
    if(in.stress.w< -1.14){
        float edge=grain.sample(tile,(in.local.xy+in.local.z*.83)*37.).r;
        if(masked&&(in.stress.w< -1.14-.82*edge))discard_fragment();
    }
    if(kind==Mirror&&main&&!studio&&view.settings.w>.5&&in.damage.y<.182){
        int id=abs(in.local.y)<.2?0:(in.local.y>0?1:2);
        if(int(view.settings.w)&(1<<id)){
            float2 origin=float2(id==2?.5:0.,id?.5:0.);
            float2 size=float2(id?.5:1.,.5);
            float2 inset=.5/float2(mirror.get_width(),mirror.get_height());
            float2 uv=origin+inset+saturate(float2(1.-in.uv.x,in.uv.y))*(size-2.*inset);
            return detailColor(float4(mirror.sample(image,uv).rgb*float3(.82,.86,.91),1.),view);
        }
    }
    if(kind==Foliage){
        float4 tex=foliage.sample(image,in.uv);
        bool portrait=in.damage.x<0.;
        // Derivatives must be taken before a divergent discard.
        if(masked&&clippedLeaf(in,view,tex.a,dist))discard_fragment();
        color*=tex.rgb/max(.2,tex.a);
        if(portrait){
            float2 uv=fract(in.uv*float2(4.,8./3.));
            N=normalize(float3(V.xy,.146)+float3((uv.x-.5)*float2(V.y,-V.x)*2.1,(.54-uv.y)*2.74));
        }else{
            // The twigs scatter light through the undersides of leaves.
            N=normalize(in.normal+float3(V.xy*.24,.15));
        }
    }
    float3 albedo=srgb(color);
    float rough=.64,metal=0.,coat=0.,ambient=1.,wet=0.,emission=0.;
    float roadBeads=0.;
    float3 added=0.;
    float detail=ramp(215.,9.,dist);
    
    if(kind==PivotDeck){
        ambient=groundAO(P,N,view);
        // Beam-local plating and warning paint move with the hinge.
        // uv carries the two half-extents in metres, not a tiled atlas.
        float2 at=in.local.xy,edge=in.uv-abs(at);
        float2 aa=clamp(.65*fwidth(at),.00075,.24);
        float crosswise=abs(fract(at.y*.5+.5)-.5)*2.;
        float joint=1.-ramp(.004-aa.y,.004+aa.y,crosswise);
        float width=in.uv.x;
        float stripes=abs(fract((at.y+abs(at.x))*.97)-.5);
        float zebra=ramp(.23-aa.y,.23+aa.y,stripes);
        float band=1.-ramp(.074-aa.x,.074+aa.x,edge.x);
        float inset=width<.75?.13:.253;
        float white=1.-ramp(.043-aa.x,.043+aa.x,abs(edge.x-inset));
        float marks=ramp(.12-aa.x,.12+aa.x,edge.x)*(1.-ramp(.41-aa.x,.41+aa.x,edge.x));
        float score=1.-ramp(.022-aa.y,.022+aa.y,abs(fract(at.y*2.+.5)-.5)*.5);
        float middle=1.-ramp(.046-aa.y,.046+aa.y,abs(at.y));
        float tip=1.-ramp(.20-aa.y,.20+aa.y,edge.y);
        float paint=max(max(band,tip),max(white,max(marks*score,middle)));
        float3 ink=mix(float3(.79,.81,.74),albedo,max(middle,band));
        ink=mix(ink,mix(float3(.024,.031,.036),albedo,zebra),tip);
        float4 grit=aggregate.sample(tile,at*1.76);
        float4 n=grain.sample(tile,at*.286);
        float rail=abs(abs(at.x)-(width<.75?0.:.792));
        float wear=(1.-ramp(.076,.224,rail+.029*n.g))*ramp(142.,14.,dist);
        float2 grid=abs(fract(float2(at.x-at.y,at.x+at.y)*18.)-.5);
        float tread=(1.-ramp(.075,.176,min(grid.x,grid.y)))*ramp(11.,2.,dist);
        float3 base=float3(.123,.153,.176)*(1.+.26*(n.x-.5)+.28*(grit.r-.5)+.21*tread-.24*wear-.53*joint);
        albedo=mix(base,ink,paint*(.88+.12*n.b));
        rough=.70-.12*wear-.16*paint;
        if(raining){albedo*=.64;wet=.51;rough=.34;}
        if(season>=3){
            float3 crust=season==3?float3(.74,.805,.875):float3(.24,.395,.47);
            albedo=mix(crust,ink,paint*.76)*(.89+.16*n.b+.13*grit.b-.16*wear-.14*joint);
            wet=season==4?.77:0.;rough=season==4?.27:.78;
        }
        float2 gradient=(grit.xy-.5)*.135*ramp(32.,5.,dist);
        N=normalize(N+float3(gradient.x,N.z*gradient.y,-N.y*gradient.y));
    }else if(kind==LoopTrack){
        ambient=groundAO(P,N,view);
        // Arc length and lateral position follow the collision surface.
        // Neither the paint nor the aggregate flips at the crown.
        float2 at=in.uv;
        float2 aa=clamp(fwidth(at)*.57,.0008,.85);
        float4 n=grain.sample(tile,at*.285),m=grain.sample(tile,at*.047);
        float2 turn=float2(at.x*.8+at.y*.6,at.y*.8-at.x*.6);
        float4 chip=aggregate.sample(tile,turn*.57);
        float4 grit=aggregate.sample(tile,at*1.63);
        float micro=.54*(n.r-.5)+.28*(chip.a-.5)+.35*(grit.a-.5);
        float wear=saturate(.91+.72*micro-.13*chip.b);
        float width=abs(at.y);
        float strip=abs(fract(at.x/5.+.5)-.5)*5.;
        float joint=(1.-ramp(.011-aa.x,.025+aa.x,strip))*detail;
        float tire=ramp(.31,.065,abs(width-.785))*ramp(96.,16.,dist);
        float3 road=float3(.075,.088,.103)*(1.+.67*(m.g-.5)+micro*detail);
        road*=1.-.32*joint-.33*tire*wear;
        float3 cream=float3(.84,.80,.71);
        float3 salmon=float3(.94,.118,.023);
        float curb=ramp(3.57-aa.y,3.57+aa.y,width);
        float zig=abs(fract((at.x+.64*width)*.25)-.5)*4.;
        float side=ramp(1.-aa.x,1.+aa.x,zig);
        float rail=1.-ramp(.059-aa.y,.059+aa.y,abs(width-3.32));
        float dash=(1.-ramp(.052-aa.y,.052+aa.y,width))*
                   (1.-ramp(.74-aa.x,.74+aa.x,strip))*ramp(90.,24.,dist);
        float paint=max(rail,dash);
        float3 ink=mix(cream,salmon,side*curb);
        float marks=max(paint,curb);
        albedo=mix(road,ink,marks*wear);
        rough=.79-.13*tire-.17*marks;
        if(raining){
            albedo*=.53;wet=.51;rough=.337;
        }else if(season>=3){
            float3 crust=season==3?float3(.76,.826,.894):float3(.248,.417,.499);
            float3 track=mix(crust,ink,marks*wear*.847);
            albedo=track*(.88+.23*(n.g-.36)+.18*micro-.17*tire-.11*joint);
            wet=season==4?.77:0.;rough=season==4?.283:.754;
        }
        float2 gradient=((chip.xy-.5)*.136+(grit.xy-.5)*.116)*ramp(42.,4.,dist);
        N=normalize(N+float3(N.z*gradient.x,gradient.y,-N.x*gradient.x));
    }else if(ground||mark){
        float2 at=P.xy;
        float2 textureAt=at;
        if(bays&&view.lane.z>0.f){
            float2 lane=at-view.lane.xy;
            int i=clamp(int(lane.x/view.lane.z),0,7);
            textureAt.y-=plateShift(lane,i,view);
        }
        float4 n=grain.sample(tile,textureAt*.285,level(terrainLod+log2(.285f)));
        float4 m=grain.sample(tile,at*.047,level(terrainLod+log2(.047f)));
        float4 low=grain.sample(tile,at*.0064,level(terrainLod+log2(.0064f)));
        int id=int(surfaces.sample(nearestTex,at/float2(2000.,1200.)).r*255.+.5);
        if(view.curbs.w>.5&&highLoopPaving(at))id=0;
        if(onPass)id=shoulder<=0.?0:!access||shoulder<=1.9?5:6;
        if(onTrail){
            id=5;
            if(trailEdge<0.)for(int zone=0;zone<int(view.trailLimits.w);zone++){
                float4 band=view.trailZones[zone];
                if(trail.x>=band.x&&trail.x<band.y){
                    float border=min(trail.x-band.x,band.y-trail.x);
                    float across=abs(trail.y+.17*sin(.8*trail.x));
                    if(int(band.z)==11){
                        float extent=.29+2.76*ramp(.1,5.7,border)+.29*sin(1.71*trail.x)+.24*sin(.743*trail.x);
                        if(across<=extent)id=11;
                    }else id=int(band.z);
                }
            }
        }
        float2 course=at-view.lane.xy;
        int background=id;
        id=bayType(course,id,view);
        int baseId=id;
        Coat layer=coatAt(baseId,at,N,season,raining);
        id=layer.id;
        float film=layer.film;
        float macro=(m.g-.5)*.362+(low.g-.5)*.32;
        float micro=(n.r-.5)*.52+(m.r-.5)*.21;
        if(ground){
            float nearGrain=ramp(42.,4.,dist);
            float2 gradient=float2(0.);
            // Binder, seams and flecks read at different distances. A
            // rotating pair of samples avoids a repeated square pattern.
            float2 turned=float2(textureAt.x*.8+textureAt.y*.6,textureAt.y*.8-textureAt.x*.6);
            // Coarse chips read on approach, the wearing course and
            // fine grit emerge under the front wheel. The surface map
            // supplies the same binder to all cameras and shadow LODs.
            float4 chip=binder.sample(tile,turned*.247,level(terrainLod+log2(.386f)));
            float4 grit=binder.sample(tile,textureAt*1.03,level(terrainLod+log2(1.634f)));
            float coarse=(chip.b-.482)*.71+(grit.b-.482)*1.17+.076*(grit.a-.537);
            // The first pass shades the material at the pixel centre.
            // Only the narrow edges of dissimilar bays take extra passes.
            float2 radius=clamp((abs(meadowDx)+abs(meadowDy))*(.5f/.397f),.0025f,.33f);
            Surfacing layers=bays?coverage(course,radius,baseId,background,view):
                                     Surfacing{int4(baseId),float4(1.,0.,0.,0.),1};
            float3 sumColor=0.,sumLight=0.;
            float2 slopes=0.,finish=0.;
            for(int i=0;i<layers.count;i++){
                float amount=layers.share[i];
                if(amount==0.f)continue;
                int baseId=layers.section[i];
                Coat current=i>0?coatAt(baseId,at,N,season,raining):layer;
                int id=current.id;
                float film=current.film;
                float3 albedo=0.,added=0.;
                float rough=0.,wet=0.;
                float2 gradient=0.;
                float3 tarmac=float3(.072,.082,.093);
                float seam=0.;
                if(id<=2){
                    float stain=ramp(.213,.752,low.g+.134*(n.g-.5));
                    float seal=m.a*ramp(.251,.649,low.b);
                    float hairline=n.a*ramp(.614,.854,m.g+.17*(low.b-.5));
                    seam=max(seal,hairline*.54)*detail;
                    tarmac*=1.-seam*.547;
                    tarmac*=mix(float3(.902,.921,.953),float3(1.14,1.12,1.046),stain);
                }
                tarmac*=max(.265,1.+macro*1.43+(micro*.668+coarse*.883)*detail);
                tarmac+=.015*(low.b-.5);
                albedo=tarmac;
                rough=.787-.15*seam;
                gradient=((chip.xy-.5)*.136+(grit.xy-.5)*.248)*nearGrain;
                if(id==2){
                    float2 slab=at/float2(7.7,5.3);
                    float2 cuts=abs(fract(slab)-.5)*float2(7.7,5.3);
                    float d=min(cuts.x,cuts.y);
                    float joint=1.-ramp(.006,.026,d+.017*(grit.b-.49));
                    float ox=ramp(.127,.023,d+.081*(chip.b-.482));
                    float wash=.882+.252*grain.sample(tile,(floor(slab)+.5)/32.,level(0)).b;
                    albedo*=float3(2.45,2.18,1.94)*wash*(1.-(.56*joint+.117*ox)*detail);
                    rough=.871-.081*joint;
                }
                if(id==1||id==3||id==4||id==8||id==11){
                    wet=id==4?.57:id==1?.74:.93;
                    albedo*=.58;
                    if(id==3)albedo=float3(.51,.542,.56);
                    if(id==8){
                        // Cloudy inclusions and intersecting fissures beneath
                        // the reflective surface. No seams at the hill crest.
                        float4 plate=aggregate.sample(tile,at*.025+m.gb*.0076,level(terrainLod+log2(.0375f)));
                        float4 cracks2=aggregate.sample(tile,turned*.037,level(terrainLod+log2(.0555f)));
                        float vein=pow(plate.b,3.)*pow(cracks2.a,2.);
                        float cloudy=saturate(.38+macro*2.15+.33*(plate.a-.5)+.46*(m.b-.5));
                        albedo=mix(float3(.092,.205,.270),float3(.434,.612,.693),cloudy);
                        albedo+=float3(.29,.32,.38)*(vein+.26*pow(cracks2.b,5.))*detail;
                        gradient=.016*(plate.xy-.5);
                    }
                    if(id==4)albedo=float3(.14,.151,.158);
                    if(id==11)albedo=float3(.041,.062,.076);
                    rough=.263+(1-wet)*.31;
                    float2 ripple=grain.sample(tile,at*.17,level(terrainLod+log2(.17f))).gb-.5;
                    gradient+=ripple*(id==11?.031:.076);
                }
                if(id==6){
                    albedo=mix(float3(.051,.095,.044),float3(.243,.236,.092),saturate(.20+2.6*(low.g-.37)+m.g-.52));
                    albedo*=1.+micro*.71+macro*.85+coarse*.31;
                    gradient+=.28*(chip.xy-.5)*nearGrain;
                    if(dist<85.){
                        float4 grass=sward.sample(meadowRepeat,P.xy*.397+n.gb*.002,
                                                  gradient2d(meadowDx,meadowDy));
                        float tuft=ramp(85.,19.,dist);
                        gradient+=tuft*.34*(grass.xy-.5);
                        albedo*=max(.25,1.+tuft*(1.37*(grass.b-.48)+.20*(grass.a-.47)));
                        albedo.r+=tuft*.045*(grass.a-.47);
                    }
                    rough=.93;
                }
                if(id==5||id==10){
                    // Loose chips cast small irregular shadows. Dust fills
                    // the hollows on dry gravel and water fills them in mud.
                    float4 pebble=binder.sample(tile,at*.16+(m.gb-.5)*.008,level(terrainLod+log2(.26f)));
                    float loose=saturate(.62+1.24*(m.g-.5)+.94*(n.b-.5));
                    albedo=mix(float3(.124,.09,.062),float3(.346,.265,.182),loose);
                    float sand=1.+1.47*macro+.49*micro+.712*coarse+.91*(pebble.b-.482)+.226*(pebble.a-.537);
                    albedo*=max(.184,sand);
                    float worn=ramp(.488,.627,chip.b)*ramp(.6,.319,pebble.a);
                    albedo=mix(albedo,float3(.223,.21,.186),worn*.46);
                    gradient+=(.418*(chip.xy-.5)+.772*(pebble.xy-.5))*detail;
                    rough=.89;
                    if(id==10){
                        float pool=saturate(.11+.41*loose+2.1*ramp(.54,.91,m.g)-1.9*length(N.xy));
                        albedo*=float3(.458,.386,.33)*(1.-.47*pool);
                        gradient*=.64-.37*pool;
                        wet=.05+.56*pool;rough=.82-.55*pool;
                    }
                }
                if(id==7){
                    float2 blocks=at*float2(4.,6.);
                    float2 q=fract(blocks+float2(.5*fmod(floor(blocks.y),2.),0.))-.5;
                    float edge=max(abs(q.x),abs(q.y));
                    albedo=float3(.146,.152,.145)*(1.+macro+micro)*(1.-.56*ramp(.36,.498,edge)*detail);
                    gradient+=q*detail*ramp(.28,.442,edge)*.87;
                }
                if(id==9){
                    float crust=grain.sample(tile,turned*float2(.18,.63),level(terrainLod+log2(.479f))).b;
                    albedo=float3(.74,.816,.899)*(1.+macro+micro*.28+.15*(crust-.5));
                    gradient+=float2(crust-.5,n.b-.5)*.213*detail;
                    rough=.756;
                }
                if(id==12){
                    float2 q=turned+P.z*float2(.17,.33)+.11*(m.gb-.5);
                    float4 shelf=aggregate.sample(tile,q*float2(.022,.048),level(terrainLod+log2(.056f)));
                    float4 flakes=aggregate.sample(tile,at*.155+(n.gb-.5)*.012,level(terrainLod+log2(.2325f)));
                    float cleft=shelf.b*shelf.b*detail;
                    float inclusion=ramp(.72,.93,n.g+.17*(shelf.a-.5));
                    float band=sin(dot(float3(turned,P.z),float3(3.2,6.1,29.))+.97*m.b+2.5*n.g);
                    float3 base=mix(float3(.091,.099,.098),float3(.292,.248,.199),saturate(shelf.a*.76+macro*1.42+.1));
                    albedo=base*(1.-.57*cleft+.65*(flakes.a-.5)+1.9*macro+.72*micro+.54*coarse+.049*band*detail);
                    albedo+=float3(.19,.178,.168)*inclusion;
                    gradient=((shelf.xy-.5)*.40+(flakes.xy-.5)*.47+(chip.xy-.5)*.48)*detail;
                    rough=.82;
                }
                if(film>0.){
                    float fill=ramp(1.2,2.52,film);
                    float body=ramp(1.78,6.45,film);
                    float slope=ramp(.75,.99,N.z);
                    float swash=fill*(.38+.62*body);
                    float damp=saturate(.49+.87*macro+.064*n.g);
                    float puddle=fill*slope;
                    gradient*=mix(.67,.059,puddle);
                    float2 ripple=grain.sample(tile,at*.32,level(terrainLod+log2(.32f))).gb-.5;
                    gradient+=ripple*mix(.061,.012,puddle);
                    float baseFilm=baseId==1||baseId==11?1.:.43;
                    float3 baseTone=albedo*baseFilm*float3(.88,.965,1.04);
                    albedo=mix(baseTone,float3(.019,.030,.037),swash*.93);
                    rough=mix(.427-.125*damp,.097,puddle);
                    wet=mix(.293+.28*damp,.985,puddle);
                    if(main&&dist<24.&&N.z>.93){
                        float3 wave=capillary(at*2.25,view.weather.y);
                        if(season==2)wave+=capillary(turned*3.51,view.weather.y*1.23+.6);
                        float strength=ramp(23.,5.,dist)*(.14+.86*max(puddle,.19*damp));
                        gradient+=wave.xy*strength*.060;
                        added+=wave.z*strength*float3(.049,.061,.071)*(view.atmosphere.x>=3?.18:1.);
                    }
                }
                sumColor+=amount*albedo;
                sumLight+=amount*added;
                finish+=amount*float2(rough,wet);
                slopes+=amount*gradient;
            }
            albedo=sumColor;added+=sumLight;
            rough=finish.x;wet=finish.y;
            gradient=slopes;
            // The lane limit follows the top of each test module. Short
            // bars at both edges mark the seams without hiding the tire paths.
            if(view.lane.z>0.f && course.x>=-26.f && course.x<=8.f*view.lane.z+30.f &&
               abs(course.y)<view.lane.w+1.f){
                float halfWidth=view.lane.w,edge=abs(course.y);
                float aa=clamp(.0016f*dist,.005f,.17f);
                // Project a pixel onto the road and resolve the two lane
                // axes independently. The longest footprint is downrange.
                float graze=max(.04f,abs(dot(V,N)));
                float2 pix=clamp(aa*(.62f+.68f*abs(V.yx)/graze),.004f,.31f);
                float across=abs(edge-halfWidth-.13f);
                float stripe=ramp(-pix.x,pix.x,across+.068f)-ramp(-pix.x,pix.x,across-.068f);
                bool run=course.x>=0.f&&course.x<8.f*view.lane.z;
                float bay=course.x/view.lane.z;
                float joint=abs(fract(bay+.5f)-.5f)*view.lane.z;
                float stop=abs(course.x-8.f*view.lane.z);
                float indexMark=(1.f-ramp(.13f-pix.y,.13f+pix.y,joint))*ramp(halfWidth-1.f,halfWidth-.88f,edge)
                    *(1.f-ramp(halfWidth+.14f,halfWidth+.28f,edge))*float(bay>-.15f&&bay<8.15f);
                float guide=(1.f-ramp(.041f-aa,.041f+aa,edge))*(1.f-ramp(.29f,.33f,fract(course.x*.25f)));
                float boundary=(1.f-ramp(.17f-pix.y,.17f+pix.y,min(abs(course.x),stop)))*(1.f-ramp(halfWidth,halfWidth+.22f,edge));
                float amount=max(max(stripe,indexMark),max(guide*.56f,boundary));
                if(run&&edge<halfWidth){
                    int j=clamp(int(bay),0,7);
                    int layoutCode=int(view.materials[j>>2][j&3]);
                    float peak=float(layoutCode>>12)*.001f;
                    int kind=(layoutCode>>8)&15;
                    float ahead=fract(bay)*view.lane.z;
                    float tone=(.77f+.21f*n.r)*ramp(96.f,37.f,dist);
                    if(kind==14&&ahead>9.6f){
                        // Flush moving sheet between recessed keepers. Leave the
                        // tire paths free of paint. Arrows ride with the sheet.
                        bool concealed=(layoutCode>>12)==10;
                        float sign=(layoutCode>>12)<10?-1.f:1.f;
                        float travel=view.plateTravel[j>>2][j&3];
                        float carriage=(course.y-travel)*sign;
                        float fore=ahead-14.5f;
                        float ax=abs(fore);
                        float2 filter=min(float2(.24f),pix*1.1f+.0035f);
                        float x=filter.y,y=filter.x;
                        float face=(1.f-ramp(1.16f-x,1.16f+x,ax))*(1.f-ramp(3.50f-y,3.50f+y,edge));
                        float rail=abs(ax-1.28f);
                        float bars=(1.f-ramp(.117f-x,.117f+x,rail))*(1.f-ramp(3.93f-y,3.93f+y,edge));
                        float ends=ramp(3.5f-y,3.5f+y,edge)*(1.f-ramp(3.94f-y,3.94f+y,edge))
                            *(1.f-ramp(1.43f-x,1.43f+x,ax));
                        float gap=(1.f-ramp(.021f-x,.021f+x,rail))*(1.f-ramp(3.9f-y,3.9f+y,edge));
                        float border=max(bars,ends);
                        float3 steel=float3(.22f,.251f,.287f);
                        float3 coal=float3(.014f,.019f,.027f);
                        float3 heat=float3(1.f,.31f,.012f);
                        float3 amber=float3(1.f,.69f,.064f);
                        float3 enamel=float3(.959f,.959f,.86f);
                        float grainStrength=.78f+.27f*n.r;
                        float wear=ramp(53.f,13.f,dist);
                        float seam=ramp(.031f+x,.031f-x,abs(rail-.094f));
                        float2 hole=float2((fract(course.y*1.7f+.5f)-.5f)/1.7f,rail-.063f);
                        float stud=1.f-ramp(.026f-aa,.026f+aa,length(hole));
                        float slot=fract((ahead+course.y*.52f)*2.65f);
                        float yellow=(ramp(.09f,.18f,slot)-ramp(.58f,.67f,slot))*wear+.48f*(1.f-wear);
                        float3 rails=mix(steel,coal,max(seam*.37f,stud*.94f)*wear);
                        rails=mix(rails,mix(coal,amber,yellow),ends);
                        rails=mix(rails,coal,gap);
                        albedo=mix(albedo,rails*grainStrength,border*tone);
                        rough=mix(rough,.32f+.17f*n.r,border*tone);
                        metal=mix(metal,.64f,bars*tone);
                        gradient.x+=.62f*(fore<0.f?-1.f:1.f)*(rail-.046f)*bars*wear;
                        float offset=abs(carriage);
                        float chevron=abs(fract((carriage+ax*.68f)*1.62f+.5f)-.5f);
                        float aaArrow=min(.32f,.007f+(y+.68f*x)*1.48f);
                        float ink=1.f-ramp(.14f-aaArrow,.14f+aaArrow,chevron);
                        float paint=ramp(.81f+x,.81f-x,ax)*ramp(1.14f+y,1.14f-y,abs(offset-2.41f))*
                            (1.f-ramp(3.46f-y,3.46f+y,offset));
                        float badge=ramp(.88f+x,.88f-x,ax)*ramp(.51f+y,.51f-y,offset);
                        float single=1.f-ramp(.108f-y,.108f+y,abs(carriage+.62f*ax-.26f));
                        if(concealed){
                            ink=1.f-ramp(.14f-aaArrow,.14f+aaArrow,abs(fract(offset*1.62f+.5f)-.5f));
                            single=1.f-ramp(.09f-y,.09f+y,abs(offset+.62f*ax-.36f));
                        }
                        float3 strip=mix(coal,heat,ink);
                        albedo=mix(albedo,strip*grainStrength,paint*tone*face);
                        albedo=mix(albedo,mix(coal,enamel,single)*grainStrength,badge*face*tone);
                        // A pair of fixed lead-in marks gives the driver a
                        // warning even with the bumper camera selected.
                        float lead=ramp(.38f+x,.38f-x,abs(fore+3.13f))*
                                   ramp(.63f+y,.63f-y,abs(edge-2.67f));
                        float arrow=1.f-ramp(.096f-x,.096f+x,abs(abs(fore+3.13f)*1.4f+
                                         (edge-2.67f)*sign*(course.y>0.f?1.f:-1.f)-.26f));
                        if(concealed)arrow=1.f-ramp(.105f-x,.105f+x,abs(fore+3.13f));
                        albedo=mix(albedo,mix(coal,amber,arrow)*grainStrength,lead*tone);
                        amount*=1.f-max(border,face);
                    }else if(kind==15){
                        // Four independent flush conveyors. The trim belongs
                        // to the pit. Ribs and timing bars ride with the belt.
                        int rig=layoutCode>>12;
                        int k=(ahead<8.f?2:0)+(course.y<0.f?1:0);
                        bool free=(rig&(1<<k))!=0;
                        float longitudinal=abs(ahead-8.f)-3.14f;
                        float lateral=edge-.79f;
                        float dx=abs(longitudinal)-3.f,dy=abs(lateral)-.63f;
                        float2 filter=min(float2(.21f),pix.yx+.0015f);
                        float blur=dx>dy?filter.x:filter.y;
                        float gap=max(dx,dy);
                        float cover=ramp(.122f+blur,.122f-blur,gap);
                        float coat=ramp(.114f+blur,.114f-blur,gap)-ramp(.071f+blur,.071f-blur,gap);
                        float dashed=ramp(.36f,.51f,fract((ahead+edge)*1.6f));
                        float3 white=float3(.83f,.85f,.81f);
                        float3 warm=float3(.99f,.49f,.024f);
                        float3 signal=(rig&16)!=0?float3(1.f,.177f,.023f):warm;
                        float3 steel=float3(.185f,.231f,.271f),dark=float3(.013f,.019f,.027f);
                        float worn=ramp(45.f,8.f,dist);
                        float grain=.8f+.24f*n.r;
                        if(free&&gap<.36f){
                            float face=ramp(blur,-blur,gap);
                            float border=saturate(cover-face);
                            float bevel=ramp(.009f+blur,.009f-blur,abs(gap-.038f));
                            float seam=ramp(.031f+blur,.031f-blur,abs(gap-.011f));
                            float studs=length(float2(fract((longitudinal+.375f)*2.f)-.5f,
                                                (dy-.077f)*2.f));
                            float stud=ramp(.045f+2.f*aa,.045f-2.f*aa,studs)*worn;
                            float bolt=ramp(.021f+2.f*aa,.021f-2.f*aa,studs)*worn;
                            float3 frameColor=mix(steel,dark,.78f*seam);
                            frameColor+=.18f*bevel*worn;
                            frameColor=mix(frameColor,white,stud*.55f);
                            frameColor=mix(frameColor,dark,bolt);
                            float ends=ramp(-.02f-filter.x,.015f+filter.x,dx);
                            float phase=fract((ahead+course.y)*3.2f+.1f);
                            float stripe=(ramp(.16f,.22f,phase)-ramp(.62f,.68f,phase))*worn+.46f*(1.f-worn);
                            frameColor=mix(frameColor,mix(dark,signal,stripe),ends);
                            albedo=mix(albedo,grain*frameColor,border*tone);
                            rough=mix(rough,.31f+.18f*n.r,border*tone);
                            metal=mix(metal,.72f,border*tone);
                            float bar=ahead-view.beltTravel[j][k];
                            float rib=abs(fract(bar*10.f+.5f)-.5f)*.1f;
                            float groove=ramp(.006f+filter.x,.006f-filter.x,rib)*ramp(.044f,.013f,filter.x);
                            float3 belt=mix(dark,albedo,.39f);
                            belt*=1.f-.71f*groove;
                            float outer=ramp(.49f-filter.y,.49f+filter.y,abs(lateral));
                            float tick=abs(fract(bar*(4.f/3.f)+.5f)-.5f)*.75f;
                            float mark=ramp(.075f+filter.x,.075f-filter.x,tick);
                            float line=abs(fract(bar/3.f+.5f)-.5f)*3.f;
                            float tab=ramp(.061f+filter.x,.061f-filter.x,line);
                            belt=mix(belt,grain*white,outer*mark*.87f);
                            belt=mix(belt,grain*signal,tab*.92f);
                            albedo=mix(albedo,belt,tone*face);
                            rough=mix(rough,.68f+.22f*n.r,face*tone);
                            gradient.x+=sign(fract(bar*10.f+.5f)-.5f)*groove*face*.17f;
                            amount*=1.f-cover;
                        }else if(!free){
                            // An intermittent witness line marks a solid pad.
                            albedo=mix(albedo,white,coat*mix(.5f,dashed,worn)*.79f*tone);
                        }
                        float rail=ramp(.116f+filter.y,.116f-filter.y,abs(edge-1.81f))*
                                   ramp(3.13f+filter.x,3.13f-filter.x,abs(longitudinal));
                        float light=ramp(.164f+filter.x,.164f-filter.x,abs(abs(longitudinal)-2.84f));
                        float3 code=free?signal:float3(.12f,.72f,.67f);
                        albedo=mix(albedo,mix(dark,code,.42f+.57f*light)*grain,rail*tone);
                    }else if(kind==12||kind==13){
                        // Shoulder beads and the packed face receive different
                        // light. Read height from the solved terrain itself.
                        float rise=ramp(0.f,1.75f,ahead)*ramp(16.f,14.25f,ahead)*
                                   ramp(halfWidth,halfWidth-.5f,edge);
                        float cut=in.stress.z>.5f?in.uv.y:0.f;
                        float packedDepth=ramp(.0002f,.032f,cut);
                        float raised=ramp(.0003f,.012f,-cut);
                        float widthBand=ramp(2.62f,2.7f,edge)*(1.f-ramp(2.78f,2.83f,edge));
                        albedo*=1.f-(id==9?.465f:.44f)*packedDepth+.22f*raised;
                        if(kind==12&&dist<22.f&&cut>.00015f){
                            float2 direction=in.stress.xy;
                            float clarity=length(direction);
                            float2 axis=direction/max(.0001f,clarity);
                            float2 lateral=float2(-axis.y,axis.x);
                            float offset=in.uv.x+.005f*(n.r-.5f);
                            float patch=ramp(.135f,.098f,abs(offset))*ramp(.002f,.021f,cut);
                            float detailLevel=patch*ramp(.36f,.88f,clarity)*ramp(18.f,4.f,dist);
                            // The line comes from the actual rut, while the
                            // grooves are an illustrative passenger tire.
                            float along=abs(axis.x)>.707f?course.x:course.y;
                            float grooves=abs(fract(offset*21.7f)-.5f)*.04608f;
                            float rib=1.f-ramp(.0021f,.0062f,grooves);
                            float phase=(along+.40f*abs(offset)+.009f*n.g)*12.3f;
                            float lamella=abs(fract(phase)-.5f);
                            float sipe=(1.f-ramp(.026f,.089f,lamella))*ramp(.016f,.090f,abs(offset));
                            float ridge=max(sipe,rib);
                            float side=sign(fract(offset*21.7f)-.5f);
                            float slope=(ramp(.0001f,.0028f,grooves)-ramp(.0028f,.0072f,grooves))*side;
                            float crosscut=sign(fract(phase)-.5f)*sipe;
                            float3 compactTone=id==9?float3(.71f,.82f,.92f):float3(.72f,.62f,.53f);
                            albedo*=mix(float3(1.f),compactTone,detailLevel*(1.f-.72f*ridge));
                            albedo*=1.f+detailLevel*(.40f*ridge-.07f);
                            gradient+=detailLevel*(lateral*slope*.41f+axis*crosscut*.22f);
                            rough=mix(rough,id==9?.44f:.35f,patch*.47f);
                        }
                        albedo=mix(albedo,kind==12?float3(.97f,.4f,.02f):float3(.65f,.73f,.78f),
                                   widthBand*rise*tone);
                    }else if(kind>0&&P.z>.0001f){
                        // Paint follows actual relief height. Fine washboards
                        // get one bar per crest. Large launches get arrows
                        // that read from further away than the shadow.
                        float lift=saturate(P.z/max(peak,.001f));
                        float road=ramp(.015f,.22f,lift);
                        float ridge=ramp(.67f,.83f,lift);
                        float h=abs(fract((ahead+edge*.58f)*.48f)-.5f);
                        float arrow=(1.f-ramp(.117f-aa*.45f,.13f+aa*.45f,h));
                        float sideBand=ramp(1.43f,1.53f,edge)*(1.f-ramp(2.16f,2.24f,edge));
                        float fine=1.f-ramp(33.f,73.f,dist);
                        float edgeBar=sideBand*road;
                        float crest=ridge*(1.f-ramp(2.2f,2.34f,edge));
                        float highlight=kind==1||kind==2?
                            max(road*arrow*(.36f+.48f*sideBand),crest*.31f):
                            kind==4?crest*.46f*fine:max(crest*.61f,edgeBar*arrow);
                        float3 warm=float3(.99f,.439f,.039f);
                        float3 tar=float3(.027f,.032f,.037f);
                        float strength=baseId>=5&&baseId!=7?.57f:1.f;
                        albedo=mix(albedo,tar,.7f*edgeBar*tone*strength);
                        albedo=mix(albedo,warm,highlight*tone*strength);
                    }
                    if(ahead<3.24f&&edge>2.05f&&dist<96.f){
                        float2 glyph=float2((course.y>0.f?2.99f:-2.99f)-course.y,ahead-1.695f);
                        float2 side=abs(glyph)-float2(.623f,1.21f);
                        float ink=bayDigit(glyph,j,min(float2(.259f),pix*1.14f+.0036f));
                        float2 plateFilter=min(float2(.302f),pix*1.52f+.0035f);
                        float2 cover=1.f-smoothstep(-plateFilter,plateFilter,side);
                        float fill=cover.x*cover.y*tone;
                        float3 base=float3(.025f,.039f,.046f);
                        albedo=mix(albedo,mix(base,float3(.96f,.962f,.9f),ink),fill);
                    }
                }
                float3 line=run&&fract(bay*.5f)<.5f?float3(1.f,.336,.032):float3(.88,.9,.865);
                if(indexMark>0.f||guide>0.f)line=float3(.88,.9,.865);
                if(boundary>0.f)line=stop<1.f?float3(.06,.815,.55):float3(.995,.33,.06);
                albedo=mix(albedo,line*(.79f+.19f*n.r),saturate(amount)*ramp(138.f,72.f,dist));
            }
            if(onTrail){
                // The two shallow grooves follow the same wandering
                // centre as the physical cuts. Catch afternoon light
                // on the compacted tread and the loose fan at each edge.
                float s=trail.x;
                float transverse=trail.y+.16*sin(.171*s);
                float fromWheel=abs(abs(transverse)-.844);
                float rut=ramp(.72,.107,fromWheel+.386*(n.g-.5)+.22*(chip.b-.482));
                float shoulder=ramp(-.87,.8,trailEdge-ragged+.38*(low.r-.5));
                float furrow=ramp(.314,.068,abs(trailEdge-.76+.11*(m.r-.5)));
                float wear=ramp(132.,46.,dist);
                float ochre=ramp(.32,.68,m.r+.67*(n.b-.5));
                if(baseId==5||baseId==10){
                    float damp=baseId==10?.89:raining?.578:.114;
                    float path=rut*(.54+.35*ochre);
                    if(season==3)albedo*=1.-.25*path;
                    else{
                        float fans=ramp(.31,.67,abs(transverse)+.41*(m.g-.5));
                        float gritLine=ramp(.73,.15,fromWheel+.29*(n.b-.5))*ramp(.44,.67,low.g+.177*(m.b-.5));
                        albedo*=.93-path*(.222+.397*damp)-.236*furrow+.115*fans+.104*gritLine;
                        albedo*=mix(float3(1.),float3(.536,.55,.48),shoulder);
                        if(baseId==5)albedo*=mix(float3(1.,.945,.902),float3(.938,1.07,1.173),ochre);
                        rough=mix(rough,.64-.49*damp,wear*path*.66);
                        wet=max(wet,path*wear*damp*.79);
                    }
                }
                if(season<3){
                    float rim=ramp(-.35,1.39,trailEdge-ragged+.51*(chip.r-.5)+.46*(m.r-.5));
                    float3 bank=mix(float3(.069,.048,.03),float3(.132,.137,.044),ochre)*(.82+.53*coarse+.86*micro);
                    albedo=mix(albedo,bank,rim*.79);
                    if(baseId==11&&id==11){
                        float broken=ramp(.351,.758,m.g+.46*(n.g-.5)+.29*(low.b-.5));
                        albedo=mix(albedo,float3(.135,.094,.047),.38+.311*broken);
                        wet*=.80-.308*broken;
                    }
                }
                float crossing=min(abs(s-view.trailLimits.x),abs(s-view.trailLimits.y));
                float da=trailAA.x;
                float gate=(1.-ramp(.42-da,.42+da,crossing))*ramp(-.02,-.26,trailEdge);
                float spacing=(view.trailLimits.y-view.trailLimits.x)/6.;
                float meter=s-view.trailLimits.x;
                float proximity=abs(fract(meter/spacing+.5)-.5)*spacing;
                float post=1.-ramp(.173-da,.173+da,proximity);
                post*=ramp(.186-trailAA.y,.186+trailAA.y,abs(fract(trail.y*.832+.5)-.5));
                post*=step(.5*spacing,meter)*step(meter,5.5*spacing)*ramp(-.12,-.33,trailEdge);
                float tiles=step(.5,fract(.5*(floor(trail.y*2.381)+floor(s*2.381))));
                float3 tape=mix(float3(.092,.086,.073),float3(.983,.959,.817),tiles);
                float3 paint=mix(tape,float3(.998,.536,.071),post);
                float ink=saturate(max(gate,post)*(.92+.343*(n.b-.5)+.383*coarse));
                albedo=mix(albedo,paint,ink*ramp(158.,57.,dist)*(season==3?.57:1.));
            }
            if(onPass&&baseId==5&&season<3){
                float band=ramp(.21,1.98,shoulder-fray);
                float frost=ramp(291.,413.,P.z+64.*(low.b-.5)+57.*(m.b-.5));
                albedo*=mix(float3(.82,.89,.93),float3(.56,.64,.74),band);
                albedo=mix(albedo,float3(.685,.742,.85),frost*band*(.43+.4*m.g));
                albedo*=1.-.24*ramp(.28,.04,abs(shoulder-.71+.12*(low.b-.5)));
            }
            if(onPass&&baseId==0){
                float across=abs(route.y);
                // Bitumen joints and burnished stone on both tire paths.
                float aa=clamp(.65*fwidth(route.y),.004,.24);
                float longitudinal=clamp(.56*fwidth(route.x),.006,.49);
                float drift=.16*(m.g-.5)+.28*(low.b-.5);
                float track=abs(abs(across-2.16+drift)-.795);
                float polish=ramp(.67,.08,track)*(1.-ramp(-212.,-42.,route.x-view.passLimits.z));
                float seal=ramp(.062+aa,.003,abs(across-2.08+.053*(n.g-.5)));
                float verge=ramp(passWidth-.65,passWidth,across+.24*(m.g-.5));
                float gritLine=ramp(passWidth-.192,passWidth,across+.114*(chip.b-.482)+.084*(n.g-.5));
                float rubbed=polish*(.706+.43*m.b+.142*(.53-chip.a));
                float wear=ramp(.42,.626,m.g+.139*(n.b-.5));
                albedo*=1.-.216*rubbed-.266*seal+.155*verge-.061*wear;
                if(id<=1)albedo=mix(albedo,float3(.17,.142,.118),gritLine*detail*.52);
                rough=mix(rough,rough*.78,saturate(rubbed+.16*seal));
                gradient*=1.-.236*rubbed;
                if(season!=3){
                    float border=1.-ramp(.071-aa,.071+aa,abs(across-passWidth+.257));
                    float dash=abs(fract(route.x/8.4+.5)-.5)*8.4;
                    float line=(1.-ramp(.079-aa,.079+aa,across))*(1.-ramp(1.71-longitudinal,1.71+longitudinal,dash));
                    line*=1.-ramp(-112.,-62.,route.x-view.passLimits.z);
                    float station=min(abs(route.x-view.passLimits.x),abs(route.x-view.passLimits.y));
                    float gate=1.-ramp(.52-longitudinal,.52+longitudinal,station);
                    float tiles=step(.5,fract(.5*(floor(route.y*2.)+floor(route.x*2.))));
                    float3 paint=mix(float3(.87,.86,.784),float3(1.,.486,.05),line);
                    paint=mix(paint,mix(float3(.017),float3(.97,.982,.949),tiles),gate);
                    float spacing=(view.passLimits.y-view.passLimits.x)/6.;
                    float arc=route.x-view.passLimits.x;
                    float proximity=abs(fract(arc/spacing+.5)-.5)*spacing;
                    float ticks=abs(fract(route.y*.873+.5)-.5);
                    float split=1.-ramp(.145-longitudinal,.145+longitudinal,proximity);
                    split*=ramp(.24-aa,.24+aa,ticks);
                    split*=step(.5*spacing,arc)*step(arc,5.5*spacing);
                    paint=mix(paint,float3(.20,.87,.79),split);
                    float amount=max(max(line,border),max(gate,split))*ramp(235.,79.,dist);
                    float chalk=ramp(.624,.462,m.g+.156*(n.b-.5)+.226*(chip.b-.482));
                    float opacity=(.831+.163*n.r+.151*coarse-.137*chalk)*(season==4?.43:raining?.65:1.);
                    float film=amount*opacity;
                    roadBeads=saturate(film)*.82;
                    albedo=mix(albedo,paint,saturate(film));
                }
            }
            // The curb face is almost vertical. Project aggregate along its
            // length and height so the stones don't stretch into streaks.
            if(P.x>=1122.98&&P.x<=1127.62&&abs(N.z)<.87&&
               (abs(P.y-390.)<2.4||abs(P.y-350.)<2.4)){
                float2 face=float2(P.x-1123.+.16*P.y,P.z);
                float4 grit=aggregate.sample(tile,face*3.47);
                float block=abs(fract((P.x-1123.)*(6./4.6)+.5)-.5);
                float joint=1.-ramp(.001,.009,block);
                float shade=(.67+.33*ramp(0.,.048,P.z))*(1.-joint*.42*detail);
                float3 concrete=float3(.349,.332,.307)*shade*(1.+.46*(grit.a-.5)-.28*grit.b);
                albedo=mix(albedo,concrete,ramp(.87,.41,abs(N.z)));
                N=normalize(N+float3(grit.x-.5,0.,grit.y-.5)*.147*detail);
                gradient=0.;rough=.85;
            }
            N=normalize(N+float3(gradient,0.));
        }else{
            float grainAmt=(n.r-.5)*.62+macro;
            albedo*=1.+detail*grainAmt;
            if(kind==WetMark)wet=.52;
            if(kind==TrailMark){
                float side=abs(in.uv.x-.5)*2.;
                float roughEdge=.067*(n.g-.5)+.22*(n.r-.5);
                float rim=ramp(.997,.57,side+roughEdge);
                float tread=ramp(.071,.155,abs(fract(in.uv.x*4.+.5)-.5));
                float amount=alpha*rim*(.72+.28*tread)*ramp(135.,44.,dist)*(.87+.26*n.b+roughEdge);
                float brightness=view.atmosphere.x==4?.29:view.atmosphere.x==3?.56:view.atmosphere.x==1?.88:1.;
                return detailColor(float4(color*brightness,amount),view);
            }
            if(kind==Marking||kind==WetMark){
                float missing=ramp(.539,.743,m.g+.261*(n.r-.513)+.15*(n.g-.51));
                albedo*=1.-.334*detail*missing;
                roadBeads=.406*(1.-missing);
            }
            rough=.69;
            if(season==3&&id==9){
                albedo=mix(albedo,float3(.716,.78,.85),saturate(.407+.46*macro+.13*n.g));
                alpha*=.76;
            }else if(season==4){
                albedo=mix(albedo,float3(.34,.52,.62),.146);wet=.49;rough=.316;
            }else if(raining){
                albedo*=.72;
                wet=max(wet,.36+.467*ramp(1.2,2.52,film));rough=.274;
            }
        }
        ambient=groundAO(P,N,view);
        float contact=at.y>1200.?0.:surfaces.sample(image,at/float2(2000.,1200.)).g;
        ambient*=1.-contact*.84;
        albedo*=1.-contact*.49;
    }else if(kind==Body){
        albedo=srgb(view.paint.rgb);
        coat=.95;metal=.445;rough=.353;
        float metallic=grain.sample(tile,(in.local.xy+in.local.z*.415)*4.3).r;
        albedo*=1.+(metallic-.5)*.064;
        ambient=.44+.56*ramp(.12,.79,in.local.z);
        if((view.filmInfo.x>.002||raining)&&in.ghost<.5){
            float density=dist*view.filmInfo.y*length(view.up.xyz)*rsqrt(max(.174,dot(N,V)));
            roadSpray(in.local,carrier,density,view,grain,albedo,rough,coat,metal);
        }
        if(raining&&dist<8.&&in.ghost<.5&&!insideCover)
            droplets(in.local,P,(season==1?.68:1.)*ramp(8.,4.,dist),view.weather.y,N,albedo,rough);
    }else if(kind==BlackGlass||kind==Glass||kind==Lens||kind==Cover||kind==Mirror){
        metal=kind==Lens?.24:.08;coat=kind==Lens?.8:1.;rough=.119;
        if(kind==Cover){albedo=float3(.013,.016,.019);alpha*=.094+.27*pow(1.-saturate(dot(N,V)),3.);}
        if(kind==Glass){
            albedo=float3(.0036,.012,.014);
            alpha*=glazing(in.local,group,saturate(dot(N,V)),albedo);
        }
        if(kind==BlackGlass)albedo=float3(.012,.017,.024);
    }else if(kind==Chrome||kind==WheelMetal||kind==Rotor||kind==Rim||kind==RimBlack){
        metal=kind==RimBlack?.083:kind==Rim?.29:.84;
        rough=kind==Chrome?.158:kind==Rotor?.49:kind==Rim?.52:.29;
        coat=kind==RimBlack?.368:kind==Rim?.06:.155;
        if(kind==Rim||kind==RimBlack){
            ambient=.63+.37*ramp(.065,.102,in.local.y);
            if(kind==Rim){albedo*=1.53;metal=.13;coat=.026;}
            if(in.damage.y>.001){
                float3 n=grain.sample(tile,in.local.xz*float2(6.,23.)).rgb;
                float scuff=ramp(.009,.051,in.damage.y)*ramp(.38,.75,n.r);
                albedo=mix(albedo,float3(.46,.45,.43),scuff);
                rough+=.18*scuff;
            }
        }
        if(kind==Rotor){
            ambient=.42;metal=.59;
            added+=float3(2.8,.29,.037)*pow(in.damage.w,2.);
        }
    }else if(kind==Rubber||kind==TyreLetter){
        float d=length(in.local.xz);
        float tread=smoothstep(.22,.316,d);
        rough=.77;ambient=.62+.38*tread;
        float angle=atan2(in.local.z,in.local.x);
        float rib=ramp(.245,.251,d)*ramp(.274,.268,d);
        albedo*=1.+.204*rib*cos(192.*angle);
        albedo*=1.+.21*(grain.sample(tile,in.local.xz*1.8).r-.5);
        if(in.code==0&&in.stress.w>.99&&kind==Rubber){
            float remaining=saturate(in.stress.x);
            float wetness=saturate(in.stress.z);
            float soil=saturate(in.stress.y);
            float rubberBand=ramp(.293,.327,d);
            float s=in.local.y;
            float cut=(1.-landHeight(d,s))*rubberBand;
            float edge=0.;
            bool molded=in.stress.w>1.5&&in.uv.x<-.5;
            if(molded){
                cut=(1.-saturate(in.uv.y))*rubberBand*ramp(.104,.098,abs(s));
                float a=angle*30.55775-abs(s)*52.;
                float fd=min(.5,fwidth(a)*.59);
                float triangleWave=2.*abs(fract(s*153.)-.5);
                float slit=abs(fract(a+.13*triangleWave)-.5);
                if(in.stress.w<3.5&&in.uv.x> -1.5){
                    edge=(1.-ramp(.033-fd,.041+fd,slit))*ramp(.38,.08,fd)*ramp(.83,.99,in.uv.y)*.87;
                }
                if(in.uv.x< -1.5){
                    float metalHead=ramp(.12,.77,remaining);
                    metal=.81*metalHead;
                    rough=mix(.78,.32,metalHead);
                    albedo=mix(float3(.018),albedo,metalHead);
                }
            }else if(dist<8.&&d>.294){
                // Stagger the shoulders. Filter the high-frequency cuts
                // before they can strobe in the chase camera.
                float lane=abs(s);
                float slide=angle*9.867606+lane*11.05+.49*step(0.,s);
                float aa=min(.5,fwidth(slide)*.57);
                float band=ramp(.058,.067,lane)*ramp(.112,.101,lane);
                float lug=abs(fract(slide+.5)-.5);
                float blade=abs(fract(slide*2.0+.16+s*15.)-.5);
                float wide=1.-ramp(.066-aa,.066+aa+.003,lug);
                float narrow=1.-ramp(.039-aa,.039+aa+.003,blade);
                edge=wide*band+narrow*.72*ramp(.064,.054,lane)*ramp(.018,.026,lane);
                edge*=ramp(.465,.078,aa)*ramp(7.5,2.,dist);
                albedo+=float3(.012,.012,.013)*ramp(.25,.05,abs(lug-.137))*band*remaining*ramp(.31,.081,aa);
            }
            float narrow=saturate(cut+edge)*ramp(0.,.64,remaining);
            albedo*=1.-.713*narrow;
            albedo*=1.+.33*ramp(.88,.09,remaining)*rubberBand;
            rough-=.144*(1.-remaining)*rubberBand;
            if(wetness>0.){
                float wetTire=wetness*(.35+.65*ramp(.244,.331,d));
                albedo*=1.-.42*wetTire;
                rough=mix(rough,.336,wetTire);
                coat=.37*wetTire;
            }
            if(in.stress.z<0.||soil>.025){
                bool snow=in.stress.z<0.;
                float cover=snow?.58:soil;
                float speck=grain.sample(tile,(in.local.xy+in.local.z*.48)*3.3).g;
                float opacity=cover*(.18+.82*ramp(.29,.329,d))*(.16+.75*narrow+.27*ramp(.53,.71,speck));
                albedo=mix(albedo,snow?float3(.746,.789,.812):float3(.146,.088,.036),saturate(opacity));
            }
        }
        bool inspectCasing=in.damage.w>1.5&&in.code==0&&in.stress.w>.99&&kind==Rubber;
        if(inspectCasing&&in.damage.w>2.5){
            // Angle in the undeformed rubber. When the wheel spins by
            // phase, (sin(phase), -cos(phase)) meets the ground on
            // either axle. These are the solver's same 32 wear bins.
            float cell=fract(angle*.15915494309f+.75f)*32.f;
            uint tire=uint(clamp(in.damage.x+.5f,0.f,3.f));
            float loss=float(view.wear[min(uint(cell),31u)][tire]);
            float3 color=mix(float3(.018,.58,.54),float3(.88,.81,.24),ramp(.5,22.,loss));
            color=mix(color,float3(1.,.275,.017),ramp(22.,65.,loss));
            color=mix(color,float3(.995,.039,.123),ramp(65.,125.,loss));
            color=mix(color,float3(1.,.045,.56),ramp(125.,205.,loss));
            float line=ramp(.009,.051,.5-abs(fract(cell)-.5));
            float strength=mix(.19,1.,ramp(.246,.309,d))*mix(.39,1.,line);
            strength*=clamp(.65+.35*tread+albedo.r*1.6,.6,1.3);
            albedo=.31*color*strength;added=.56*color*strength;
            metal=.02;rough=.68;coat=0.;
        }else if(inspectCasing){
            // The three plateaus have the actual temperature of each
            // strip. Narrow boundaries keep the shoulders identifiable.
            float y=in.local.y;
            float t=y<-.03875?in.damage.x:y>.03875?in.damage.z:in.damage.y;
            float3 color=mix(float3(.253,.053,.97),float3(.025,.25,.96),ramp(-20.,0.,t));
            color=mix(color,float3(.014,.693,.94),ramp(0.,20.,t));
            color=mix(color,float3(.015,.862,.438),ramp(20.,40.,t));
            color=mix(color,float3(.699,.899,.085),ramp(40.,60.,t));
            color=mix(color,float3(1.,.51,.031),ramp(60.,80.,t));
            color=mix(color,float3(1.,.076,.042),ramp(80.,100.,t));
            color=mix(color,float3(.99,.026,.338),ramp(100.,120.,t));
            color=mix(color,float3(.88,.058,.72),ramp(120.,155.,t));
            color=mix(color,float3(1.,.51,.91),ramp(155.,180.,t));
            float stripe=ramp(.0006,.0023,abs(abs(y)-.03875));
            float sh=clamp(.65+.35*tread+albedo.r*1.6,.6,1.3);
            float shoulder=ramp(.253,.327,d);
            float strength=mix(.22,1.,shoulder)*mix(.165,1.,stripe)*sh;
            albedo=.31*color*strength;added=.56*color*strength;
            metal=.02;rough=.68;coat=0.;
        }else if(in.damage.y>.001){
            float scuff=ramp(.012,.085,in.damage.y)*ramp(.21,.72,grain.sample(tile,in.local.xz*6.3).r);
            albedo+=float3(.08,.069,.056)*scuff;
        }
    }else if(kind==Brushed){
        float2 uv=float2(in.local.y,in.local.x+in.local.z);
        float ridges=grain.sample(tile,uv*float2(.33,9.3)).r;
        albedo*=.855+.294*ridges;
        metal=.70;rough=.41+.127*ridges;coat=.092;
    }else if(kind==BeadFoam){
        float3 flecks=grain.sample(tile,(in.local.yz+in.local.x*float2(-.15,.85))*3.9).rgb;
        albedo*=.68+.54*flecks.x+.22*flecks.y;
        metal=.025;rough=.87;coat=.03;
    }else if(kind==Fins||kind==ScreenMesh){
        float2 uv=in.uv;
        if(kind==Fins){
            // Flat tubes and concertina fins at two independent pitches.
            float2 q=uv*float2(265.,32.);
            float2 strength=1.-ramp(.156,.66,max(fwidth(q.x),fwidth(q.y)));
            strength.y=1.-ramp(.136,.71,fwidth(q.y));
            float tube=1.-ramp(.09,.17,abs(fract(q.y)-.5));
            float fins=.5+.5*cos(6.283185*q.x+2.6*fract(q.y));
            float reflection=mix(.39,.17+.39*mix(.5,fins,strength.x),strength.y);
            albedo*=mix(reflection,1.,tube*strength.y);
            metal=.51;rough=.53-.24*strength.y*tube;ambient=.81;
        }else{
            float2 q=uv*float2(79.,20.);
            float2 grid=float2(q.x+q.y,q.y-q.x);
            float density=min(abs(fract(grid.x)-.5),abs(fract(grid.y)-.5));
            float wire=1.-ramp(.035,.124,density);
            albedo*=mix(.53,.19+wire,1.-ramp(.17,.61,max(fwidth(grid.x),fwidth(grid.y))));
            metal=.31;rough=.59;
        }
    }else if(kind==Conduit){
        float u=in.uv.y/.0039;
        float edge=1.-ramp(.18,.54,fwidth(u));
        float band=edge*cos(u*6.283185);
        rough=.42-.13*band;metal=.14;coat=.29+.18*band;
        albedo*=1.+.54*band+.08*(grain.sample(tile,in.local.yz*4.9).g-.5);
        ambient=.83+.17*band;
    }else if(kind==Airbag){
        float2 uv=in.uv;
        // Interleaved warp and weft, faded as they approach a pixel.
        float2 across=uv*float2(1430.,398.);
        float2 safe=1.-smoothstep(.19,.62,fwidth(across));
        float2 weave=cos(across*6.283185)*safe;
        albedo*=1.+.037*(weave.x+weave.y)+.065*(grain.sample(tile,uv*float2(2.4,.62)).b-.5);
        rough=.89;ambient=.91;
        added+=float3(.047,.048,.052)*pow(1.-saturate(dot(N,V)),3.);
    }else if(pressing){
        albedo=srgb(view.paint.rgb)*.91;
        coat=.33;metal=.27;rough=.451;
    }else if(kind==Interior&&group==12){
        float noise=grain.sample(tile,(in.local.xy+in.local.z*.42)*6.8).b;
        albedo=float3(.032,.036,.042)*(.929+noise*.135);
        coat=.107;ambient=.79;rough=.59;metal=.11;
    }else if(kind==Interior||kind==Fabric||kind==Leather){
        ambient=.89;rough=kind==Leather?.61:.84;
        albedo*=1.+(grain.sample(tile,(in.local.xy+in.local.z*.66)*2.1).r-.5)*(kind==Fabric?.52:.16);
    }else if(kind==Trim){
        rough=insideCover?.77:.41;metal=insideCover?.025:.32;coat=insideCover?0.:.13;
        // Three optical cells sit behind the front cover. Evaluate
        // their apertures on the existing recessed faces so the trim,
        // hood and lamp carrier can occlude them independently.
        if(group==9&&view.lights.w>.001&&!rival){
            float sy=abs(in.local.y);
            float backing=in.local.x+.625*sy;
            if(backing>3.78&&backing<3.812&&sy>.532&&sy<.693){
                int cell=sy<.588?0:sy<.632?1:2;
                float2 offset=float2(sy-.565-.044*cell,in.local.z-.668-.007*cell);
                offset.y-=.14*offset.x;
                float2 size=cell==2?float2(.021,.0138):float2(.0192,.009+.003*cell);
                float2 q=offset/size;
                float r=dot(q,q);
                float pupil=1.-ramp(.64,1.04,r);
                int index=in.local.y<0.?1:0;
                float3 toward=bodyVector(view,V);
                float axial=saturate(dot(toward,view.projector[index*3].xyz));
                float above=dot(toward,view.projector[index*3+2].xyz);
                float high=view.beamScale.w;
                float direct=exp2((axial-1.)*39.-abs(above)*(high>0.?14.:58.));
                float watts=(1.-view.outage[index])*(1.-.94*view.lamps[index])*view.lights.w;
                watts*=cell==0?high:cell==1?.88+.12*high:1.;
                float rim=ramp(.72,.93,r)*ramp(1.48,1.,r);
                float pattern=1.+.13*cos(offset.y*2080.)*ramp(.004,.001,fwidth(offset.y));
                float spill=.17*rim+.29*exp2(-r*.53);
                added+=float3(.75,.876,1.)*watts*(spill+pupil*pattern*(1.12+direct*24.));
                metal+=.33*pupil;
                coat+=.27*pupil;
                rough=mix(rough,.072,pupil);
            }
        }
    }
    else if(kind==Grill){ambient=.51;rough=.92;}
    else if(kind==Building){rough=.39;metal=.24;coat=.25;}
    else if(kind==Led){
        float pitch=3275.*(abs(in.local.y)-in.local.x*.69+in.local.z*.54);
        float diffuser=cos(pitch)*ramp(3.2,.72,fwidth(pitch));
        float angle=saturate(dot(V,N));
        emission=view.lights.w*(1.55+(3.68+view.beamScale.w*5.2)*angle)*(.975+.105*diffuser);
        coat=.64;rough=.157;
        if(view.lights.w<.5){metal=.68;rough=.245;albedo*=.41;}
    }
    else if(kind==Indicator){
        rough=.32;coat=.65;
        // Inboard portion of each rear light is the reversing lamp.
        // The outboard strip, front bar and repeater share the same relay.
        bool reverse=in.local.x<0. && abs(in.local.y)<.503;
        bool on=(int(lamps.z)&(in.local.y>0.?1:2))!=0;
        if(reverse){
            albedo=mix(float3(.047,.052,.059),float3(.88,.923,1.),lamps.y);
            emission=lamps.y*5.7;
        }else if(on){
            albedo=float3(1.,.144,.001);
            emission=5.8+.91*cos(713.*(in.local.y-in.local.x*.28));
        }else{
            metal=.42;albedo*=.41;
        }
    }
    else if(kind==Tail&&group==23){
        // Passive cube-corner strip under the smoked side panel.
        // Return light towards its source even with the lamps off.
        float2 h=float2(in.local.x+.43*abs(in.local.y),in.local.z);
        float2 cell=h*float2(412.,478.);
        float2 foot=fwidth(cell);
        float limit=ramp(.57,.154,max(foot.x,foot.y));
        float facet=cos(6.2832*cell.x)*cos(6.2832*cell.y);
        float back=pow(saturate(dot(L,V)),195.)*view.sun.w;
        albedo=float3(.037,.0025,.0044)*(1.+.38*facet*limit+5.9*back);
        metal=.1;coat=.81;rough=.125;
    }
    else if(kind==Tail&&group==10){
        // Section through the moulded light guide. The light is widest
        // in the return, with an unlit ruby border below the clear lens.
        float u=abs(in.local.y)+.512*(in.local.x+.72);
        float z=in.local.z;
        float inner=ramp(.35,.598,u);
        float arm=.9303+.0095*ramp(.347,.63,u);
        float width=.0012+.0065*inner;
        float top=abs(z-arm)/width;
        float base=abs(z-(.8359-.017*(u-.56)))/.0079;
        float t=clamp((z-.835)*11.24,0.,1.15);
        float vertical=abs(u-(.7625-.012*t-.016*t*t))/.021;
        float2 elbow=float2(u-.6843,(z-.8995)*1.14);
        float angle=saturate(elbow.x/max(.0001,length(elbow)));
        float arc=abs(length(elbow)-(.045+.015*angle*angle))/(.0084+.0125*angle*angle);
        float leg=mix(vertical,arc,ramp(.892,.91,z));
        float crown=mix(top,leg,ramp(.674,.697,u));
        float a=saturate(.5+.5*(base-crown)/.56);
        float edge=max(0.,mix(base,crown,a)-.56*a*(1.-a));
        float uv=select(u,z,u>.73&&z>.839&&z<.916);
        float rib=cos(1610.*uv)*ramp(.0037,.00098,fwidth(uv));
        float edgeRoll=ramp(1.19,.25,edge);
        float bevel=.36+.64*edgeRoll;
        float bleed=ramp(.949,.65,edge)*ramp(.42,.51,edge);
        float driver=1.13*lamps.w+3.5*lamps.x;
        float glow=driver*bevel*(1.+.057*rib);
        metal=.18;coat=.65;rough=.164;
        albedo=float3(.177,.0049,.0042)*(.61+.39*bevel);
        added=glow*float3(1.,.0038,.0019);
        added+=glow*float3(.07,.018,.0043)*edgeRoll*(1.-.41*bleed);
    }
    else if(kind==Brake||kind==Tail){
        emission=kind==Brake?lamps.x*4.3:.95*lamps.w+3.*lamps.x;
        added=float3(.08,.013,.008)*emission;
        if(emission<.05)albedo*=.093;
    }else if(kind==Reverse){emission=lamps.y*2.9;}
    else if(kind==DashLight){emission=group==24?2.54*view.carY.w:.86;}
    else if(kind==Plate){
        float against=saturate(dot(L,V));
        float shine=pow(against,68.)*view.sun.w;
        float substrate=grain.sample(tile,in.local.yz*4.85).r;
        albedo*=.98+.054*substrate+shine*1.72;
        metal=.118;rough=.33;coat=.205;
    }
    else if(kind==Precast){
        // Use the nearest broad face for weathering, and measurements
        // from the form for its seams, drip line and paired tie holes.
        float span=float(in.code>>16)*.0005;
        float reach=ramp(117.,28.,dist);
        float2 at=abs(N.z)>.822?P.xy:float2(abs(N.y)>.66?P.x:P.y,P.z);
        float4 mottling=grain.sample(tile,at*float2(.173,.281),level(terrainLod+log2(.209f)));
        float4 speck=binder.sample(tile,at*.73,level(terrainLod+log2(1.46f)));
        float4 pits=grain.sample(tile,at*.873,level(terrainLod+log2(.873f)));
        float pores=(speck.b-.48)*.472-.057*(.537-speck.a)+.223*(pits.r-.5);
        float shade=1.+.56*(mottling.g-.48)+.14*(mottling.b-.5)+reach*(.227*(pits.g-.49)+pores);
        float3 warm=float3(.428,.339,.288);
        float3 damp=float3(.134,.122,.103);
        if(span>0.){
            float d=in.uv.y;
            float edge=span-abs(in.uv.x);
            float4 streak=grain.sample(tile,at*float2(.639,.031),level(terrainLod+log2(.381f)));
            float dirt=ramp(.23,.82,d+.127*(mottling.g-.47));
            float run=ramp(.446,.784,streak.g+.146*(streak.b-.5)-.08*(pits.g-.5));
            float water=ramp(.08,.14,d)*ramp(.953,.341,d+.294*(streak.b-.5));
            float joint=ramp(.027,.002,edge);
            float end=ramp(.104,.006,edge+.041*(mottling.g-.5));
            // Paint on the coping breaks around grains and wears away
            // over a chipped edge. The two large faces share the pour.
            float rim=ramp(.094,.082,d+reach*(speck.b-.48)*.062);
            albedo=mix(albedo,float3(.728,.739,.691),rim);
            albedo=mix(albedo,damp,.65*dirt+.17*run*water);
            shade*=1.-.172*end-.276*joint-.235*run*water-.145*ramp(.018,.004,abs(d-.102));
            if(reach>0.&&span>.43){
                float x=abs(in.uv.x);
                float2 delta=float2(x-.719*span,abs(d-.429)-.172);
                float r=length(delta);
                float hole=ramp(.022,.014,r);
                float lip=ramp(.026,.019,abs(r-.017))*ramp(.003,.012,r);
                float line=abs(d-.398-.028*(mottling.g-.5));
                float rub=ramp(.074,.006,line)*ramp(.38,.48,pits.g-.13*mottling.b);
                shade*=1.+reach*(.123*lip-.174*ramp(.037,.022,r)-.69*hole-.36*rub);
                N=normalize(N+reach*float3(N.y,-N.x,.051)*lip*.41*clamp(delta.x*42.,-1.,1.));
                albedo=mix(albedo,warm,ramp(.08,.017,abs(r-.025))*.281*reach);
            }
            ambient=.95-.29*dirt-.16*end;
        }
        shade=max(.181,shade);
        albedo*=shade;
        float3 across=abs(N.z)>.822?float3(1.,0.,0.):float3(N.y,-N.x,0.);
        N=normalize(N+reach*.217*((speck.x-.5)*across+(speck.y-.5)*cross(across,N)));
        rough=.93;
        kind=Trackside;
    }
    else if(kind==Prismatic){
        // The small moulded facets fall below a pixel after a few metres.
        float edge=min(min(in.uv.x,1.-in.uv.x),min(in.uv.y,1.-in.uv.y));
        float lines=sin(in.uv.x*111.+in.uv.y*34.)*sin(in.uv.x*111.-in.uv.y*34.);
        float glow=ramp(.052,.109,edge);
        albedo*=.71+.27*glow+.23*lines*ramp(5.,1.,dist);
        rough=.274;metal=.22;coat=.38;
        kind=Trackside;
    }
    else if(kind==Tree){
        if(masked&&shed(in.position.xy,in.damage.x))discard_fragment();
        // Cylindrical grain. U wraps once, V is in metres. Bend the
        // strips into irregular scales and darken the clefts at roots.
        float2 p=float2(in.uv.x,in.local.z);
        float4 strata=grain.sample(tile,p*float2(1.,.133));
        float bend=(strata.b-.5)*.019+(strata.g-.44)*.061;
        p.x+=bend;
        float4 scales=aggregate.sample(tile,p*float2(1.,.108));
        float4 cracks=aggregate.sample(tile,p*float2(3.,.22)+scales.xy*.015);
        float moss=ramp(1.46,-.15,p.y+strata.g-1.)*ramp(.41,.72,strata.g+.18*N.y+.17*scales.b);
        float groove=saturate(scales.b*.89+cracks.b*.64);
        albedo=mix(albedo,float3(.091,.136,.041),moss);
        albedo*=max(.165,1.04+1.23*(strata.g-.46)+.64*(scales.a-.5)+.46*(cracks.a-.4)-.572*groove);
        N=normalize(N+float3(N.y,-N.x,.062)*((scales.x-.5)*1.47+cracks.x-.5+strata.g-.5));
        ambient=.51+.33*ramp(0.,2.35,in.local.z);
        rough=.99;
    }else if(kind==GrassTip){
        if(masked&&(view.curbs.w>.5&&highLoopPaving(P.xy)))discard_fragment();
        float shade=P.y>1200.?0.:surfaces.sample(image,P.xy/float2(2000.,1200.)).g;
        float visibility=ramp(99.*view.atmosphere.w,47.*view.atmosphere.w,dist);
        if(masked&&(visibility<.025))discard_fragment();
        // A little light passes through fresh growth on backlit slopes.
        N=normalize(float3(N.xy*.56,.19+abs(N.z)));
        float rim=saturate(-dot(V,view.sun.xyz));
        albedo*=mix(.88,1.09,in.uv.y)*(1.-shade*.49)*(.86+visibility*.14);
        added=albedo*(.025+.32*rim*rim)*in.uv.y;
        ambient=.41+.55*in.uv.y;rough=.98;
    }else if(kind==Hill){
        // Exposed strata and pockets of late snow follow the slope of
        // the physical hills. Use the same coordinates from the cubemap.
        float2 at=P.xy+float2(.21*P.z,-.39*P.z);
        float2 axis=float2(.78*at.x-.624*at.y,.624*at.x+.78*at.y);
        float4 cliffs=grain.sample(tile,axis*.0013,level(terrainLod+log2(0.0013f)));
        float4 plate=grain.sample(tile,at*float2(.0046,.0023)+.007*cliffs.gb,level(terrainLod+log2(0.00369f)));
        float4 rock=aggregate.sample(tile,axis*float2(.00039,.00078)+.009*plate.gb,level(terrainLod+log2(0.00108f)));
        float2 fold=(cliffs.bg-.5)*.81+(plate.gb-.5)*.67+(rock.xy-.5)*.28;
        float slope=1.-N.z;
        float3 ridge=normalize(N+float3(fold,0.)*ramp(28.,287.,P.z));
        // Moisture pools on the lee side. Freshly cut slopes show bands
        // of stone through the meadow. At altitude the same relief breaks
        // up the snowline and leaves steep faces bare.
        float exposure=dot(N.xy,float2(.72,-.49));
        float scree=ramp(205.,407.,P.z+356.*slope+183.*(cliffs.g-.4));
        float stone=saturate(.49+1.6*(plate.g-.5)+.78*(cliffs.g-.5)+.47*(rock.a-.5));
        float3 granite=mix(float3(.047,.054,.064),float3(.273,.244,.21),stone);
        granite*=1.-.49*rock.b;
        float3 grass=mix(float3(.032,.067,.028),float3(.158,.157,.052),
                         saturate(2.42*(plate.g-.31)+.17*exposure));
        float forest=ramp(5.,68.,P.z)*ramp(305.,148.,P.z)*ramp(.38,.754,plate.b);
        grass=mix(grass,float3(.016,.052,.041)*(.71+cliffs.r*.53),forest);
        float frost=P.z+152.*(plate.g-.5)+259.*(cliffs.g-.5)+33.*(rock.a-.5)-48.*exposure;
        float fissure=0.;
        if(dist<545.*view.atmosphere.w){
            float detail=ramp(545.*view.atmosphere.w,118.,dist);
            float4 patch=grain.sample(tile,axis*.026+plate.gb*.064,level(terrainLod+log2(0.026f)));
            float4 clump=grain.sample(tile,at*.168+patch.gb*.057,level(terrainLod+log2(0.168f)));
            float2 layer=float2(.672*P.x+.741*P.y+.17*P.z,P.z+.27*axis.y+.45*patch.b);
            // The dominant projection changes with the face angle. This
            // keeps joints visible under the tire and on vertical cuttings.
            float4 face=aggregate.sample(tile,layer*float2(.0097,.021),level(terrainLod+log2(0.024f)));
            float4 chips=aggregate.sample(tile,axis*.039+.016*patch.gb,level(terrainLod+log2(.0585f)));
            float bank=ramp(.058,.271,slope);
            float4 slab=mix(chips,face,bank);
            float ledge=saturate(.6+2.7*(patch.g-.5)+.91*(slab.a-.5)+.48*(clump.b-.5));
            float dust=ramp(.091,.319,slope+.106*(patch.b-.5)+.084*(slab.a-.5));
            scree=mix(scree,max(scree*.71+.31*ledge,dust),detail);
            float close=ramp(98.,28.,dist);
            float speck=clump.r-.5;
            if(close>0.){
                float4 grit=aggregate.sample(tile,at*.239+patch.gb*.021,level(terrainLod+log2(0.3585f)));
                slab.xy+=close*.51*(grit.xy-.5);
                speck+=close*(grit.a-.44-.41*grit.b);
                slab.b+=close*grit.b*.52;
            }
            float cover=1.-saturate(.48+.99*(patch.b-.5)+.87*(clump.b-.5)+.66*(slab.a-.5));
            float3 tuft=mix(float3(.027,.064,.033),float3(.145,.147,.05),cover);
            grass=mix(grass,tuft,detail*.42);
            grass*=max(.41,1.+detail*(.27*speck+1.31*(clump.g-.5)+.93*(patch.g-.5)));
            granite*=max(.38,1.+detail*(.44*speck+.51*(slab.a-.52)+.41*(ledge-.5)));
            fissure=detail*slab.b;
            frost+=detail*(47.*(patch.b-.5)+28.*(clump.b-.5)-151.*bank);
            ridge=normalize(ridge+detail*float3((slab.xy-.5)*(.21+.46*scree)+.22*(clump.gb-.5),0.));
        }
        float snow=ramp(325.,389.,frost)*ramp(.39,.807,ridge.z+.24*(stone-.5));
        if(view.passLimits.w>0.&&P.y>=1200.&&P.y<4000.&&P.x> -400.&&P.x<2400.){
            // B carries the physics survey's local substrate. Preserve
            // small pockets between stones without moving the snowline.
            float patch=(stone-.5)*.064+clamp(frost-P.z,-90.,90.)*.00055;
            float cover=in.color.b+patch;
            float weight=ramp(480.,125.,dist);
            scree=mix(scree,ramp(.075,.425,cover),weight);
            snow=mix(snow,ramp(.575,.925,cover),weight);
        }
        if(dist<85.&&scree<.98&&snow<.97){
            float4 felt=sward.sample(meadowRepeat,P.xy*.397+plate.gb*.069,
                                     gradient2d(meadowDx,meadowDy));
            float dense=ramp(85.,19.,dist);
            grass*=max(.23,1.+dense*(1.65*(felt.b-.48)+.22*(felt.a-.47)));
            grass.r+=dense*.029*(felt.a-.47);
            ridge=normalize(ridge+float3(dense*(1.-saturate(scree))*.64*(felt.xy-.5),0.));
        }
        albedo=mix(grass,granite,saturate(scree));
        albedo=mix(albedo,float3(.682,.757,.855)*(.916+.177*plate.g),snow);
        fissure*=saturate(scree+.12*snow);
        ambient=(.61+.39*stone)*(1.-fissure*(.53-.36*snow));
        albedo*=1.-fissure*(.34-.18*snow);
        N=ridge;
        rough=.968-.16*snow;
    }else if(kind==Particle||kind==Spray){
        float f=1.-length(in.uv*2.-1.);
        if(masked&&(f<=0.))discard_fragment();
        float3 ambientTint=view.atmosphere.x==4?float3(.089,.108,.186):view.atmosphere.x==3?float3(.37,.45,.60):
                           view.atmosphere.x==1?float3(1.,.809,.61):float3(1.);
        if(kind==Spray){
            // A billboard on the far edge of a tire can straddle the
            // sill. Fade the sheet through the footprint rather than
            // drawing hard circles where it intersects the body.
            float3 q=abs(bodyVector(view,P-view.car.xyz));
            float outside=max(q.x-2.27,q.y-.899);
            float near=ramp(.004,.224,outside);
            float height=ramp(.005,.133,P.z);
            alpha*=near*mix(.51,1.,height);
            ambientTint*=mix(float3(.42,.55,.69),float3(.88,.947,.985),near);
        }
        return detailColor(float4(color*ambientTint,alpha*f*f),view);
    }
    if(season>=3){
        if(kind==GrassTip){
            albedo=mix(albedo,float3(.605,.704,.789),.45+.49*in.uv.y);
        }else if(kind==Foliage||kind==Tree||kind==Hill||kind==Building||kind==Trackside){
            float2 at=P.xy+P.z*float2(.562,.34);
            float frost=grain.sample(tile,at*.161).g;
            float slope=kind==Foliage?N.z*.75+.29:N.z;
            float crust=ramp(.14,.86,slope+1.4*(frost-.47))*(season==4?.45:.905);
            if(kind==Tree)crust*=.42;
            if(kind==Foliage){
                // Snow rests on the raised tips first. Keep needle and
                // leaf contrast even when a whole bough catches snow.
                float shelter=grain.sample(tile,at*.057,level(terrainLod+log2(.057f))).b;
                float sprig=ramp(.117,.501,color.g);
                float fleck=grain.sample(tile,at*.392,level(terrainLod+log2(.392f))).g;
                float hold=shelter+.238*(frost-.5)+.185*(N.z-.62)+.46*(sprig-.45)+.39*(fleck-.5);
                float caught=ramp(.363,.671,hold);
                crust*=.018+caught*(.337+.632*sprig);
            }
            if(kind==Hill)crust*=.71;
            albedo=mix(albedo,float3(.716,.798,.899)*(.776+.36*frost),crust);
            rough=mix(rough,.803,crust);
        }
    }else if(raining){
        if(kind==Foliage||kind==Tree||kind==GrassTip)albedo*=float3(.591,.696,.753);
        if(kind==Trackside||kind==Building){
            float damp=.53+.47*saturate(N.z);
            albedo*=1.-.311*damp;rough*=1.-.38*damp;
            if(kind==Trackside)coat=max(coat,.14*damp);
        }
    }
    if(group==23&&(kind==Lens||kind==Trim)){
        albedo=float3(.0044,.0049,.0055);
        metal=.108;coat=.91;rough=.117;
    }
    // The visibility bake uses a negative v marker on body parts.
    // Survey UVs are signed road coordinates, including negative u.
    float visible=int(in.kind)!=Hill&&in.uv.y<-.95?saturate(in.uv.x):1.;
    if(pressing||group==12){
        // The visibility bake was made with the bonnet shut. When the
        // panels separate, let the two actual shadow maps shade the bay.
        float exposed=max(ramp(.025,.75,view.carX.w),ramp(.02,.23,in.damage.y)*.86);
        visible=mix(visible,.89,exposed*(pressing?.86:.723));
    }
    ambient*=.24+.76*visible;
    // Bare metal is exposed by abrasion and local opening. Sections that
    // have only moved with the chassis keep their original finish.
    float abrasion=in.damage.x,press=in.damage.z,tear=in.damage.w;
    if((kind==Body||kind==Trim||kind==Grill||kind==Plate||kind==Chrome||kind==Lens)
       &&(in.damage.y>.00001||abrasion>.0001)){
        float3 o=in.local;
        bool flank=o.x>-.42&&o.x<3.12;
        float2 coord=float2(flank?o.x:o.y,o.z);
        float lip=1.;
        if(group==1){
            coord=o.yx;
            lip=ramp(.867,.997,(o.x-2.49)/(1.17-.66*o.y*o.y))*.74;
        }
        // Keep all of the scratch coordinates on the original sheet. The
        // four directions blend in proportion to the recorded sliding axis.
        // This leaves the grain fixed as a dent grows or springs back.
        float2 spin=in.stress.xy;
        float2 along=spin*rsqrt(max(.000025,dot(spin,spin)));
        float4 w=max(float4(along,-along),0.);
        w*=w;
        float2 diag=.7071068*float2(coord.x+coord.y,coord.x-coord.y);
        float2 freq=float2(.056,.774);
        float4 grain4=float4(grain.sample(tile,coord*freq).r,
                             grain.sample(tile,diag*freq).r,
                             grain.sample(tile,coord.yx*freq).r,
                             grain.sample(tile,diag.yx*freq).r);
        float4 seams=float4(grain.sample(tile,coord*float2(.21,6.14)).b,
                            grain.sample(tile,diag*float2(.21,6.14)).b,
                            grain.sample(tile,coord.yx*float2(.21,6.14)).b,
                            grain.sample(tile,diag.yx*float2(.21,6.14)).b);
        float4 coarse=grain.sample(tile,coord*1.72);
        float4 chip=grain.sample(tile,coord*6.4);
        float score=dot(grain4,w)*.58+dot(seams,w)*.42;
        float sharp=score+.164*(chip.b-.5)+.29*(coarse.g-.5);
        float damage=ramp(.002,.063,in.damage.y);
        float strain=ramp(.168,.672,in.stress.z)*damage;
        float global=saturate(.293*press+abrasion*.931)*lip;
        float wear=saturate(.137*press+.91*abrasion+strain*.157)*lip;
        float transfer=global*ramp(.168,.786,coarse.g+.367*(coarse.b-.5));
        float scoreLines=ramp(.638,.807,sharp)*ramp(.28,.91,wear);
        float flake=ramp(.635,.807,.26*coarse.b+.18*chip.r+.43*chip.b+.13*chip.g+.114*sharp);
        float opening=tear*damage;
        float delam=(.123*strain+.64*opening+.62*wear)*flake;
        float stripped=saturate(.827*scoreLines+delam);
        bool polymer=kind!=Body||(o.z<.636&&(o.x>3.32||o.x<-.62));
        float3 exposed=polymer?float3(.042,.041,.046):float3(.398,.395,.378);
        float3 primer=polymer?float3(.186,.178,.169):float3(.61,.602,.56);
        float fade=ramp(.482,.854,sharp)*(.13+.22*coarse.g)*global;
        albedo=mix(albedo,primer,fade);
        albedo=mix(albedo,exposed,stripped);
        albedo*=1.-.159*opening-.356*transfer;
        rough+=.235*global+.17*stripped;
        coat*=1.-saturate(stripped+transfer*.66+.31*strain);
        metal=mix(metal,polymer?.079:.63,stripped);
        if(kind==Plate)albedo*=1.-.29*wear;
    }
    int pane=int((in.code>>8)&7)-1;
    bool interior=(view.settings.z==1.||view.settings.z==2.||view.settings.z==6.)&&view.eye.w==0.;
    float4 coatGlass=0.;
    if((raining||season==3)&&kind==Glass&&in.ghost<.5&&pane>=0&&pane<7&&dist<22.)
        coatGlass=paneMoisture(in.local,pane,view,dist);
    if(interior&&kind==Glass&&in.ghost<.5&&(pane<0||pane>=7||view.panes[pane].w<=0.)){
        if(masked&&(coatGlass.a<.004))discard_fragment();
        return detailColor(coatGlass,view);
    }
    if((kind==Glass||kind==BlackGlass)&&pane>=0&&pane<7&&in.ghost<.5&&view.panes[pane].w>0.){
        float4 initial=view.panes[pane];
        float3 o=in.local-initial.xyz;
        float2 q=pane<4?float2(o.x,o.z*1.102):pane==5?o.xy:
            float2(dot(o.xz,pane==4?float2(.875,-.487):float2(.868,.496)),o.y);
        float phi=float(pane)*1.532+initial.x*6.71;
        float2 rot=float2(cos(phi),sin(phi));
        float2 pt=float2(dot(q,rot),dot(q,float2(-rot.y,rot.x)));
        float range=pane<4?.649:(pane==5?.782:1.027);
        float distance=length(q);
        float active=ramp(0.,.002,view.ages[pane/4][pane%4]-distance*.006);
        float coverage=initial.w*active*ramp(range*(.37+1.075*initial.w),.0,distance);
        float4 web=cracks.sample(image,pt*(.5/range)+.5);
        float4 secondary=cracks.sample(image,float2(-pt.y,pt.x)*(.68/range)+float2(.481,.557));
        float4 cell=cracks.sample(tile,pt*(pane<4?1.31:.921)+.54);
        float edges=web.r+.54*secondary.r;
        float shadow=web.g+.46*secondary.g;
        float powder=coverage*ramp(.043+(pane<4?.188:.045)*initial.w,.009,distance);
        float facets=(.23+1.26*powder)*cell.b;
        float glint=ramp(.74,.996,cell.a)*powder*1.635;
        float bright=saturate(coverage*1.82*edges+facets*coverage+.085*glint);
        float dark=saturate(coverage*1.43*shadow*(1.-bright));
        if(interior&&kind==Glass){
            // Same laminated star and propagating branches seen from the
            // cabin. Only diffraction and the crushed edge obscure the
            // road. Keep the field of view clear outside the broken area.
            float opacity=saturate(.89*powder+.88*bright+.51*dark+.095*coverage);
            if(masked&&(opacity+coatGlass.a<.006))discard_fragment();
            float3 scatter=mix(float3(.111,.148,.176),float3(.879,.948,.987),saturate(.74*bright+.52*powder+.12*cell.a));
            float drop=coatGlass.a*(1.-opacity);
            return detailColor(float4((scatter*opacity+coatGlass.rgb*drop)/(opacity+drop),opacity+drop),view);
        }
        float grey=.143*powder+.202*bright+.014*coverage*cell.a;
        albedo=mix(albedo,float3(.72,.86,.906),grey);
        added+=(bright*(.671+cell.a*.393+glint)+.135*powder*cell.a)*float3(.774,.906,.996);
        added-=float3(.135,.142,.144)*dark;
        float2 tilt=(float2(web.a,cell.a)-.5)*(.185*coverage+.55*powder);
        N=normalize(N+float3(tilt,tilt.x*.57-tilt.y*.86));
        coat*=1.-.81*bright-.129*powder;
        rough+=.168*powder+.32*bright;
        alpha=mix(alpha,1.,saturate(.841*powder+.81*bright+.527*dark+.172*coverage));
    }
    if((kind==Led||kind==Indicator||kind==Cover||kind==Tail||kind==Brake||kind==Chrome||kind==Lens||kind==Reverse)&&group>=9&&group<=10){
        int index=(in.local.y<0.?1:0)+(group==10?2:0);
        float crack=rival?0.:view.lamps[index];
        float live=rival?1.:(1.-view.outage[index])*(1.-.67*ramp(.36,.976,crack));
        emission*=live;added*=live;
        if(kind==Indicator||kind==Led||kind==Reverse)albedo*=.097+.903*live;
        if(group==10&&kind==Indicator&&emission==0.){
            // The dark second channel reflects the neighbouring guide.
            added+=live*(lamps.w+2.*lamps.x)*float3(.032,.0021,.0029)*(.77+.21*cos(685.*in.local.y));
            coat=.61;rough=.185;
        }
        if(crack>.21&&kind!=Cover){
            float2 q=float2(in.local.x+in.local.y*.57,in.local.z);
            float4 facet=cracks.sample(tile,q*5.8);
            float loss=ramp(.24,.98,crack);
            float gap=.34*loss;
            if(masked&&(facet.a<gap&&facet.b<.418*loss&&kind!=Lens))discard_fragment();
            rough+=.34*loss;
            albedo*=1.-loss*(.124+.684*facet.a);
            N=normalize(N+float3(facet.a-.5,facet.g-.36,facet.b-.5)*(.76*loss));
        }
        if(kind==Cover&&crack>.01){
            float side=in.local.y<0.?-1.:1.;
            float2 q=float2(abs(in.local.y)-.638-(in.local.x-(group==9?3.46:-.76))*.38,
                           in.local.z-(group==9?.674:.873)+side*.012);
            float4 facet=cracks.sample(tile,q*3.1+.5);
            float4 ray=cracks.sample(image,q*1.6+.5);
            float f=grain.sample(tile,q*5.2).r;
            float line=crack*saturate(1.7*facet.b+.77*ray.r+.234*f);
            float missing=ramp(.5,1.,crack);
            if(masked&&(facet.a+.19*f<.484*missing))discard_fragment();
            alpha=mix(alpha,.88,line);
            added+=float3(.88,.944,.99)*line*(.58+.76*facet.a);
            rough+=.29*crack;
            N=normalize(N+float3(facet.a-.5,ray.a-.5,f-.5)*(.65*crack));
        }
    }
    if(view.crash.y>0.&&in.code!=0&&in.ghost<.5&&(kind==Body||kind==Glass||kind==BlackGlass||kind==Trim||kind==Plate||kind==Lens||kind==Led||kind==Tail||kind==Cover||kind==Grill)){
        float t=view.crash.y<1.5?saturate(in.damage.y/max(.04,view.crash.z)):saturate(in.damage.z);
        float3 c=mix(float3(.083,.138,.19),float3(.015,.66,.68),ramp(.001,.236,t));
        c=mix(c,float3(.965,.808,.192),ramp(.24,.56,t));c=mix(c,float3(.995,.139,.033),ramp(.56,.95,t));
        float line=abs(fract(in.damage.y/.025+.5)-.5);
        float contour=.46*(1.-ramp(.008,.108,line))*ramp(.001,.007,in.damage.y);
        c=mix(c,float3(1.),view.crash.y<1.5?contour:saturate(in.stress.w)*.76);
        return detailColor(float4(c*(.6+.4*abs(dot(N,normalize(float3(.43,.58,.84))))),kind==Glass?.6:1.),view);
    }
    float nv=saturate(dot(N,V)),nl=saturate(dot(N,L));
    float ao=ambient;
    float shade=1.;
    if(!studio&&view.eye.w!=1.f&&nl>0.&&dist<view.atmosphere.z*2.15)shade=shadows(view,P,N,nl,nearShadow,distantShadow);
    const int lightMode=int(view.atmosphere.x);
    float3 skyLight=mix(float3(.125,.111,.094),float3(.217,.268,.368),.5+.5*N.z);
    float3 sunLight=float3(1.97,1.789,1.536);
    if(lightMode==1){
        skyLight*=float3(.94,.709,.636);
        sunLight=float3(3.19,1.56,.593);
    }else if(lightMode==2){
        skyLight=mix(float3(.162,.185,.213),float3(.847,.878,.961),.5+.5*N.z);
        sunLight=float3(.238,.215,.204);
    }else if(lightMode==3){
        skyLight*=float3(.218,.265,.397);
        sunLight=float3(.291,.152,.116);
    }else if(lightMode==4){
        skyLight*=float3(.036,.054,.093);
        sunLight=float3(.066,.099,.156);
    }
    if(season){
        float scatter=.52+.48*N.z;
        float3 ambientSky=mix(float3(.107,.112,.129),float3(.561,.657,.78),scatter);
        if(season==2)ambientSky*=float3(.677,.724,.789);
        if(season==3)ambientSky=mix(ambientSky,float3(.624,.672,.752),.23);
        if(lightMode==1)ambientSky*=float3(.97,.776,.71);
        else if(lightMode==2)ambientSky*=1.08;
        else if(lightMode==3)ambientSky*=float3(.142,.153,.213);
        else if(lightMode==4)ambientSky*=float3(.016,.022,.038);
        skyLight=mix(skyLight,ambientSky,season==1?.74:.935);
        sunLight*=season==1?.35:season==2?.115:season==3?.157:.054;
    }
    sunLight*=view.sun.w;
    if(studio){
        float3 n=bodyVector(view,N);
        float key=saturate(dot(n,float3(.695,.321,.643)));
        float fill=saturate(dot(n,float3(-.386,.623,.679)));
        float rim=saturate(dot(n,float3(-.386,-.618,.721)));
        float4 raised=float4(P+N*.0028,1.);
        float keyVis=occlusion(nearShadow,view.shadow*raised,.00018,1.98*view.atmosphere.y);
        float rimVis=occlusion(distantShadow,view.farShadow*raised,.00018,1.98*view.atmosphere.y);
        ao*=.52+.255*keyVis+.225*rimVis;
        skyLight=float3(.19,.198,.22)+float3(.625,.667,.731)*(.43+.57*n.z)
            +float3(.893,.814,.755)*key*key*keyVis+float3(.485,.52,.591)*fill+float3(.64,.651,.68)*rim*rimVis;
        sunLight=0.;
        if((kind==Interior&&group!=1&&group!=12)||kind==Leather||kind==Fabric||kind==Airbag)skyLight*=.80;
        if(kind==Rim||kind==RimBlack||kind==Rubber||kind==TyreLetter)skyLight*=.79;
        if(kind==Body)skyLight*=.48+.38*ramp(-.16,.47,n.z)+.143*key;
    }
    if(view.inspectionLight.w>0.&&view.eye.w==0.){
        // A broad work light follows the close inspection camera. Each
        // pane has its own target. Fade before the surrounding landscape.
        float3 offset=P-view.inspectionLight.xyz;
        float falloff=view.inspectionLight.w*ramp(3.2,.048,dot(offset,offset));
        float nlight=saturate(dot(N,normalize(V+.38*view.up.xyz-.22*view.right.xyz)));
        float weight=falloff*(.24+.76*nlight)*(.21+.79*(1.-shade*nl));
        skyLight+=float3(.426,.451,.48)*weight;
    }
    float3 diffuse=albedo*(1.-metal*.65)*(skyLight*ao+sunLight*nl*shade*(.45+.55*visible));
    float3 rgb=diffuse;
    float3 spec=mix(float3(.034),albedo,metal);
    if(ground||mark)spec*=.49;
    if(nl>0.&&kind!=Tree&&kind!=Hill&&kind!=Foliage){
        rgb+=sunLight*shade*ggx(N,V,L,spec,rough)*.65;
        if(coat>.1)rgb+=sunLight*shade*ggx(N,V,L,float3(.042),.121)*coat;
    }
    if((coat>.05||metal>.3||wet>.001)&&kind!=Building&&main){
        float3 dir=reflect(-V,N);
        float3 offset=P-view.car.xyz;
        float3 coord=bodyVector(view,offset)+float3(0,0,.465);
        float3 ray=bodyVector(view,dir);
        // Intersect a downward ray with the tangent plane of the track.
        // Look up that point from the probe, 56 cm above the car origin
        // used for reflections. Keep the sky at infinity.
        float3 sampleRay=dir;
        float down=-dot(dir,view.ground.xyz);
        float height=view.ground.w+dot(offset,view.ground.xyz);
        if(!studio&&wet<.01&&down>.035&&height>.014){
            float3 projected=dir*height+down*(offset-float3(0,0,.56));
            float blend=ramp(.035,.19,down)*ramp(5.,2.8,length(offset));
            if(dot(projected,projected)>1.e-8)
                sampleRay=mix(dir,normalize(projected),blend);
        }
        float3 env=studio?stage(coord,ray,kind==Body?.049:rough*rough*1.1):
            probe.sample(image,mapCube(sampleRay),level(kind==Rim?5.:min(5.,.85+rough*rough*8.))).rgb;
        float grazing=pow(1.-nv,5.);
        float3 fresnel=mix(spec,float3(.97),grazing);
        if(wet>.001){
            if(view.plane.w>.5&&(ground||mark)&&abs(P.z)<.061&&N.z>.94&&dist<34.){
                float2 uv=in.position.xy*view.plane.xy;
                float2 wobble=float2(dot(N,view.right.xyz),dot(N,view.up.xyz));
                float2 coord=float2(uv.x,1.-uv.y)+wobble*float2(.068,-.078);
                float4 reflection=planeImage.sample(image,coord,level(.28+rough*5.7));
                float blend=saturate(reflection.a)*ramp(.061,.009,abs(P.z))*ramp(34.,14.,dist);
                float3 reflected=srgb(reflection.rgb/max(.16,reflection.a))*.596;
                env=mix(env,reflected,blend);
            }
            float mirror=season==2&&wet>.72?.212+.628*grazing:.13+.61*grazing;
            rgb=mix(rgb,env,wet*mirror);
        }
        else if(kind==Body){
            // Fine clearcoat above metallic base. Use different convolution
            // radii, preserve the high-frequency reflection only on the coat.
            float3 broad=studio?stage(coord,ray,.72)*.43:probe.sample(image,mapCube(sampleRay),level(4.85)).rgb;
            float coatF=(.042+.83*grazing)*saturate(coat*1.055);
            float horizon=ramp(-.26,.39,dir.z);
            env=mix(env,float3(.027,.031,.034),.56*(1.-horizon));
            rgb=rgb*(1.-coatF*.76)+ao*(broad*fresnel*.496+env*coatF*(studio?.83:1.25));
        }else{
            rgb+=env*fresnel*(.50+.53*metal)*ao;
            rgb+=env*coat*(.058+.32*grazing)*ao;
        }
        if(kind==Glass){
            // Behind the near pane the far window reflects the cabin.
            float face=dot(in.normal,V)<0.?.23:1.;
            rgb+=env*float3(.136,.161,.169)*face*(studio?.51:1.);
        }else if(kind==BlackGlass||(kind==Lens&&group!=23))
            rgb+=env*(kind==BlackGlass?.094:.053)*(studio?.41:1.);
    }
    if(kind==Building)rgb+=float3(.06,.099,.149)*(1.-nv);
    if(kind==Board)rgb=max(albedo*(lightMode==4?.063:lightMode==3?.255:.64),rgb);
    if(kind==Plate){
        float u=abs(in.local.y);
        float z=in.local.z-(group==14?.444:.747);
        float rim=ramp(.047,.054,abs(z))*.177+ramp(.251,.26,u)*.15;
        rgb=(max(albedo*.58,rgb)+float3(.015,.018,.022)*albedo)*(1.-rim);
        if(group==15&&view.outage.z+view.outage.w<1.6){
            float falloff=exp2(-118.*((u-.124)*(u-.124)+(z-.082)*(z-.082)));
            rgb+=albedo*float3(.15,.205,.28)*view.lights.w*falloff;
        }
    }
    if(kind==Tree)rgb=mix(rgb,albedo,lightMode==4?.006:lightMode==3?.03:.152);
    if(kind==GrassTip)rgb=mix(rgb,albedo,lightMode==4?.006:lightMode==3?.032:.28);
    if(kind==Foliage){
        float height=saturate(in.damage.y);
        float3 transmitted=albedo*(.76+.31*height)*(lightMode==4?float3(.014,.023,.042):lightMode==3?float3(.117,.173,.247):lightMode==1?float3(1.,.617,.374):float3(.926,.982,1.));
        rgb=mix(transmitted,diffuse,.52);
    }
    // Two small diffusers under the parcel shelf. Only the cargo
    // compartment receives their light. In particular a detached
    // panel never takes a pool of illumination away with it.
    if(view.carY.w>0.&&carrier==0&&in.local.x<.25&&in.local.x>-.862&&
       abs(in.local.y)<.6&&in.local.z>.43&&in.local.z<1.035&&
       (kind==Interior||kind==Fabric||group==24)){
        float3 lamp=float3(-.472,.332,1.026);
        float3 rel=lamp-in.local;
        rel.y=.332-abs(in.local.y);
        float light=ramp(0.,.21,rel.z)/(.113+dot(rel,rel));
        float room=ramp(.25,-.13,in.local.x)*ramp(-.862,-.705,in.local.x)*
                   ramp(.6,.445,abs(in.local.y))*ramp(.43,.534,in.local.z);
        rgb+=float3(.904,.953,1.)*albedo*(.485*light+.08)*room*view.carY.w;
    }
    if(!studio&&lightMode>=3){
        if(int(in.kind)==FloodLens){
            // The lens is on the underside of each tilted fixture.
            added+=float3(.88,.961,1.08)*ramp(.06,.61,dot(N,float3(0.,-.73,-.69)))*4.45;
        }
        if(kind==Building){
            // Warm offices and cooler, intermittent workshop windows.
            // Keep the mullions and opaque garage doors dark.
            float3 cell=floor(P/float3(6.7,2.,2.85));
            float row=fract(dot(cell,float3(.743,.879,.627)));
            float glass=ramp(.72,.99,abs(N.y));
            float blind=.79+.17*sin(P.z*28.)+.04*sin(P.x*5.);
            float3 tube=mix(float3(1.,.643,.289),float3(.552,.847,1.),ramp(.49,.69,row));
            added+=tube*glass*blind*ramp(.28,.37,row)*(.19+.39*row);
        }
        // Only the two neighbouring five-lamp fixtures can reach this
        // part of the track. Include a broader specular return on water.
        float4 line=view.flood;
        if(line.w>0.&&P.y>line.y-119.&&P.y<line.y+15.&&P.z<line.z&&
           P.x>line.x-line.w&&P.x<line.x+18.*line.w){
            float first=floor((P.x-line.x)/line.w);
            for(int j=0;j<2;j++){
                float id=first+j;
                if(id<0.||id>17.)continue;
                float3 d=line.xyz+float3(line.w*id,0.,0.)-P;
                float3 dir=d*rsqrt(max(.01,dot(d,d)));
                float nl=saturate(dot(N,dir));
                float cone=ramp(.28,.952,dot(dir,float3(0.,.824,.566)));
                float energy=cone*1358./(dot(d,d)+124.);
                energy*=ramp(93.,61.,abs(d.x))*ramp(118.,92.,d.y)*ramp(-14.,-3.,d.y);
                if(int(in.kind)==FloodLens||energy*nl<.0002)continue;
                float3 specular=ggx(N,V,dir,spec,max(.258,rough))*.48;
                if(coat>.1)specular+=ggx(N,V,dir,float3(.039),.232)*.66*coat;
                float3 glow=albedo*((1.-.65*metal)*nl*ao)+specular;
                rgb+=glow*float3(.937,.985,1.077)*energy;
            }
        }
        // A little light from the instrument display reaches the fascia
        // and steering wheel at night. Keep it inside the cabin.
        if(interior&&carrier==0&&(kind==Interior||kind==Leather||kind==Trim||kind==Fabric)){
            float3 offset=in.local-float3(1.95,0.,.982);
            float screen=.078*ramp(.99,.06,dot(offset,offset));
            rgb+=screen*(albedo+float3(.071,.087,.104))*float3(.77,.862,1.);
        }
    }
    bool verge=kind==Tree||kind==Foliage||kind==GrassTip;
    if(!studio&&(ground||mark||kind==LoopTrack||kind==PivotDeck||kind==Trackside||kind==Board||kind==Cone||kind==Building||(lightMode>=3&&verge))){
        float3 lens=bodyVector(view,P-view.car.xyz);
        bool high=view.beamScale.w>.5;
        if(lens.x>1.82&&lens.x<(high?145.:86.)&&abs(lens.y)<39.&&view.lights.w>.001){
            // A lamp follows the body, its loaded brackets and, after
            // release, the moving assembly while its cable still holds.
            float4 at=float4(lens,1.);
            float2 d=float2(dot(view.projector[0],at),dot(view.projector[3],at));
            float2 y=float2(dot(view.projector[1],at),dot(view.projector[4],at));
            float2 z=float2(dot(view.projector[2],at),dot(view.projector[5],at));
            float2 forward=max(.11f,d);
            float2 slope=z/forward;
            float2 axis=y/(.68+forward*.313);
            float2 down=smoothstep(float2(-.63),float2(-.17),slope);
            // The higher shoulder of the dipped beam lies to the right.
            float2 cutoff=.013*smoothstep(float2(.132),float2(.598),-axis);
            float2 level=down*(1.-smoothstep(cutoff-.008,cutoff+.041,slope));
            float2 current=(1.-view.outage.xy)*(1.-.94*view.lamps.xy)*view.lights.w;
            if(view.beamScale.x>0.){
                if(current.x>.001)current.x*=lampVisibility(view,leftDepth,d.x,y.x,z.x);
                if(current.y>.001)current.y*=lampVisibility(view,rightDepth,d.y,y.y,z.y);
            }
            float2 energy=current*(1.-smoothstep(float2(46.),float2(86.),d))*smoothstep(float2(.5),float2(1.62),d);
            float2 beam=exp2(-axis*axis*1.86)*level*energy/(1.+d*d*.0035);
            // The main beam supplements the two dipped patterns with
            // narrower, longer-range lobes above the cutoff. The same
            // bracket angles, optical damage and fuses apply to both.
            float2 spot=0.;
            if(high){
                float2 focus=slope-.003;
                float2 direct=exp2(-axis*axis*4.85-focus*focus*153.);
                spot=current*direct*smoothstep(float2(2.5),float2(12.),d)*
                     (1.-smoothstep(float2(95.),float2(141.),d));
                float transmission=season==4?.0267:season==3?.0105:season==2?.0084:season==1?.00272:.00067;
                beam+=spot*exp(-transmission*forward)*1.57/(1.+d*d*.00058);
            }
            float flare=roadBeads*ramp(6.,22.,lens.x)*ramp(69.,39.,lens.x);
            rgb+=albedo*float3(.682,.792,.991)*(beam.x+beam.y)*(lightMode>=3?1.53+2.7*flare:.21);
            if(int(in.kind)==Prismatic){
                // Reflectors return light towards its source. Use both
                // lamp masks again, with a weaker cutoff for stray light.
                float3 toward=normalize(view.car.xyz-P+.81*view.carX.xyz);
                float facing=saturate(dot(toward,V));
                float2 scatter=exp2(-axis*axis*1.46)*current;
                float2 sheen=scatter*down*(1.-smoothstep(float2(-.017),float2(.101),slope));
                sheen*=(1.-smoothstep(float2(59.),float2(86.),d))*smoothstep(float2(1.7),float2(4.2),d);
                sheen+=spot*2.52;
                sheen/=1.+.00036*d*d;
                float power=(sheen.x+sheen.y)*ramp(.97,.999,facing)*ramp(.055,.34,abs(dot(toward,N)));
                rgb+=albedo*float3(1.,1.09,1.21)*power*(lightMode>=3?6.2:1.04);
            }
        }
        if(lens.x< -2.35&&lens.x> -9.){
            float q=abs(abs(lens.y)-.62);
            float bounce=exp2(-q*q*1.64)*ramp(-9.,-3.,lens.x)*ramp(-2.4,-3.18,lens.x);
            float2 live=(1.-view.outage.zw)*(1.-.94*view.lamps.zw);
            bounce*=mix(live.y,live.x,ramp(-.64,.64,lens.y));
            rgb+=bounce*albedo*(float3(.55,.017,.007)*view.lights.x+float3(.19,.209,.262)*view.lights.y);
        }
    }
    rgb+=emission*albedo+added;
    if(in.ghost>.5){
        if(rival&&lamps.x>.5&&(kind==Brake||(kind==Tail&&group==10))){
            // A translucent car is often in front of pale snow. Replace
            // the blue in the lit guide, keeping the clear return leg.
            float on=kind==Brake?1.:ramp(.01,.58,added.r);
            rgb=mix(rgb,float3(.067,.645,.864),.51*(1.-on));
            rgb=mix(rgb,float3(6.,.031,.006)+rgb*.41,on);
            alpha*=mix(.48,.97,on);
        }else{
            rgb=mix(rgb,float3(.067,.645,.864),.51+.37*pow(1.-nv,2.));
            alpha*=.33+.33*(1.-nv);
        }
    }
    if(!studio){
        float density=lightMode==4?.00067:lightMode==3?.00078:lightMode==2?.00087:lightMode==1?.000617:.000343;
        if(season)density=season==1?.00272:season==2?.0084:season==3?.0105:.0267;
        float air=1.-exp(-dist*density-ramp(1000.,6000.,dist)*.51);
        if(kind==Hill&&!season){
            float altitude=ramp(70.,570.,P.z);
            air*=1.-altitude*(lightMode==2?.153:.46);
        }
        float look=saturate(dot(-V,L));
        float3 mist=season?weatherHorizon(lightMode,look,season):horizonColor(lightMode,look);
        if(season&&kind==Hill){
            // A distant ridge disappears into the cloud bank at the
            // same elevation. A uniform fog color cuts a flat silhouette.
            float high=ramp(55.,590.,P.z);
            mist=mix(mist,cloudCover(-V,L,grain,lightMode,view.weather),ramp(.0,.118,-V.z));
            air*=1.-high*(season==1?.37:season==2?.115:season==3?.068:.018);
        }
        rgb=mix(rgb,mist,air)+suspendedLight(view,leftDepth,rightDepth,-V,dist);
    }
    float3 displayRGB=(view.eye.w==1.||view.photo.x>0.)?rgb:finish(rgb,view.settings.x);
    if(coatGlass.a>.001){
        float base=alpha*(1.-coatGlass.a);
        displayRGB=(displayRGB*base+detailColor(coatGlass,view).rgb*coatGlass.a)/(base+coatGlass.a);
        alpha=base+coatGlass.a;
    }
    return float4(displayRGB,alpha);
}

// Base terrain has no transparency, screen cutouts, vehicle damage or
// paint layers. It shares the full lighting, weather and normal code.
// The smaller interpolator also saves tile memory on dense relief.
struct GroundPoint {float4 position [[position]];float3 world,normal;};
// A contacted tile has one extra set of coordinates. All other
// terrain keeps its lean pass, including the other lane in a comparison.
struct TrackPoint {float4 position [[position]];float3 world,normal;float4 trail;};
vertex TrackPoint trackPass(uint i [[vertex_id]],device const RoadVertex* vtx [[buffer(0)]],
    constant View& cam [[buffer(1)]],device const float4* print [[buffer(5)]]){
    float3 p=vtx[i].p,normal=vtx[i].n;
    float4 q=print[i];
    // The test lane contains thin triangles at very low viewing angles.
    // Interpolate the short distance from the camera, then restore world
    // coordinates for material sampling and the painted section numbers.
    return {cam.clip*float4(p-cam.eye.xyz,1.),p-cam.eye.xyz,normal,q};
}
vertex GroundPoint groundPass(uint i [[vertex_id]],device const RoadVertex* vtx [[buffer(0)]],constant View& cam [[buffer(1)]]){
    float3 p=vtx[i].p,n=vtx[i].n;
    float scale=curbScale(p,float(Ground),cam);
    if(scale!=1.f){
        p=curbVertex(p,float(Ground),scale);
        n=normalize(float3(n.xy*scale,n.z));
    }
    return {cam.clip*float4(p-cam.eye.xyz,1.),cam.lane.z>0.f?p-cam.eye.xyz:p,n};
}
fragment float4 roadPass(GroundPoint v [[stage_in]],constant View& view [[buffer(1)]],
    texture2d<float> grain [[texture(0)]],texture2d<float> surfaces [[texture(1)]],
    depth2d<float> nearShadow [[texture(2)]],depth2d<float> distantShadow [[texture(3)]],
    texture2d<float> signs [[texture(4)]],texturecube<float> probe [[texture(5)]],
    texture2d<float> mirror [[texture(6)]],texture2d<float> display [[texture(7)]],texture2d<float> foliage [[texture(8)]],
    texture2d<float> planeImage [[texture(9)]],texture2d<float> cracks [[texture(10)]],texture2d<float> aggregate [[texture(11)]],
    texture2d<float> binder [[texture(12)]],texture2d<float> sward [[texture(13)]],
    depth2d<float> leftDepth [[texture(14)]],depth2d<float> rightDepth [[texture(15)]]){
    float3 at=view.lane.z>0.?v.world+view.eye.xyz:v.world;
    Varying in={v.position,at,v.normal,at,float4(1),float2(0),float4(0),float(Ground),0.,at,0u,float4(0)};
    return shadeSample<false>(in,view,grain,surfaces,nearShadow,distantShadow,signs,probe,mirror,display,foliage,planeImage,cracks,aggregate,binder,sward,leftDepth,rightDepth);
}
fragment float4 lanePass(GroundPoint v [[stage_in]],constant View& view [[buffer(1)]],
    texture2d<float> grain [[texture(0)]],texture2d<float> surfaces [[texture(1)]],
    depth2d<float> nearShadow [[texture(2)]],depth2d<float> distantShadow [[texture(3)]],
    texture2d<float> signs [[texture(4)]],texturecube<float> probe [[texture(5)]],
    texture2d<float> mirror [[texture(6)]],texture2d<float> display [[texture(7)]],texture2d<float> foliage [[texture(8)]],
    texture2d<float> planeImage [[texture(9)]],texture2d<float> cracks [[texture(10)]],texture2d<float> aggregate [[texture(11)]],
    texture2d<float> binder [[texture(12)]],texture2d<float> sward [[texture(13)]],
    depth2d<float> leftDepth [[texture(14)]],depth2d<float> rightDepth [[texture(15)]]){
    float3 at=view.lane.z>0.?v.world+view.eye.xyz:v.world;
    Varying in={v.position,at,v.normal,at,float4(1),float2(0),float4(0),float(Ground),0.,at,0u,float4(0)};
    return shadeSample<false,true>(in,view,grain,surfaces,nearShadow,distantShadow,signs,probe,mirror,display,foliage,planeImage,cracks,aggregate,binder,sward,leftDepth,rightDepth);
}
fragment float4 trackColor(TrackPoint v [[stage_in]],constant View& view [[buffer(1)]],
    texture2d<float> grain [[texture(0)]],texture2d<float> surfaces [[texture(1)]],
    depth2d<float> nearShadow [[texture(2)]],depth2d<float> distantShadow [[texture(3)]],
    texture2d<float> signs [[texture(4)]],texturecube<float> probe [[texture(5)]],
    texture2d<float> mirror [[texture(6)]],texture2d<float> display [[texture(7)]],texture2d<float> foliage [[texture(8)]],
    texture2d<float> planeImage [[texture(9)]],texture2d<float> cracks [[texture(10)]],texture2d<float> aggregate [[texture(11)]],
    texture2d<float> binder [[texture(12)]],texture2d<float> sward [[texture(13)]],
    depth2d<float> leftDepth [[texture(14)]],depth2d<float> rightDepth [[texture(15)]]){
    float3 at=v.world+view.eye.xyz;
    Varying in={v.position,at,v.normal,at,float4(1),v.trail.xy,float4(0),float(Ground),0.,at,0u,float4(v.trail.zw,1.f,0.f)};
    return shadeSample<false,true>(in,view,grain,surfaces,nearShadow,distantShadow,signs,probe,mirror,display,foliage,planeImage,cracks,aggregate,binder,sward,leftDepth,rightDepth);
}
fragment float4 shade(Varying in [[stage_in]],constant View& view [[buffer(1)]],
    texture2d<float> grain [[texture(0)]],texture2d<float> surfaces [[texture(1)]],
    depth2d<float> nearShadow [[texture(2)]],depth2d<float> distantShadow [[texture(3)]],
    texture2d<float> signs [[texture(4)]],texturecube<float> probe [[texture(5)]],
    texture2d<float> mirror [[texture(6)]],texture2d<float> display [[texture(7)]],texture2d<float> foliage [[texture(8)]],
    texture2d<float> planeImage [[texture(9)]],texture2d<float> cracks [[texture(10)]],texture2d<float> aggregate [[texture(11)]],
    texture2d<float> binder [[texture(12)]],texture2d<float> sward [[texture(13)]],
    depth2d<float> leftDepth [[texture(14)]],depth2d<float> rightDepth [[texture(15)]]){
    return shadeSample<true>(in,view,grain,surfaces,nearShadow,distantShadow,signs,probe,mirror,display,foliage,planeImage,cracks,aggregate,binder,sward,leftDepth,rightDepth);
}
fragment float4 referenceLane(Varying in [[stage_in]],constant View& view [[buffer(1)]],
    texture2d<float> grain [[texture(0)]],texture2d<float> surfaces [[texture(1)]],
    depth2d<float> nearShadow [[texture(2)]],depth2d<float> distantShadow [[texture(3)]],
    texture2d<float> signs [[texture(4)]],texturecube<float> probe [[texture(5)]],
    texture2d<float> mirror [[texture(6)]],texture2d<float> display [[texture(7)]],texture2d<float> foliage [[texture(8)]],
    texture2d<float> planeImage [[texture(9)]],texture2d<float> cracks [[texture(10)]],texture2d<float> aggregate [[texture(11)]],
    texture2d<float> binder [[texture(12)]],texture2d<float> sward [[texture(13)]],
    depth2d<float> leftDepth [[texture(14)]],depth2d<float> rightDepth [[texture(15)]]){
    return shadeSample<true,true>(in,view,grain,surfaces,nearShadow,distantShadow,signs,probe,mirror,display,foliage,planeImage,cracks,aggregate,binder,sward,leftDepth,rightDepth);
}
fragment float4 solidColor(Varying in [[stage_in]],constant View& view [[buffer(1)]],
    texture2d<float> grain [[texture(0)]],texture2d<float> surfaces [[texture(1)]],
    depth2d<float> nearShadow [[texture(2)]],depth2d<float> distantShadow [[texture(3)]],
    texture2d<float> signs [[texture(4)]],texturecube<float> probe [[texture(5)]],
    texture2d<float> mirror [[texture(6)]],texture2d<float> display [[texture(7)]],texture2d<float> foliage [[texture(8)]],
    texture2d<float> planeImage [[texture(9)]],texture2d<float> cracks [[texture(10)]],texture2d<float> aggregate [[texture(11)]],
    texture2d<float> binder [[texture(12)]],texture2d<float> sward [[texture(13)]],
    depth2d<float> leftDepth [[texture(14)]],depth2d<float> rightDepth [[texture(15)]]){
    return shadeSample<false>(in,view,grain,surfaces,nearShadow,distantShadow,signs,probe,mirror,display,foliage,planeImage,cracks,aggregate,binder,sward,leftDepth,rightDepth);
}

// Rigid draws can use their undistorted local coordinates directly.
// The renderer checks all object flags before choosing this pass.
// Keep full precision vertices for small lettering and moving shadows.
struct RigidPoint {
    float4 position [[position]];
    float3 world,normal,local;
    float4 color;
    float2 uv;
    float kind [[flat]];
    uint code [[flat]];
};
vertex RigidPoint rigidPass(uint i [[vertex_id]],device const Vertex* vtx [[buffer(0)]],
    constant View& view [[buffer(1)]],constant Object& obj [[buffer(2)]]){
    Vertex v=vtx[i];
    float scale=curbScale(v.p,v.kind,view);
    float3 local=curbVertex(v.p,v.kind,scale);
    float4 world=obj.transform*float4(local,1.);
    float3 relative=(obj.transform[3].xyz-view.eye.xyz)+(obj.transform*float4(local,0.)).xyz;
    float4 clip=view.clip*float4(relative,1.);
    if(v.kind==float(Marking)||v.kind==float(TrailMark)||v.kind==float(WetMark))clip.z+=min(.000003*clip.w,.00086);
    float3 direction=v.n;
    if(scale!=1.f&&v.kind==float(Ground))direction=normalize(float3(direction.xy*scale,direction.z));
    float3 n=(obj.transform*float4(direction,0.)).xyz;
    return {clip,world.xyz,n,float3(v.p),float4(v.color)/255.,v.uv,v.kind,v.weights};
}
fragment float4 rigidColor(RigidPoint v [[stage_in]],constant View& view [[buffer(1)]],
    texture2d<float> grain [[texture(0)]],texture2d<float> surfaces [[texture(1)]],
    depth2d<float> nearShadow [[texture(2)]],depth2d<float> distantShadow [[texture(3)]],
    texture2d<float> signs [[texture(4)]],texturecube<float> probe [[texture(5)]],
    texture2d<float> mirror [[texture(6)]],texture2d<float> display [[texture(7)]],texture2d<float> foliage [[texture(8)]],
    texture2d<float> planeImage [[texture(9)]],texture2d<float> cracks [[texture(10)]],texture2d<float> aggregate [[texture(11)]],
    texture2d<float> binder [[texture(12)]],texture2d<float> sward [[texture(13)]],
    depth2d<float> leftDepth [[texture(14)]],depth2d<float> rightDepth [[texture(15)]]){
    Varying in={v.position,v.world,v.normal,v.local,v.color,v.uv,float4(0),v.kind,0.,v.local,v.code,float4(0)};
    return shadeSample<false>(in,view,grain,surfaces,nearShadow,distantShadow,signs,probe,mirror,display,foliage,planeImage,cracks,aggregate,binder,sward,leftDepth,rightDepth);
}

fragment float4 bodyColor(Varying variable [[stage_in]],constant View& view [[buffer(1)]],
    texture2d<float> grain [[texture(0)]],texture2d<float> surfaces [[texture(1)]],
    depth2d<float> nearShadow [[texture(2)]],depth2d<float> distantShadow [[texture(3)]],
    texture2d<float> signs [[texture(4)]],texturecube<float> probe [[texture(5)]],
    texture2d<float> mirror [[texture(6)]],texture2d<float> display [[texture(7)]],texture2d<float> foliage [[texture(8)]],
    texture2d<float> planeImage [[texture(9)]],texture2d<float> cracks [[texture(10)]],texture2d<float> aggregate [[texture(11)]],
    texture2d<float> binder [[texture(12)]],texture2d<float> sward [[texture(13)]],
    depth2d<float> leftDepth [[texture(14)]],depth2d<float> rightDepth [[texture(15)]]){
    Varying in=variable;
    in.kind=float(Body);
    return shadeSample<false>(in,view,grain,surfaces,nearShadow,distantShadow,signs,probe,mirror,display,foliage,planeImage,cracks,aggregate,binder,sward,leftDepth,rightDepth);
}

// The hillside and the trees share their final shading with the
// rest of the world. Their material is known before the draw, which
// lets the compiler omit the car's damage, lights and interior.
fragment float4 ridgeColor(RigidPoint v [[stage_in]],constant View& view [[buffer(1)]],
    texture2d<float> grain [[texture(0)]],texture2d<float> surfaces [[texture(1)]],
    depth2d<float> nearShadow [[texture(2)]],depth2d<float> distantShadow [[texture(3)]],
    texture2d<float> signs [[texture(4)]],texturecube<float> probe [[texture(5)]],
    texture2d<float> mirror [[texture(6)]],texture2d<float> display [[texture(7)]],texture2d<float> foliage [[texture(8)]],
    texture2d<float> planeImage [[texture(9)]],texture2d<float> cracks [[texture(10)]],texture2d<float> aggregate [[texture(11)]],
    texture2d<float> binder [[texture(12)]],texture2d<float> sward [[texture(13)]],
    depth2d<float> leftDepth [[texture(14)]],depth2d<float> rightDepth [[texture(15)]]){
    Varying in={v.position,v.world,v.normal,v.local,v.color,v.uv,float4(0),float(Hill),0.,v.local,v.code,float4(0)};
    return shadeSample<false>(in,view,grain,surfaces,nearShadow,distantShadow,signs,probe,mirror,display,foliage,planeImage,cracks,aggregate,binder,sward,leftDepth,rightDepth);
}

fragment float4 singlePassTrees(Varying v [[stage_in]],constant View& view [[buffer(1)]],
    texture2d<float> grain [[texture(0)]],texture2d<float> surfaces [[texture(1)]],
    depth2d<float> nearShadow [[texture(2)]],depth2d<float> distantShadow [[texture(3)]],
    texture2d<float> signs [[texture(4)]],texturecube<float> probe [[texture(5)]],
    texture2d<float> mirror [[texture(6)]],texture2d<float> display [[texture(7)]],texture2d<float> foliage [[texture(8)]],
    texture2d<float> planeImage [[texture(9)]],texture2d<float> cracks [[texture(10)]],texture2d<float> aggregate [[texture(11)]],
    texture2d<float> binder [[texture(12)]],texture2d<float> sward [[texture(13)]],
    depth2d<float> leftDepth [[texture(14)]],depth2d<float> rightDepth [[texture(15)]]){
    Varying in=v;
    in.kind=float(Tree);
    if(v.kind==float(Foliage)){
        in.kind=float(Foliage);
    }
    return shadeSample<true>(in,view,grain,surfaces,nearShadow,distantShadow,signs,probe,mirror,display,foliage,planeImage,cracks,aggregate,binder,sward,leftDepth,rightDepth);
}
// The depth pass wrote only visible leaves and trunks. Do not mask
// colour again. This lets the GPU reject covered fragments before
// it fetches shadow, material and atmosphere samples.
[[early_fragment_tests]]
fragment float4 forestColor(Varying v [[stage_in]],constant View& view [[buffer(1)]],
    texture2d<float> grain [[texture(0)]],texture2d<float> surfaces [[texture(1)]],
    depth2d<float> nearShadow [[texture(2)]],depth2d<float> distantShadow [[texture(3)]],
    texture2d<float> signs [[texture(4)]],texturecube<float> probe [[texture(5)]],
    texture2d<float> mirror [[texture(6)]],texture2d<float> display [[texture(7)]],texture2d<float> foliage [[texture(8)]],
    texture2d<float> planeImage [[texture(9)]],texture2d<float> cracks [[texture(10)]],texture2d<float> aggregate [[texture(11)]],
    texture2d<float> binder [[texture(12)]],texture2d<float> sward [[texture(13)]],
    depth2d<float> leftDepth [[texture(14)]],depth2d<float> rightDepth [[texture(15)]]){
    Varying in=v;
    in.kind=float(Tree);
    if(v.kind==float(Foliage)){
        in.kind=float(Foliage);
    }
    return shadeSample<false>(in,view,grain,surfaces,nearShadow,distantShadow,signs,probe,mirror,display,foliage,planeImage,cracks,aggregate,binder,sward,leftDepth,rightDepth);
}

// Pre-rasterized type and signed distance shapes share a single draw.
struct InkVertex {
    packed_float2 p,uv,point,halfSize;
    float radius,border;
    uchar4 tint;
};
struct InkVarying {
    float4 position [[position]];
    float2 uv,point;
    float4 shape [[flat]];
    float4 tint;
};
vertex InkVarying inkVertex(uint i [[vertex_id]],device const InkVertex* data [[buffer(0)]]){
    InkVertex v=data[i];
    return {float4(v.p,0.,1.),float2(v.uv),float2(v.point),
        float4(v.halfSize,v.radius,v.border),float4(v.tint)*(1./255.)};
}
fragment half4 inkFragment(InkVarying v [[stage_in]],texture2d<half> fonts [[texture(0)]],
                           texture2d<half> rear [[texture(1)]]){
    float alpha=v.tint.a;
    float3 col=v.tint.rgb;
    if(v.shape.x>0&&(v.shape.z>0||v.shape.w>0)){
        float2 local=abs(v.point)-v.shape.xy+v.shape.z;
        float d=length(max(local,float2(0)))+min(max(local.x,local.y),0.f)-v.shape.z;
        if(v.shape.w>0)d=abs(d+v.shape.w*.5)-v.shape.w*.5;
        alpha*=saturate(.5-d/max(.26,fwidth(d)));
    }
    if(v.shape.w<-2.5){
        return half4(rear.sample(image,v.uv).rgb*half(alpha),half(alpha));
    }
    if(v.shape.w<-1.5){
        float depth=waterDepth(v.point);
        float3 deep=float3(.569,.882,1.);
        float3 shallow=float3(.125,.212,.271);
        float3 tint=mix(shallow,deep,.84*saturate((depth-.85)/6.15));
        if(v.point.x>v.shape.z)tint=shallow*.62;
        return half4(half3(tint),1.h);
    }
    if(v.shape.w<0){
        constexpr float2 size=float2(2048,3456);
        float2 p=v.uv*size;
        if(p.x<24||p.y<2232||p.x>2024||p.y>3432)discard_fragment();
        half4 tex=fonts.sample(image,v.uv);
        return tex*half(alpha);
    }
    if(v.uv.x>=0){
        alpha*=fonts.sample(image,v.uv,bias(-.32f)).a;
    }
    return half4(half3(col)*half(alpha),half(alpha));
}
