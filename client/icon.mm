#include "draw.hpp"
using namespace pg::art;
using namespace pg::art::ui;
int main(int argc,char** argv){
    @autoreleasepool{
        if(argc!=2)return 1;
        [NSApplication sharedApplication];
        for(int size:{16,32,128,256,512})for(int scale:{1,2}){
            Bitmap b(size*scale,size*scale);
            b.draw([&]{
                Scope s(0,0,size*scale/1024.);
                auto box=[NSBezierPath bezierPathWithRoundedRect:NSMakeRect(92,92,840,840) xRadius:189 yRadius:189];
                [box addClip];
                gradient(88,88,848,848,0x39464e,0x0d1117,1,1,true);
                for(int i=0;i<42;i++){
                    double y=300+i*4.5;
                    double f=i/42.;
                    stroke({{0,y+f*328},{1024,y-f*108}},0x92bbd4,1.3,.055);
                }
                emblem(198,199,624,0x0c1012);emblem(195,182,624,accent);
                polygon({{195,709},{429,279},{566,279},{556,298},{439,298},{209,709}},0xffb283,.82);
                polygon({{409,709},{643,279},{780,279},{769,298},{654,298},{424,709}},0xffb283,.82);
                border(96,96,832,832,white,.1,187,6);
            });
            b.png(pg::fs::path(argv[1])/fmt("icon_%dx%d%s.png",size,size,scale==1?"":"@2x"));
        }
    }
    return 0;
}
