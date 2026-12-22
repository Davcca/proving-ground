#pragma once
#include "mesh.hpp"
#include <vector>

// The checks query the already-converted game mesh. No dependency on an
// authoring package, an external geometry library or source downloads.
namespace clearance {
using namespace pg;
struct Triangle {
    V a,b,c;
    V center()const{return (a+b+c)/3;}
    V normal()const{return unit(cross(b-a,c-a),Z);}
    Triangle local(Pose p)const{return {p.local(a),p.local(b),p.local(c)};}
    Triangle world(Pose p)const{return {p*a,p*b,p*c};}
};
struct Closest {
    double squared=.01;
    V moving{},fixed{};
    double distance()const{return std::sqrt(squared);}
    void add(V p,V q){
        double d=norm2(p-q);
        if(d<squared){squared=d;moving=p;fixed=q;}
    }
};
struct Box {
    V lo{9,9,9},hi{-9,-9,-9};
    void add(V p){
        for(int i=0;i<3;i++){lo[i]=min(lo[i],p[i]);hi[i]=max(hi[i],p[i]);}
    }
    void add(Triangle p){add(p.a);add(p.b);add(p.c);}
    double min2(const Box& b)const{
        V a=b.lo-hi,c=lo-b.hi;
        return sq(max(0.,max(a.x,c.x)))+sq(max(0.,max(a.y,c.y)))+sq(max(0.,max(a.z,c.z)));
    }
};
struct Surface {
    struct Link {Box box;int left=0,right=0,start=0,end=0;};
    std::vector<Triangle> triangles;
    std::vector<Link> links;
    int build(int begin,int end){
        Link s;
        const int node=int(links.size());
        links.emplace_back();
        for(int i=begin;i<end;i++)s.box.add(triangles[i]);
        if(end-begin<=6){s.start=begin;s.end=end;}
        else{
            V e=s.box.hi-s.box.lo;
            int k=e.y>e.x?1:0;
            if(e.z>e[k])k=2;
            int middle=(begin+end)/2;
            std::nth_element(triangles.begin()+begin,triangles.begin()+middle,triangles.begin()+end,
                [k](const Triangle& a,const Triangle& b){return a.center()[k]<b.center()[k];});
            s.left=build(begin,middle);s.right=build(middle,end);
        }
        links[node]=s;
        return node;
    }
    void build(){links.clear();build(0,int(triangles.size()));}
    template<class F>
    void collect(const art::Mesh& mesh,const F& test){
        auto v=[&](size_t i)->const art::Vertex&{return mesh.vertices[mesh.indices[i]];};
        for(size_t i=0;i<mesh.indices.size();i+=3){
            Triangle t{v(i).p,v(i+1).p,v(i+2).p};
            if(test(v(i),t)&&norm2(cross(t.b-t.a,t.c-t.a))>1.e-20)triangles.push_back(t);
        }
    }
    // Minimum of quadratic distance over the two edge parameters. Check
    // both clamped ends and the interior stationary point.
    static void edges(Closest& m,V p,V q,V a,V b){
        V u=q-p,v=b-a,d=p-a;
        double A=dot(u,u),B=dot(u,v),C=dot(v,v),D=dot(d,u),E=dot(d,v);
        double det=A*C-B*B;
        if(det>1.e-25){
            double s=(B*E-C*D)/det,t=(A*E-B*D)/det;
            if(s>=0&&s<=1&&t>=0&&t<=1)m.add(p+u*s,a+v*t);
        }
        if(A>1.e-20){
            m.add(p+u*sat(-D/A),a);
            m.add(p+u*sat((B-D)/A),b);
        }
        if(C>1.e-20){
            m.add(p,a+v*sat(E/C));
            m.add(q,a+v*sat((B+E)/C));
        }
    }
    static void segment(Closest& m,V p,V q,const Triangle& t,bool flip=false){
        V u=t.b-t.a,v=t.c-t.a,n=cross(u,v);
        double np=dot(p-t.a,n),nq=dot(q-t.a,n),nn=dot(n,n);
        if(nn<1.e-26)return;
        auto inner=[&](V r,double h){
            double b=dot(cross(r-t.a,v),n),c=dot(cross(u,r-t.a),n);
            if(b<0||c<0||b+c>nn)return;
            V x=r-n*(h/nn);
            if(flip)m.add(x,r);else m.add(r,x);
        };
        if(np*nq<0)inner(mix(p,q,np/(np-nq)),0.);
        inner(p,np);
        if(flip)return;
        inner(q,nq);
        edges(m,p,q,t.a,t.b);edges(m,p,q,t.b,t.c);edges(m,p,q,t.c,t.a);
    }
    template<class F>
    void visit(Closest& m,const Box& region,const F& check,int i=0)const{
        auto& s=links[i];
        if(region.min2(s.box)>=m.squared)return;
        if(s.left){visit(m,region,check,s.left);visit(m,region,check,s.right);}
        else for(int j=s.start;j<s.end;j++)check(triangles[j]);
    }
    void test(Closest& m,V p,V q)const{
        Box region;region.add(p);region.add(q);
        visit(m,region,[&](const Triangle& t){segment(m,p,q,t);});
    }
    void test(Closest& m,const Triangle& t)const{
        Box region;region.add(t);
        visit(m,region,[&](const Triangle& v){
            segment(m,t.a,t.b,v);segment(m,t.b,t.c,v);segment(m,t.c,t.a,v);
            segment(m,v.a,v.b,t,true);segment(m,v.b,v.c,t,true);segment(m,v.c,v.a,t,true);
        });
    }
};
}

