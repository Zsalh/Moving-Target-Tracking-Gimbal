// Orthographic product view of the logged mechanism. Display geometry only.
// Lengths are illustrative. The three part transforms come directly from the log.
#include <algorithm>
#include <cmath>
#include <vector>
#include <cstdint>

namespace {
constexpr float pi=3.14159265f;
struct V {
    float x,y,z;
    V operator+(V b) const {return {x+b.x,y+b.y,z+b.z};}
    V operator-(V b) const {return {x-b.x,y-b.y,z-b.z};}
    V operator*(float k) const {return {x*k,y*k,z*k};}
    float dot(V b) const {return x*b.x+y*b.y+z*b.z;}
    V cross(V b) const {return {y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x};}
    V unit() const {return *this*(1.f/std::sqrt(std::max(1e-16f,dot(*this))));}
};
constexpr V X{1,0,0},Y{0,1,0},Z{0,0,1};
enum Finish { Charcoal, Black, Titanium, Satin, Steel, Rubber, Copper, Glass, Hole, Index };
struct Face {V a,b,c; Finish m;};
using Mesh=std::vector<Face>;
struct Builder {
    Mesh faces;
    void quad(V a,V b,V c,V d,Finish m) {
        faces.push_back({a,b,c,m});
        faces.push_back({a,c,d,m});
    }
    // Extrusion with a flat chamfer on each edge.
    void box(V p,V size,Finish m,float bevel=0) {
        V axis[]={X,Y,Z};
        float h[]={size.x/2,size.y/2,size.z/2};
        float r=std::min(bevel,*std::min_element(h,h+3)*.94f);
        for(int i=0;i<3;i++) {
            int j=(i+1)%3,k=(i+2)%3;
            for(float s:{-1.f,1.f}) {
                V a=p+axis[i]*(s*h[i]),b=axis[j]*(h[j]-r),c=axis[k]*(h[k]-r);
                quad(a-b-c,a+b-c,a+b+c,a-b+c,m);
                if(r>0) for(float t:{-1.f,1.f}){
                    V u=a+b*t,v=u+axis[j]*(t*r)-axis[i]*(s*r);
                    quad(u-c,v-c,v+c,u+c,m);
                }
            }
        }
        if(r>0) for(float i:{-1.f,1.f}) for(float j:{-1.f,1.f}) for(float k:{-1.f,1.f}){
            V q=p+V{i*(h[0]-r),j*(h[1]-r),k*(h[2]-r)};
            faces.push_back({q+X*(i*r),q+Y*(j*r),q+Z*(k*r),m});
        }
    }
    // Coaxial ring bounded by two radii. A zero radius closes a disk.
    void ring(V p,V axis,float z0,float r0,float z1,float r1,Finish m,int n=96){
        V u=std::abs(axis.x)>.5f?Y:X,v=axis.cross(u);
        V prev=u;
        for(int i=1;i<=n;i++){
            float a=2*pi*i/n;
            V next=u*std::cos(a)+v*std::sin(a);
            V l=p+axis*z0,r=p+axis*z1;
            quad(l+prev*r0,l+next*r0,r+next*r1,r+prev*r1,m);
            prev=next;
        }
    }
    void drum(V p,V axis,float l,float r,float radius,Finish m,float edge=.01f,int n=96){
        float d=std::min((r-l)*.4f,edge);
        ring(p,axis,l,0,l,radius-d,m,n);
        ring(p,axis,l,radius-d,l+d,radius,m,n);
        ring(p,axis,l+d,radius,r-d,radius,m,n);
        ring(p,axis,r-d,radius,r,radius-d,m,n);
        ring(p,axis,r,radius-d,r,0,m,n);
    }
    void bolt(V p,V axis,float radius=.044f){
        drum(p,axis,0,.009f,radius,Hole,.003f,16);
        drum(p,axis,.008f,.015f,radius*.77f,Steel,.004f,16);
        drum(p,axis,.015f,.017f,radius*.43f,Hole,0,6);
    }
};
Mesh pedestal(){
    Builder b;
    b.drum({},Z,1.44,1.53,1.38,Rubber,.025);
    b.drum({},Z,1.31,1.47,1.47,Charcoal,.035);
    b.drum({},Z,1.29,1.32,1.42,Steel);
    b.drum({},Z,1.12,1.30,1.17,Black,.024);
    b.drum({},Z,1.15,1.21,1.175,Titanium);
    b.drum({},Z,1.08,1.13,1.1,Rubber);
    for(int i=0;i<12;i++){
        float a=i*pi/6;
        b.bolt({1.32f*cosf(a),1.32f*sinf(a),1.31f},Z*(-1),.066f);
    }
    for(int i=0;i<120;i++){
        float a=i*pi/60;
        V n{cosf(a),sinf(a),0},t=Z.cross(n)*.005f;
        V p=n*1.171f+Z*1.22f, q=p+Z*(i%5==0?.06f:.03f);
        b.quad(p-t,p+t,q+t,q-t,Index);
    }
    b.box({1.46,0,1.39},{.027,.12,.106},Copper,.006);
    b.box({1.18,0,1.21},{.024,.046,.168},Copper,.005);
    return b.faces;
}
Mesh cradle(){
    Builder b;
    b.drum({},Z,.99,1.09,1.04,Charcoal,.018);
    b.drum({},Z,.96,1.005,.99,Steel);
    b.drum({},Z,.83,.97,.97,Black,.025);
    b.box({0,0,.87},{.82,2.02,.22},Titanium,.05);
    for(float side:{-1.f,1.f}){
        V axis=Y*side;
        b.box({0,side*.92f,.375},{.76,.218,1.06},Titanium,.055);
        b.box({0,side*1.029f,.566},{.48,.012,.38},Charcoal,.006);
        for(int i=0;i<4;i++) b.box({0,side*1.037f,.47f+.058f*i},{.37,.015,.024},Black,.006);
        b.drum({},axis,.657,.81,.30,Black);
        b.drum({},axis,.79,1.065,.423,Titanium,.04);
        b.drum({},axis,1.04,1.09,.375,Black);
        b.drum({},axis,1.086,1.125,.346,Steel,.015);
        b.drum({},axis,1.12,1.16,.321,Charcoal,.016);
        b.drum({},axis,1.155,1.175,.209,Black);
        b.drum({},axis,1.171,1.19,.156,Satin);
        b.drum({},axis,1.188,1.192,.115,Charcoal);
        for(int i=0;i<6;i++){
            float a=i*pi/3;
            b.bolt(axis*1.16f+V{.266f*cosf(a),0,.266f*sinf(a)},axis,.035f);
        }
        for(float t:{-.255f,.255f}) b.bolt(axis*1.03f+V{t,0,.804},axis);
    }
    return b.faces;
}
Mesh camera(){
    Builder b;
    b.box({-.25,0,0},{1.23,1.38,1.11},Satin,.108);
    b.box({-.832,0,0},{.185,1.396,1.123},Black,.078);
    b.box({.326,0,0},{.145,1.404,1.14},Charcoal,.065);
    b.box({.406,0,0},{.04,1.26,1.025},Black,.018);
    b.box({-.26,0,-.551},{.844,1.02,.038},Charcoal,.014);
    for(int i=0;i<12;i++){
        float x=-.636f+i*.068f;
        b.box({x,0,-.584},{.04,.94,.048},Titanium,.012);
    }
    for(float s:{-1.f,1.f}){
        for(float t:{-1.f,1.f}){
            b.bolt({.431f,.553f*s,.437f*t},X);
            b.bolt({-.25f+.48f*s,.55f*t,-.556f},Z*(-1));
        }
        b.box({-.25f,.695f*s,0},{1.04,.018,.78},Titanium,.009);
        for(int i=0;i<6;i++) b.box({-.59f,.706f*s,-.28f+i*.105f},{.122,.009,.023},Black);
    }
    b.drum({},X,.425,.505,.497,Steel,.015);
    b.drum({},X,.503,.583,.476,Black);
    b.drum({},X,.578,.604,.471,Copper);
    b.drum({},X,.60,.97,.45,Charcoal,.016);
    for(int i=0;i<9;i++) b.drum({},X,.619f+.036f*i,.64f+.036f*i,.467,Black,.007);
    b.drum({},X,.956,1.04,.427,Steel);
    b.drum({},X,1.01,1.205,.478,Black,.018);
    for(int i=0;i<100;i++){
        float a=2*pi*i/100;
        V n{0,cosf(a),sinf(a)},t=X.cross(n)*.0075f;
        V p=n*.479f+X*1.035f,q=p+X*.142f;
        b.quad(p-t,p+t,q+t,q-t,Charcoal);
    }
    b.ring({},X,1.20,.47,1.245,.448,Titanium);
    b.ring({},X,1.245,.448,1.245,.405,Black);
    b.ring({},X,1.245,.405,1.225,.389,Steel);
    b.ring({},X,1.225,.389,1.207,.351,Hole);
    for(int k=0;k<16;k++){
        float u=k/16.f,v=(k+1)/16.f;
        b.ring({},X,1.211f+.031f*(1-u*u),u*.35f,1.211f+.031f*(1-v*v),v*.35f,Glass);
    }
    return b.faces;
}
const V colors[]={{49,56,66},{26,31,39},{106,116,126},{164,172,178},{123,132,140},
                  {19,22,26},{224,140,55},{9,25,40},{8,10,13},{223,226,220}};
float sq(float x){return x*x;}
float sat(float x){return std::clamp(x,0.f,1.f);}
V shade(V n,Finish m) {
    if(m==Hole||m==Index) return colors[m];
    float key=sat(n.dot({-.44f,-.73f,.52f}));
    float top=sat(-n.y);
    float edge=sat(n.dot({.92f,-.28f,.14f}));
    float band=std::exp(-sq((n.x+.33f)*7))*sat(-n.y*3);
    float side=std::exp(-sq((n.x-.77f)*18));
    float rim=std::pow(1-sat(n.z),3.f);
    float spec=(m==Black?.65f:m==Steel?1.25f:m==Rubber?.16f:.8f);
    return colors[m]*(.38f+.59f*key+.30f*top+.27f*edge)
        + V{1,.98,.94}*((band*91+side*65+36*sq(top))*spec)
        + V{.68,.82,1}*((rim*104+sq(edge)*54)*spec);
}
V optic(float x,float y){
    float r=std::sqrt(x*x+y*y);
    V col=V{5,10,17}+V{10,47,69}*(.36f+.36f*y)
        +V{19,75,95}*std::exp(-sq((r-.80f)*19))
        +V{17,45,56}*std::exp(-sq((r-.63f)*43))
        +V{34,17,52}*std::exp(-sq((r-.92f)*66));
    if(r<.48f) col=V{4,8,15}+V{7,17,25}*r;
    float u=.86f*x-.51f*y,v=.51f*x+.86f*y;
    float light=sat((.23f-std::abs(u+.24f))*25)*sat((.11f-std::abs(v+.54f+r*r*.23f))*34);
    return col+V{130,175,193}*light+V{22,82,97}*std::exp(-sq((v-.52f)*5)-sq((u-.27f)*3))
        +V{87,130,170}*std::exp(-sq((x+.18f)*12)-sq((y+.22f)*14));
}

struct Raster {
    int w,h;
    float scale;
    std::vector<float> z;
    std::vector<V> image;
    Raster(int w,int h):w(w),h(h),scale(h*.307f),z(w*h,-10000),image(w*h){}
    void draw(const Mesh& mesh,const float* mat){
        auto project=[&](V p){
            V q;
            q.x=mat[0]*p.x+mat[1]*p.y+mat[2]*p.z;
            q.y=mat[3]*p.x+mat[4]*p.y+mat[5]*p.z;
            q.z=mat[6]*p.x+mat[7]*p.y+mat[8]*p.z;
            return q*scale+V{w*.556f,h*.339f,0};
        };
        for(auto f:mesh){
            V a=project(f.a),b=project(f.b),c=project(f.c),u=b-a,v=c-a;
            V normal=u.cross(v);
            if(std::abs(normal.z)<.0001f) continue;
            V n=normal.unit()*(normal.z>0?1.f:-1.f);
            V rgb=shade(n,f.m);
            int xmin=std::max(0,int(std::min({a.x,b.x,c.x}))),xmax=std::min(w-1,int(std::max({a.x,b.x,c.x})));
            int ymin=std::max(0,int(std::min({a.y,b.y,c.y}))),ymax=std::min(h-1,int(std::max({a.y,b.y,c.y})));
            float inv=1/normal.z;
            // Span fill avoids testing the interior of each annular surface.
            V p=a,q=b,r=c;
            if(p.y>q.y)std::swap(p,q);
            if(q.y>r.y)std::swap(q,r);
            if(p.y>q.y)std::swap(p,q);
            auto at=[](V a,V b,float y){
                return a.x+(b.x-a.x)*((y-a.y)/std::max(.00001f,b.y-a.y));
            };
            for(int y=ymin;y<=ymax;y++) {
                float row=y+.5f;
                if(row<p.y||row>=r.y) continue;
                float left=at(p,r,row),right=row<q.y?at(p,q,row):at(q,r,row);
                if(left>right)std::swap(left,right);
                int x0=std::max(xmin,int(left)),x1=std::min(xmax,int(right));
                for(int x=x0;x<=x1;x++){
                    float dx=x+.5f-a.x,dy=y+.5f-a.y;
                    float l=(dx*v.y-dy*v.x)*inv,k=(dy*u.x-dx*u.y)*inv;
                    if(l<-.00001f||k<-.00001f||l+k>1.00001f)continue;
                    int j=w*y+x;
                    float depth=a.z+u.z*l+v.z*k;
                    if(depth<=z[j]) continue;
                    z[j]=depth;
                    if(f.m==Glass){
                        V p=f.a+(f.b-f.a)*l+(f.c-f.a)*k;
                        image[j]=optic(p.y/.35f,p.z/.35f);
                    } else image[j]=rgb;
                }
            }
        }
    }
    void output(unsigned char* out,int ss){
        const int W=w/ss,H=h/ss;
        for(int y=0;y<H;y++)for(int x=0;x<W;x++){
            int j=(y*w+x)*ss;
            V col{};
            float u=(float(x)/W-.556f),v=float(y)/H;
            float glow=std::exp(-sq(u*2.5f)-sq((v-.41f)*1.75f));
            float shadow=std::exp(-sq((v-.877f)*11)-sq(u*3.9f));
            V bg=V{17,23,31}+V{40,47,54}*glow-V{15,18,22}*shadow;
            // Local depth discontinuities shade creases and contact surfaces.
            float occ=0;
            if(z[j]>-9000 && x>18 && y>18 && x<W-18 && y<H-18){
                for(int r:{4,9,17})for(int d:{w,1,-w,-1,w+1,w-1,1-w,-w-1}){
                    float dz=(z[j+r*ss*d]-z[j])/ss;
                    if(dz>r*.8f)occ+=sat((dz-r*.8f)/r)*sat(1-dz/190);
                }
            }
            for(int a=0;a<ss;a++)for(int b=0;b<ss;b++){
                int i=j+a*w+b;
                col=col+(z[i]<-9000?bg:image[i]*(1-occ*.033f));
            }
            col=col*(1.f/(ss*ss));
            for(float channel:{col.x,col.y,col.z}) *out++=uint8_t(std::clamp(channel+.5f,0.f,255.f));
        }
    }
};
}
extern "C" void render(unsigned char* out,int width,int height,int ss,const float* transforms){
    static const Mesh base=pedestal(),pan=cradle(),tilt=camera();
    Raster view(width*ss,height*ss);
    view.draw(base,transforms);
    view.draw(pan,transforms+9);
    view.draw(tilt,transforms+18);
    view.output(out,ss);
}
