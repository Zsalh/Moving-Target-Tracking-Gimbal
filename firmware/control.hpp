#pragma once
// No runtime, allocation or I/O in the controller. SI units, except time in ms.
namespace track {
struct Vec {
    float x,y,z;
    Vec operator+(Vec b) const {return {x+b.x,y+b.y,z+b.z};}
    Vec operator-(Vec b) const {return {x-b.x,y-b.y,z-b.z};}
    Vec operator*(float k) const {return {x*k,y*k,z*k};}
    float dot(Vec b) const {return x*b.x+y*b.y+z*b.z;}
    Vec cross(Vec b) const {return {y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x};}
    Vec unit() const {return *this*(1.f/__builtin_sqrtf(dot(*this)));}
};
struct Pose {
    float w;
    Vec v;
    Vec rotate(Vec a) const {
        Vec t=v.cross(a)*2;
        return a+t*w+v.cross(t);
    }
    Vec inverse(Vec a) const {return Pose{w,v*(-1)}.rotate(a);}
    void integrate(Vec rate) {
        Vec h=rate*.0005f;
        float s=w-v.dot(h);
        Vec u=v+h*w+v.cross(h);
        float k=1.f/__builtin_sqrtf(s*s+u.dot(u));
        w=s*k;
        v=u*k;
    }
};

enum Mode {Camera, Imu, Late, Aligned, Search};
struct Input {
    int tick,mode,capture; // -1 for no detection
    Vec gyro,accel; // camera coordinates, rad/s and specific force in g
    float jointPanRate,jointTiltRate; // ideal encoder rates, Camera mode only
    float right,down; // normalized image plane
};
struct Output {
    float pan,tilt,cmdPan,cmdTilt;
    Vec forward;
    int last;
};
static_assert(sizeof(Input)==52 && sizeof(Output)==32, "check packet layout");

inline float limit(float x,float bound) {
    return x>bound ? bound : (x < -bound ? -bound : x);
}
struct RatePI {
    float integral;
    float update(float error,float inertia) {
        float raw=inertia*340.f*error+integral;
        float u=limit(raw,.08f);
        if (u==raw || error*raw<0)
            integral=limit(integral+inertia*15.f*error,.08f);
        return u;
    }
};

struct Controller {
    Pose pose,history[128];
    Vec previous,target,velocity,offset;
    RatePI pan,tilt;
    int last,arrival;
    float yawCmd,pitchCmd;

    void measure(const Input& s) {
        int age=s.tick-s.capture;
        if (s.mode==Imu || s.capture<0 || age<0 || age>=128 || s.capture<=last) return;
        offset=Vec{1,s.right,s.down}.unit();
        // Late treats the delayed image as a current sighting. Both filters use
        // the same frame intervals and gains under fixed transport delay.
        Pose ref=s.mode>=Aligned ? history[s.capture%128] : pose;
        Vec ray=ref.rotate(offset);
        float dt=(s.capture-last)*.001f;
        Vec predicted=target+velocity*dt;
        Vec residual=ray-predicted;
        if (last<0 || dt>.15f || residual.dot(residual)>.0016f) {
            target=ray;
            velocity={};
        } else {
            target=(predicted+residual*.78f).unit();
            velocity=velocity+residual*(.29f/dt);
            velocity=velocity-target*target.dot(velocity);
        }
        last=s.capture;
        arrival=s.tick;
    }

    Output step(const Input& s) {
        if (!s.tick) {
            Vec up=s.accel.unit();
            Vec axis=up.cross({0,0,-1});
            float w=__builtin_sqrtf(.5f*(1-up.z));
            pose=w>.001f ? Pose{w,axis*(.5f/w)} : Pose{1,{}};
            last=-1;
        } else if (s.mode!=Camera) {
            // Body specific force points up at rest. Align gravity, never heading.
            Vec up=pose.inverse({0,0,-1});
            Vec corr=s.accel.unit().cross(up)*.65f;
            pose.integrate((previous+s.gyro)*.5f+corr);
        }
        previous=s.gyro;
        history[s.tick%128]=pose;
        measure(s);
        bool optical=s.mode==Camera;
        if (s.tick%10==0) {
            yawCmd=pitchCmd=0;
            int age=s.tick-last;
            if (last>=0 && age<=150) {
                if (optical) {
                    yawCmd=12*offset.y;
                    pitchCmd=-12*offset.z;
                } else {
                    float horizon=(s.tick-(s.mode==Late ? arrival : last))*.001f;
                    Vec e=pose.inverse(target+velocity*horizon);
                    Vec ff=pose.inverse(velocity);
                    yawCmd=21*e.y+ff.y;
                    pitchCmd=-21*e.z-ff.z;
                }
            }
            // Optional acquisition only. Search left first, then back across
            // the initial heading. No world heading or marker truth is used.
            if (s.mode==Search && last<0 && s.tick>=100) {
                int phase=(s.tick-100)%2600;
                yawCmd=(phase<650 || phase>=1950) ? -1.6f : 1.6f;
            }
            yawCmd=limit(yawCmd,1.8f);
            pitchCmd=limit(pitchCmd,1.8f);
        }
        float u=pan.update(yawCmd-(optical?s.jointPanRate:s.gyro.z),.0005f);
        float v=tilt.update(pitchCmd-(optical?s.jointTiltRate:s.gyro.y),.0002f);
        return {u,v,yawCmd,pitchCmd,pose.rotate({1,0,0}),last};
    }
};
} // namespace track


