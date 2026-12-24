#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>
namespace haci {
enum class Face { normal,left,right,happy,dizzy,angry,surprised };
inline std::atomic<Face> current{Face::normal};
struct Motion {
    // Sensor flat, component side up; +Z rotation = counterclockwise viewed from above.
    // If the physical assembly is inverted or screen directions are swapped, set -1.
    static constexpr int direction=1;
    float z=1, yaw=0, px=0, py=0, pz=1;
    int frames=0,hold=0,beats=0,strong=0,gap=0,refractory=0,flip=0;
    int turn_count=0,turn_hold=0;
    Face reaction=Face::normal,turn=Face::normal,candidate=Face::normal;
    // Nominal 40 Hz. Acceleration in g; angular velocity in degrees/s.
    Face step(float a,float b,float c,float u,float v,float w) {
        if (frames==0) { z=c; px=a; py=b; pz=c; }
        z+=0.16f*(c-z);
        const float change=std::sqrt((a-px)*(a-px)+(b-py)*(b-py)+(c-pz)*(c-pz));
        px=a; py=b; pz=c;
        const float tilt_speed=std::sqrt(u*u+v*v);
        if(frames<10){ ++frames; return Face::normal; }

        if(hold>0) --hold;
        if(refractory>0) --refractory;
        if(gap>0 && --gap==0) beats=strong=0;
        if(c<-.65f) { if(flip<8) ++flip; } else flip=0;
        if(flip>=8 || (z<-.55f && c<-.45f)){
            beats=strong=hold=0; turn_count=turn_hold=0;
            turn=candidate=Face::normal; yaw=0; return Face::angry;
        }

        // The direction face is based on yaw rate, NOT lateral acceleration
        // or static tilt. Pure yaw does not count as a shake.
        yaw+=0.45f*(w*direction-yaw);
        Face desired=Face::normal;
        if(z>.45f && c>.35f) {
            if(yaw>30.f) desired=Face::left;
            else if(yaw<-30.f) desired=Face::right;
        }
        if(desired!=Face::normal) {
            if(candidate!=desired) { candidate=desired; turn_count=1; }
            else if(turn_count<3) ++turn_count;
            if(turn_count>=3) { turn=desired; turn_hold=10; }
        } else {
            candidate=Face::normal; turn_count=0;
            if(turn_hold>0 && --turn_hold==0) turn=Face::normal;
        }
        if(z<=.45f || c<=.35f) {
            turn=Face::normal; candidate=Face::normal; turn_count=turn_hold=0;
        }

        // Original shake reactions still use linear acceleration changes and
        // rotation around X/Y. A turn alone is not a shake.
        const bool hit=change>.48f || tilt_speed>185;
        if(change>.105f || tilt_speed>48) {
            if(!refractory) {
                refractory=5; gap=19; ++beats;
                if(hit) ++strong;
                if(strong>=3) { reaction=Face::dizzy; hold=68; strong=beats=0; }
                else if(!hold || reaction!=Face::dizzy) {
                    if(hit) {reaction=Face::surprised;hold=24;}
                    else if(beats>=3 && strong==0) {reaction=Face::happy;hold=38;beats=0;}
                }
            }
        }
        if(hold) return reaction;
        return turn;
    }
};
}

