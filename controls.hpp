// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <XPLMUtilities.h>

namespace port {
struct Controls {
    float brightness=.9f, stow=0, xwind=0, target=0;
    int declutter=0;
    double last=-1;
    float pressed=0;
    double releaseAt=0;
    XPLMDataRef access[4]{};
    struct Key {const char* name;const char* label;XPLMCommandRef ref=nullptr;};
    Key keys[5]={{"ToLissHUD/stow_toggle","Stow / deploy combiner"},
                 {"ToLissHUD/xwind","NORM / X-WIND"},
                 {"ToLissHUD/declutter","Cycle declutter"},
                 {"ToLissHUD/brighter","Brightness +"},
                 {"ToLissHUD/dimmer","Brightness -"}};
    static float read(void* p){return *static_cast<float*>(p);}
    static void write(void* p,float v){if (std::isfinite(v)) *static_cast<float*>(p)=std::clamp(v,0.f,1.f);}
    static int handle(XPLMCommandRef cmd,XPLMCommandPhase phase,void* p) {
        auto& c=*static_cast<Controls*>(p);
        if (phase!=xplm_CommandBegin) return 1;
        if (cmd==c.keys[0].ref) c.target=1-c.target;
        if (cmd==c.keys[1].ref) c.xwind=1-c.xwind;
        if (cmd==c.keys[2].ref) {
            c.declutter=(c.declutter+1)%3;
            c.pressed=1;
            c.releaseAt=XPLMGetElapsedTime()+.16;
        }
        if (cmd==c.keys[3].ref) write(&c.brightness,c.brightness+.05f);
        if (cmd==c.keys[4].ref) write(&c.brightness,c.brightness-.05f);
        return 1;
    }
    void start() {
        const char* names[]={"ToLissHUD/brightness","ToLissHUD/stow","ToLissHUD/xwind_active","ToLissHUD/pressed"};
        float* values[]={&brightness,&stow,&xwind,&pressed};
        for (int i=0;i<4;i++) access[i]=XPLMRegisterDataAccessor(names[i],xplmType_Float,i==0,
            nullptr,nullptr,read,i==0?write:nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,
            nullptr,nullptr,values[i],values[i]);
        for (auto& key:keys) {
            key.ref=XPLMCreateCommand(key.name,key.label);
            XPLMRegisterCommandHandler(key.ref,handle,1,this);
        }
    }
    void stop(){
        for (auto& key:keys) XPLMUnregisterCommandHandler(key.ref,handle,1,this);
        for (auto ref:access) if (ref) XPLMUnregisterDataAccessor(ref);
    }
    void animate(double now) {
        if (now>=releaseAt) pressed=0;
        float step=float(std::clamp(now-last,0.,.1)*.48);
        stow+=std::clamp(target-stow,-step,step);
        last=now;
    }
};

}
#include "projection.hpp"
