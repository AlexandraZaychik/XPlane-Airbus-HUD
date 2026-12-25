// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "nd.hpp"
#include <windows.h>
#include <GL/gl.h>
#include <XPLMDisplay.h>
#include <XPLMProcessing.h>
#include <XPLMDataAccess.h>
#include <XPLMUtilities.h>
#include <mutex>
#include <condition_variable>
#include <thread>

namespace port {
// The lit panel is still black at Gauges/after on the tested ToLiss A320.
// Remember that pass's FBO and read it at Window/before, after the instruments
// have rendered. Never change the draw FBO or read the desktop back buffer.
struct NdCapture {
    struct Layout {
        int width,height,x,top;
    };
    static constexpr Layout tolissPanel{4096,4096,1000,505};
    // Calibra beta.4 Panel.png and "ILS APP capt" in A330-200.acf.
    // The text anchor is (755.5,753), with offset (-30,-11).
    static constexpr Layout calibraPanel{2048,1024,700,243};
    Layout layout=tolissPanel;
    using Bind=void (APIENTRY *)(GLenum,GLuint);
    using Exists=GLboolean (APIENTRY *)(GLuint);
    using Check=GLenum (APIENTRY *)(GLenum);
    Bind bind=nullptr;
    Exists exists=nullptr;
    Check check=nullptr;
    HGLRC context=nullptr;
    GLint viewport[4]{},fbo=0;
    double next=0,marked=0;
    XPLMDataRef renderType=nullptr;
    bool registered=false,diagnosed=false;
    struct Hook { NdCapture* owner; };
    Hook gauges{this},window{this};
    struct Sample {
        std::vector<std::string> nearby;
        double time;
        unsigned generation;
        NdStrip strip;
    };
    std::mutex mutex;
    std::condition_variable wake;
    std::unique_ptr<Sample> queued;
    std::thread worker;
    bool stopping=false;
    unsigned generation=0;
    std::vector<std::string> nearby;
    double refreshAt=0;
    std::string logged;
    NdResult latest;

    template<class T> static T proc(const char* name) {
        auto p=wglGetProcAddress(name);
        auto addr=reinterpret_cast<uintptr_t>(p);
        return addr>3 && addr!=UINTPTR_MAX ? reinterpret_cast<T>(p) : nullptr;
    }
    void mark(double now) {
        if(XPLMGetDatai(renderType)!=2) return;
        fbo=0;
        auto current=wglGetCurrentContext();
        if(!current) return;
        if(current!=context) {
            context=current;
            bind=proc<Bind>("glBindFramebuffer");
            exists=proc<Exists>("glIsFramebuffer");
            check=proc<Check>("glCheckFramebufferStatus");
        }
        glGetIntegerv(GL_VIEWPORT,viewport);
        if(!bind || !exists || !check || viewport[2]!=layout.width || viewport[3]!=layout.height) {
            if(!diagnosed) {
                char line[200];
                std::snprintf(line,sizeof line,"[ToLissHUD] ND capture unavailable: expected %dx%d lit panel and read FBO support.\n",
                    layout.width,layout.height);
                XPLMDebugString(line);
            }
            diagnosed=true;
            next=now+5;
            return;
        }
        glGetIntegerv(0x8ca6,&fbo); // GL_DRAW_FRAMEBUFFER_BINDING
        marked=now;
    }
    void capture(double now) {
        if(!fbo) return;
        const auto id=static_cast<GLuint>(fbo);
        fbo=0;
        next=now+.75;
        if(now<marked || now-marked>.25 || context!=wglGetCurrentContext() || !exists(id)) return;
        constexpr GLenum read=0x8ca8;
        GLint old=0,pack=0;
        glGetIntegerv(0x8caa,&old); // GL_READ_FRAMEBUFFER_BINDING
        glGetIntegerv(0x88ed,&pack); // GL_PIXEL_PACK_BUFFER_BINDING
        if(pack) return;
        auto input=std::make_unique<Sample>();
        input->nearby=nearby; input->time=now; input->generation=generation;
        bind(read,id);
        GLint bound=0;
        glGetIntegerv(0x8caa,&bound);
        bool ok=GLuint(bound)==id && check(read)==0x8cd5;
        if(ok) {
            GLint align=4,rowLen=0,skipRows=0,skipPixels=0;
            glGetIntegerv(GL_PACK_ALIGNMENT,&align);
            glGetIntegerv(GL_PACK_ROW_LENGTH,&rowLen);
            glGetIntegerv(GL_PACK_SKIP_ROWS,&skipRows);
            glGetIntegerv(GL_PACK_SKIP_PIXELS,&skipPixels);
            if(align!=1) glPixelStorei(GL_PACK_ALIGNMENT,1);
            if(rowLen!=0) glPixelStorei(GL_PACK_ROW_LENGTH,0);
            if(skipRows!=0) glPixelStorei(GL_PACK_SKIP_ROWS,0);
            if(skipPixels!=0) glPixelStorei(GL_PACK_SKIP_PIXELS,0);
            glReadPixels(viewport[0]+layout.x,viewport[1]+layout.height-layout.top-NdStrip::h,
                NdStrip::w,NdStrip::h,GL_RGBA,GL_UNSIGNED_BYTE,input->strip.rgba.data());
            if(align!=1) glPixelStorei(GL_PACK_ALIGNMENT,align);
            if(rowLen!=0) glPixelStorei(GL_PACK_ROW_LENGTH,rowLen);
            if(skipRows!=0) glPixelStorei(GL_PACK_SKIP_ROWS,skipRows);
            if(skipPixels!=0) glPixelStorei(GL_PACK_SKIP_PIXELS,skipPixels);
        }
        bind(read,old);
        if(!ok) return;
        { std::lock_guard guard(mutex); queued=std::move(input); }
        wake.notify_one();
    }
    static int callback(XPLMDrawingPhase phase,int,void* ref) noexcept {
        auto& self=*static_cast<Hook*>(ref)->owner;
        try {
            if(self.nearby.empty()) return 1;
            double now=XPLMGetElapsedTime();
            if(now<self.next) return 1;
            if(phase==xplm_Phase_Gauges) self.mark(now);
            else self.capture(now);
        } catch(...) { self.fbo=0; }
        return 1;
    }
    void run(std::filesystem::path root) {
        NdResolver resolver{root};
        unsigned previous=0;
        for(;;) {
            std::unique_ptr<Sample> input;
            {
                std::unique_lock guard(mutex);
                wake.wait(guard,[&]{return stopping || queued;});
                if(stopping) return;
                input=std::move(queued);
            }
            try {
                if(previous!=input->generation) { resolver=NdResolver{root}; previous=input->generation; }
                auto result=resolver.update(input->nearby,input->time,readNd(input->strip));
                std::lock_guard guard(mutex);
                if(input->generation==generation) latest=std::move(result);
            } catch(...) {
                std::lock_guard guard(mutex);
                if(input->generation==generation) latest={{},input->time,true};
            }
        }
    }
    void reset() {
        std::lock_guard guard(mutex);
        nearby.clear(); refreshAt=0;
        ++generation; queued.reset(); latest={}; logged.clear();
        fbo=0; next=0;
    }
    std::string searchDestination;
    NdResult fallback(Frame& f,const Runways& db) {
        if(!registered) return {};
        if(!f.fmsApproach || f.goAround || f.s.on_ground) {
            if(!nearby.empty()) reset();
            return {};
        }
        // A confirmed destination narrows the search. The ND still supplies
        // the procedure family and suffix, even after MCDU confirmation.
        const auto destination=f.airport+f.runway;
        if(destination!=searchDestination || f.time>=refreshAt) {
            searchDestination=destination;
            std::vector<std::string> keys;
            if(!destination.empty()) {
                if(f.airport.size()==4 && f.runway.size()>=2) keys.push_back(destination);
            } else if(flsIndicated(f) && db.index.contains(f.flsId)) {
                keys.push_back(f.flsId);
            } else for(const auto& r:db.rows)
                if(Runways::inRange(f.s,r)) keys.push_back(r.icao+r.name);
            if(keys!=nearby) {
                reset();
                nearby=std::move(keys);
            }
            refreshAt=f.time+.75;
        }
        NdResult result;
        { std::lock_guard guard(mutex); result=latest; }
        result.supplyDestination(f);
        if(result.time<0) return result;
        const auto& p=result.profile;
        std::string status=f.time-result.time>3?"expired":!p.id.empty()?p.id:
            result.observed?"unconfirmed":"no title";
        status=(result.destination.empty()?"pending":result.destination)+" "+status;
        if(status==logged) return result;
        logged=status;
        char line[200];
        std::snprintf(line,sizeof line,"[ToLissHUD] ND fallback %s fix=%s VPA=%.2f touchdown_m=%.1f\n",
            status.c_str(),p.fix.c_str(),p.fpa,p.touchdown);
        XPLMDebugString(line);
        return result;
    }
    bool start(const std::filesystem::path& root,const Layout& panel) {
        reset();
        layout=panel;
        context=nullptr; stopping=false; diagnosed=false;
        renderType=XPLMFindDataRef("sim/graphics/view/panel_render_type");
        if(!renderType || !XPLMRegisterDrawCallback(callback,xplm_Phase_Gauges,0,&gauges)) return false;
        if(!XPLMRegisterDrawCallback(callback,xplm_Phase_Window,1,&window)) {
            XPLMUnregisterDrawCallback(callback,xplm_Phase_Gauges,0,&gauges);
            return false;
        }
        registered=true;
        try { worker=std::thread(&NdCapture::run,this,root); }
        catch(...) { stop(); return false; }
        return true;
    }
    void stop() {
        if(!registered) return;
        XPLMUnregisterDrawCallback(callback,xplm_Phase_Gauges,0,&gauges);
        XPLMUnregisterDrawCallback(callback,xplm_Phase_Window,1,&window);
        registered=false;
        { std::lock_guard guard(mutex); stopping=true; queued.reset(); }
        wake.notify_one();
        if(worker.joinable()) worker.join();
    }
};
}
