// SPDX-License-Identifier: GPL-3.0-only
#include "hud.hpp"
#include <windows.h>
#include <shellapi.h>
#include <GL/gl.h>
#include <XPLMPlugin.h>
#include <XPLMPlanes.h>
#include "aircraft_profile.hpp"
#include <XPLMProcessing.h>
#include <XPLMDataAccess.h>
#include <XPLMDisplay.h>
#include <XPLMGraphics.h>
#include <XPLMNavigation.h>
#include <XPLMUtilities.h>
#include <XPLMMenus.h>
#include <condition_variable>
#include <thread>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include "avionics.hpp"
#include "nd_capture.hpp"
#include "controls.hpp"
#include "about_panel.hpp"

#include <cstdio>

namespace {
using namespace port;
using DirtyBox = render::D2DRenderer::DirtyBox;

Controls controls;
Avionics avionics;
NdCapture nd;
bool lr330=false;
bool calibra=false;
A330Pane paneVersion=A330Pane::Original;
A330Pane installedPane(const std::filesystem::path& objects) {
    for (const auto name : {"CalibraHUDGlass.obj","ToLissHUDGlass.obj"}) {
        std::ifstream file(objects/name);
        if (!file) continue;
        std::string line;
        while (std::getline(file,line) && !line.starts_with("POINT_COUNTS")) {
            if (line=="# A330 pane v3") return A330Pane::V3;
            if (line=="# A330 pane v2") return A330Pane::V2;
        }
        return A330Pane::Original;
    }
    return A330Pane::Original;
}
Runways runways;
std::filesystem::path simRoot, pluginDir;
struct StationCache {
    std::wstring id;
    int frequency=0;
    std::optional<Localizer> station;
    double retryAt=0;
    std::optional<Localizer> find(const Frame& f,const Runway& r) {
        if(!f.ls || !std::isfinite(f.p.freq) || f.p.ident.empty()) return {};
        int freq=int(std::lround(f.p.freq*100));
        if(id==f.p.ident && frequency==freq && f.time<retryAt) return station;
        id=f.p.ident; frequency=freq; station.reset();
        std::string ident;
        ident.reserve(id.size());
        for(wchar_t ch:id) ident.push_back(static_cast<char>(ch)); // Pfd keeps ASCII A-Z and 0-9.
        float lat=float(r.lat),lon=float(r.lon);
        auto ref=XPLMFindNavAid(nullptr,ident.c_str(),&lat,&lon,&freq,xplm_Nav_ILS|xplm_Nav_Localizer);
        if(ref!=XPLM_NAV_NOT_FOUND) {
            char actual[64]{};
            int tuned=0;
            XPLMGetNavAidInfo(ref,nullptr,&lat,&lon,nullptr,&tuned,nullptr,actual,nullptr,nullptr);
            if(ident==actual && tuned==frequency) station=Localizer{lat,lon};
        }
        retryAt=f.time+(station?60:2);
        return station;
    }
} stations;

XPLMDataRef aircraftMatrix,viewType;
struct Input { const char* name; double SimState::*field; double factor=1; XPLMDataRef ref=nullptr; };
constexpr double knots=3600./1852, feet=1./0.3048;
Input inputs[]={
    {"sim/flightmodel/position/true_psi",&SimState::hdg_true},
    {"sim/flightmodel/position/mag_psi",&SimState::hdg_mag},
    {"sim/flightmodel/position/theta",&SimState::pitch_deg,-1},
    {"sim/flightmodel/position/phi",&SimState::bank_deg,-1},
    {"sim/flightmodel/position/hpath",&SimState::trk_true},
    {"sim/flightmodel/position/groundspeed",&SimState::gs_kt,knots},
    {"sim/flightmodel/position/local_vy",&SimState::vy_fps,feet},
    {"sim/flightmodel/position/y_agl",&SimState::agl_ft,feet},
    {"sim/flightmodel/position/beta",&SimState::beta_deg},
    {"sim/cockpit2/gauges/indicators/airspeed_kts_pilot",&SimState::ias_kt},
    {"sim/cockpit2/gauges/indicators/mach_pilot",&SimState::mach},
    {"sim/cockpit2/gauges/indicators/altitude_ft_pilot",&SimState::ind_alt_ft},
    {"sim/cockpit2/gauges/indicators/vvi_fpm_pilot",&SimState::vs_fpm},
    {"sim/cockpit2/gauges/indicators/radio_altimeter_height_ft_pilot",&SimState::radio_alt_ft},
    {"sim/cockpit2/gauges/actuators/barometer_setting_in_hg_pilot",&SimState::baro_mb,33.8638867},
    {"sim/weather/aircraft/wind_now_direction_degt",&SimState::wind_dir},
    {"sim/weather/aircraft/wind_now_speed_msc",&SimState::wind_kt,knots},
    {"sim/graphics/view/pilots_head_psi",&SimState::cam_yaw},
    {"sim/graphics/view/pilots_head_the",&SimState::cam_pitch},
    {"sim/graphics/view/pilots_head_phi",&SimState::cam_roll}
};
constexpr size_t kIdxCamYaw = 17, kIdxCamPitch = 18, kIdxCamRoll = 19;

XPLMDataRef outside,vr,ground,projection,servos,ap1,ap2;
int servosType=0,ap1Type=0,ap2Type=0;
double retry=0;
bool engaged(XPLMDataRef ref,int type) {
    if (!ref) return false;
    return (type&xplmType_Int) ? XPLMGetDatai(ref)!=0 : XPLMGetDataf(ref)>.5f;
}
NdResult lastFas;
std::string lastFasId;
PhaseLogic phases;

// Lightweight per-frame camera & combiner rim projection (< 3 us).
bool sampleView(Collimator& view,int w,int h,double& camYaw,double& camPitch) {
    if (XPLMGetDatai(viewType)!=1026 || w<100 || h<100 || XPLMGetDatai(outside) || XPLMGetDatai(vr)) return false;
    const double rawYaw=XPLMGetDataf(inputs[kIdxCamYaw].ref);
    const double rawPitch=XPLMGetDataf(inputs[kIdxCamPitch].ref);
    if (!std::isfinite(rawYaw) || !std::isfinite(rawPitch)) return false;
    camYaw=wrap180(rawYaw);
    camPitch=wrap180(rawPitch);
    if (std::abs(camYaw)>40 || std::abs(camPitch)>35) return false;
    float m[16]{},aircraft[16]{};
    if (XPLMGetDatavf(projection,m,0,16)!=16 ||
        XPLMGetDatavf(aircraftMatrix,aircraft,0,16)!=16 ||
        !view.update(aircraft,m,calibra,lr330,paneVersion)) return false;
    return true;
}

// Full 60 Hz flight & avionics state sample, invoked only when submitting to the worker.
bool sampleState(Frame& f,double now,double camYaw,double camPitch) {
    auto& s=f.s;
    for (size_t idx=0; idx<kIdxCamYaw; ++idx) {
        const auto& i=inputs[idx];
        double v=XPLMGetDataf(i.ref)*i.factor;
        if (!std::isfinite(v) && i.field!=&SimState::wind_dir && i.field!=&SimState::wind_kt) return false;
        s.*i.field=v;
    }
    const double rawRoll=XPLMGetDataf(inputs[kIdxCamRoll].ref);
    if (!std::isfinite(rawRoll)) return false;
    s.cam_yaw=camYaw;
    s.cam_pitch=camPitch;
    s.cam_roll=rawRoll;
    s.cam_ok=s.cam_cockpit=true;
    s.on_ground=XPLMGetDatai(ground);
    f.time=now;
    if (!calibra && f.time>=retry && (!ap1 || !ap2)) {
        ap1=XPLMFindDataRef("AirbusFBW/AP1Engage");
        ap2=XPLMFindDataRef("AirbusFBW/AP2Engage");
        ap1Type=ap1?XPLMGetDataRefTypes(ap1):0;
        ap2Type=ap2?XPLMGetDataRefTypes(ap2):0;
        retry=f.time+5;
    }
    f.ap=engaged(ap1,ap1Type)||engaged(ap2,ap2Type)||((!ap1||!ap2)&&engaged(servos,servosType));
    f.brightness=controls.brightness;
    f.xwind=controls.xwind>.5f;
    f.declutter=controls.declutter;
    avionics.sample(f);
    phases.apply(f,controls.declutter);
    auto fallback=nd.fallback(f,runways);
    if(calibra && !f.fasId.empty() && f.fasId==lastFasId &&
       (lr330 || (!fallback.usable(f) && lastFas.usable(f)))) {
        fallback=lastFas;
        fallback.supplyDestination(f);
    }
    if(auto r=runways.select(f)) {
        f.geometry=projectApproach(s,*r,stations.find(f,*r),[](double lat,double lon,double alt){
            Vec3 v;
            XPLMWorldToLocal(lat,lon,alt,&v.x,&v.y,&v.z);
            return v;
        });
    }
    fallback.apply(f);
    preferCaptainNpa(f);
    if(f.procedure.empty()) selectCaptainVertical(f);
    return true;
}

inline DirtyBox unionBox(const DirtyBox& a,const DirtyBox& b) noexcept {
    if (a.empty()) return b;
    if (b.empty()) return a;
    DirtyBox u;
    u.x0=std::min(a.x0,b.x0);
    u.y0=std::min(a.y0,b.y0);
    u.x1=std::max(a.x1,b.x1);
    u.y1=std::max(a.y1,b.y1);
    return u;
}

// Fast 64-bit SWAR 2x2 box-filter mipmap generator on the background worker thread.
// Eliminates synchronous glGenerateMipmap() render-pass splits inside X-Plane's Zink bridge.
void downsampleMip2x(const std::vector<uint8_t>& src,int sw,int sh,const DirtyBox& srcDirty,
                     std::vector<uint8_t>& dst,int dw,int dh,DirtyBox& dstDirty) {
    const size_t dstBytes=static_cast<size_t>(dw)*dh*4;
    DirtyBox prev=dstDirty;
    if (dst.size()!=dstBytes) {
        dst.assign(dstBytes,0);
        prev={};
    } else if (prev.x0<0 || prev.y0<0 || prev.x1>dw || prev.y1>dh) {
        std::memset(dst.data(),0,dstBytes);
        prev={};
    }
    DirtyBox cur{};
    if (!srcDirty.empty()) {
        cur.x0=std::max(0,srcDirty.x0>>1);
        cur.y0=std::max(0,srcDirty.y0>>1);
        cur.x1=std::min(dw,(srcDirty.x1+1)>>1);
        cur.y1=std::min(dh,(srcDirty.y1+1)>>1);
    }
    // Clear any region from the previous frame in this recycled buffer that is outside cur.
    if (!prev.empty()) {
        for (int y=prev.y0; y<prev.y1; ++y) {
            auto* row=reinterpret_cast<uint32_t*>(dst.data()+static_cast<size_t>(y)*dw*4);
            if (cur.empty() || y<cur.y0 || y>=cur.y1) {
                std::memset(row+prev.x0,0,static_cast<size_t>(prev.x1-prev.x0)*4);
            } else {
                if (prev.x0<cur.x0) {
                    const int end=std::min(prev.x1,cur.x0);
                    std::memset(row+prev.x0,0,static_cast<size_t>(end-prev.x0)*4);
                }
                if (prev.x1>cur.x1) {
                    const int start=std::max(prev.x0,cur.x1);
                    std::memset(row+start,0,static_cast<size_t>(prev.x1-start)*4);
                }
            }
        }
    }
    if (!cur.empty()) {
        auto expand=[](uint32_t v) noexcept -> uint64_t {
            return (static_cast<uint64_t>(v)|(static_cast<uint64_t>(v)<<24))&0x00FF00FF00FF00FFULL;
        };
        for (int y=cur.y0; y<cur.y1; ++y) {
            const int sy0=y*2, sy1=std::min(sh-1,sy0+1);
            const auto* r0=reinterpret_cast<const uint32_t*>(src.data()+static_cast<size_t>(sy0)*sw*4);
            const auto* r1=reinterpret_cast<const uint32_t*>(src.data()+static_cast<size_t>(sy1)*sw*4);
            auto* out=reinterpret_cast<uint32_t*>(dst.data()+static_cast<size_t>(y)*dw*4);
            for (int x=cur.x0; x<cur.x1; ++x) {
                const int sx0=x*2, sx1=std::min(sw-1,sx0+1);
                const uint32_t a=r0[sx0], b=r0[sx1], c=r1[sx0], d=r1[sx1];
                if ((a|b|c|d)==0) {
                    out[x]=0;
                } else {
                    const uint64_t sum=((expand(a)+expand(b)+expand(c)+expand(d)+0x0002000200020002ULL)>>2)
                                       &0x00FF00FF00FF00FFULL;
                    out[x]=static_cast<uint32_t>(sum)|static_cast<uint32_t>(sum>>24);
                }
            }
        }
    }
    dstDirty=cur;
}

// Only the simulator thread touches XPLM and GL. Keep at most one pending sample.
using Clock=std::chrono::steady_clock;
double seconds() {
    return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}
struct Image {
    double submitted=0,renderMs=0,queueMs=0;
    unsigned sources=0;
    bool unchanged=false;
    NdResult fas;
    Frame frame;
    DirtyBox dirty,mip1Dirty,mip2Dirty;
    std::vector<uint8_t> pixels,mip1,mip2;
};
std::mutex lock;
std::condition_variable wake;
bool stopping=false, pending=false, ready=false;
Frame request;
double submittedAt=0;
Image result, front;
std::thread worker;
std::atomic_bool failed=false;
void renderLoop() try {
    Hud hud;
    NpaCache profiles{simRoot};
    FasReader fas{simRoot};
    if (!hud.renderer.init_offscreen()) { failed=true; return; }
    Image output;
    for (;;) {
        {
            std::unique_lock guard(lock);
            wake.wait(guard,[]{return stopping || pending;});
            if (stopping) return;
            output.frame=request;
            output.submitted=submittedAt;
            pending=false;
        }
        const double start=seconds();
        output.queueMs=(start-output.submitted)*1000;
        output.fas=fas.update(output.frame,runways);
        profiles.apply(output.frame);
        output.unchanged=false;
        if (!hud.render(output.frame,output.pixels,&output.dirty,&output.unchanged)) {
            failed=true;
            return;
        }
        if (!output.unchanged) {
            const int w0=output.frame.width, h0=output.frame.height;
            downsampleMip2x(output.pixels,w0,h0,output.dirty,
                            output.mip1,w0>>1,h0>>1,output.mip1Dirty);
            downsampleMip2x(output.mip1,w0>>1,h0>>1,output.mip1Dirty,
                            output.mip2,w0>>2,h0>>2,output.mip2Dirty);
        }
        output.renderMs=(seconds()-start)*1000;
        output.sources=hud.sources;
        std::lock_guard guard(lock);
        if (output.unchanged && ready && !result.unchanged) {
            // Preserve an unconsumed pixel update in result while refreshing timestamps.
            result.submitted=output.submitted;
            result.queueMs=output.queueMs;
            result.renderMs=output.renderMs;
            result.sources=output.sources;
            result.fas=output.fas;
            result.frame.time=output.frame.time;
            result.frame.fasId=output.frame.fasId;
        } else if (output.unchanged) {
            result.unchanged=true;
            result.submitted=output.submitted;
            result.queueMs=output.queueMs;
            result.renderMs=output.renderMs;
            result.sources=output.sources;
            result.fas=output.fas;
            result.frame.time=output.frame.time;
            result.frame.fasId=output.frame.fasId;
            ready=true;
        } else {
            std::swap(output,result);
            ready=true;
        }
    }
} catch (...) { failed=true; }

XPLMMenuID menu;
XPLMCommandRef toggle;
int parentItem,menuItem,aboutItem;
bool chinese=false;
XPLMWindowID aboutWindow=nullptr;
GLuint aboutTexture=0;
bool isChineseLanguage() {
    return XPLMGetLanguage()==xplm_Language_Chinese;
}
void aboutRelease() {
    if (aboutTexture) {
        glDeleteTextures(1,&aboutTexture);
        aboutTexture=0;
    }
}
void aboutDraw(XPLMWindowID w,void*) {
    int l,t,r,b;
    XPLMGetWindowGeometry(w,&l,&t,&r,&b);
    if (!aboutTexture) {
        try {
            const auto pixels=raster_about_panel(chinese,"0.3");
            constexpr GLenum pboBinding=0x88EF,pboTarget=0x88EC,bgra=0x80E1,clampToEdge=0x812F;
            GLint unpack=0;
            glGetIntegerv(pboBinding,&unpack);
            using BindBuffer=void(APIENTRY*)(GLenum,GLuint);
            BindBuffer bindBuffer=nullptr;
            if (unpack) {
                auto proc=wglGetProcAddress("glBindBuffer");
                auto addr=reinterpret_cast<uintptr_t>(proc);
                if (addr>3 && addr!=UINTPTR_MAX) bindBuffer=reinterpret_cast<BindBuffer>(proc);
                if (!bindBuffer) return;
                bindBuffer(pboTarget,0);
            }
            glPushClientAttrib(GL_CLIENT_PIXEL_STORE_BIT);
            glPixelStorei(GL_UNPACK_ALIGNMENT,1);
            glPixelStorei(GL_UNPACK_ROW_LENGTH,0);
            glPixelStorei(GL_UNPACK_SKIP_ROWS,0);
            glPixelStorei(GL_UNPACK_SKIP_PIXELS,0);
            int id=0;
            XPLMGenerateTextureNumbers(&id,1);
            aboutTexture=static_cast<GLuint>(id);
            XPLMBindTexture2d(id,0);
            glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA8,about_width*about_scale,about_height*about_scale,
                         0,bgra,GL_UNSIGNED_BYTE,pixels.data());
            glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,clampToEdge);
            glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,clampToEdge);
            glPopClientAttrib();
            if (unpack) bindBuffer(pboTarget,static_cast<GLuint>(unpack));
        } catch (const std::exception& e) {
            XPLMDebugString("[ToLissHUD] ");
            XPLMDebugString(e.what());
            XPLMDebugString("\n");
            return;
        }
    }
    XPLMSetGraphicsState(0,1,0,0,1,0,0);
    XPLMBindTexture2d(static_cast<int>(aboutTexture),0);
    GLboolean cull=glIsEnabled(GL_CULL_FACE);
    if (cull) glDisable(GL_CULL_FACE);
    glTexEnvi(GL_TEXTURE_ENV,GL_TEXTURE_ENV_MODE,GL_MODULATE);
    glColor4f(1,1,1,1);
    glBegin(GL_QUADS);
    glTexCoord2f(0,0); glVertex2i(l,t);
    glTexCoord2f(1,0); glVertex2i(r,t);
    glTexCoord2f(1,1); glVertex2i(r,b);
    glTexCoord2f(0,1); glVertex2i(l,b);
    glEnd();
    if (cull) glEnable(GL_CULL_FACE);
}
int aboutClick(XPLMWindowID w,int x,int y,XPLMMouseStatus status,void*) {
    if (status==xplm_MouseDown) {
        int l,t,r,b;
        XPLMGetWindowGeometry(w,&l,&t,&r,&b);
        const int px=x-l,py=t-y;
        if (px>=about_close_x && px<=about_close_x+about_close_w &&
            py>=about_close_y && py<=about_close_y+about_close_h) {
            XPLMSetWindowIsVisible(w,0);
            XPLMTakeKeyboardFocus(nullptr);
        } else if (px>=about_link_x && px<=about_link_x+about_link_w &&
                   py>=about_link_y && py<=about_link_y+about_link_h) {
            ShellExecuteW(nullptr,L"open",about_url,nullptr,nullptr,SW_SHOWNORMAL);
        }
    }
    return 1;
}
void aboutKey(XPLMWindowID w,char key,XPLMKeyFlags flags,char,void*,int losing) {
    if (!losing && (flags&xplm_DownFlag) && key==27) {
        XPLMSetWindowIsVisible(w,0);
        XPLMTakeKeyboardFocus(nullptr);
    }
}
void createAboutWindow() {
    int left,top,right,bottom;
    XPLMGetScreenBoundsGlobal(&left,&top,&right,&bottom);
    XPLMCreateWindow_t info{};
    info.structSize=sizeof info;
    info.left=left+std::max(0,(right-left-about_width)/2);
    info.top=top-std::max(30,(top-bottom-about_height)/2);
    info.right=info.left+about_width;
    info.bottom=info.top-about_height;
    info.visible=0;
    info.layer=xplm_WindowLayerFloatingWindows;
    info.decorateAsFloatingWindow=xplm_WindowDecorationRoundRectangle;
    info.drawWindowFunc=aboutDraw;
    info.handleMouseClickFunc=aboutClick;
    info.handleRightClickFunc=[](XPLMWindowID,int,int,XPLMMouseStatus,void*){return 1;};
    info.handleMouseWheelFunc=[](XPLMWindowID,int,int,int,int,void*){return 1;};
    info.handleCursorFunc=[](XPLMWindowID,int,int,void*)->XPLMCursorStatus{return xplm_CursorDefault;};
    info.handleKeyFunc=aboutKey;
    aboutWindow=XPLMCreateWindowEx(&info);
    if (aboutWindow) {
        XPLMSetWindowTitle(aboutWindow,chinese?"关于 ToLiss HUD":"ToLiss HUD - About");
        XPLMSetWindowResizingLimits(aboutWindow,about_width,about_height,about_width,about_height);
    }
}
void showAbout() {
    if (!aboutWindow) createAboutWindow();
    if (!aboutWindow) return;
    XPLMSetWindowIsVisible(aboutWindow,1);
    XPLMBringWindowToFront(aboutWindow);
    XPLMTakeKeyboardFocus(aboutWindow);
}
void onMenu(void*,void* itemRef) {
    if (itemRef==&aboutItem) showAbout();
}
XPLMWindowID overlay=nullptr;
double nextLog=0;
bool visible=true,reported=false,firstFrame=true;
RenderCadence cadence;
double validSince=0;
struct FrameStats {
    double start=0,lastDraw=0,maxDrawGap=0,maxAge=0,maxQueue=0,maxRender=0,maxUpload=0;
    int draws=0,submitted=0,replaced=0,presented=0,deduped=0,stale=0,changes=0;
    unsigned sources=0,peakSources=0;
    void record(double now,bool fresh,bool skippedUpload,double uploadMs,bool expired) {
        if(!draws) {
            start=now;
            sources=front.sources;
        } else maxDrawGap=std::max(maxDrawGap,(now-lastDraw)*1000);
        lastDraw=now;
        ++draws;
        stale+=expired;
        deduped+=skippedUpload;
        const double age=(now-front.submitted)*1000;
        if(age>maxAge) { maxAge=age; peakSources=front.sources; }
        if(fresh || skippedUpload) {
            presented+=!expired;
            changes+=sources!=front.sources;
            sources=front.sources;
            maxQueue=std::max(maxQueue,front.queueMs);
            maxRender=std::max(maxRender,front.renderMs);
            if(fresh) maxUpload=std::max(maxUpload,uploadMs);
        }
        // Aggregate on the simulator thread. Avoid per-frame logging and I/O.
        if(now-start<10) return;
        char line[416];
        std::snprintf(line,sizeof line,
            "[ToLissHUD] Timing %.2fs draws=%d submitted=%d replaced=%d presented=%d dedup=%d stale=%d "
            "max_ms drawGap=%.2f queue=%.2f render=%.2f upload=%.2f age=%.2f PFDmaskAtMaxAge=%u changes=%d\n",
            now-start,draws,submitted,replaced,presented,deduped,stale,maxDrawGap,maxQueue,maxRender,maxUpload,maxAge,peakSources,changes);
        XPLMDebugString(line);
        *this={};
    }
} stats;
int onToggle(XPLMCommandRef,XPLMCommandPhase phase,void*) {
    if (phase==xplm_CommandBegin) {
        visible=!visible;
        validSince=XPLMGetElapsedTime();
        XPLMCheckMenuItem(menu,menuItem,visible?xplm_Menu_Checked:xplm_Menu_Unchecked);
    }
    return 1;
}

// 3-slot GL texture + PBO ring avoids GPU in-flight stalls under X-Plane 12 Zink
// and uploads only the dirty bounding box across precomputed mip levels 0..2.
constexpr int kTexRing = 3;
int texRing[kTexRing]{};
int texWidths[kTexRing]{};
DirtyBox texDirty[kTexRing]{};
GLuint pboRing[kTexRing]{};
int activeSlot=0;
bool glProbed=false, pboReady=false, dirty=false;

using GenBuffersFn = void(APIENTRY*)(GLsizei,GLuint*);
using DeleteBuffersFn = void(APIENTRY*)(GLsizei,const GLuint*);
using BindBufferFn = void(APIENTRY*)(GLenum,GLuint);
using BufferDataFn = void(APIENTRY*)(GLenum,ptrdiff_t,const void*,GLenum);
using MapBufferRangeFn = void*(APIENTRY*)(GLenum,ptrdiff_t,ptrdiff_t,unsigned int);
using UnmapBufferFn = GLboolean(APIENTRY*)(GLenum);

GenBuffersFn pglGenBuffers=nullptr;
DeleteBuffersFn pglDeleteBuffers=nullptr;
BindBufferFn pglBindBuffer=nullptr;
BufferDataFn pglBufferData=nullptr;
MapBufferRangeFn pglMapBufferRange=nullptr;
UnmapBufferFn pglUnmapBuffer=nullptr;

template<class T> T loadGlProc(const char* name) {
    auto proc=wglGetProcAddress(name);
    auto addr=reinterpret_cast<uintptr_t>(proc);
    return (addr>3 && addr!=UINTPTR_MAX) ? reinterpret_cast<T>(proc) : nullptr;
}

void initGlRing() {
    if (texRing[0]) return;
    XPLMGenerateTextureNumbers(texRing,kTexRing);
    if (!glProbed) {
        glProbed=true;
        pglGenBuffers=loadGlProc<GenBuffersFn>("glGenBuffers");
        pglDeleteBuffers=loadGlProc<DeleteBuffersFn>("glDeleteBuffers");
        pglBindBuffer=loadGlProc<BindBufferFn>("glBindBuffer");
        pglBufferData=loadGlProc<BufferDataFn>("glBufferData");
        pglMapBufferRange=loadGlProc<MapBufferRangeFn>("glMapBufferRange");
        pglUnmapBuffer=loadGlProc<UnmapBufferFn>("glUnmapBuffer");
        pboReady=pglGenBuffers && pglDeleteBuffers && pglBindBuffer &&
                 pglBufferData && pglMapBufferRange && pglUnmapBuffer;
    }
    if (pboReady && !pboRing[0]) pglGenBuffers(kTexRing,pboRing);
}

void releaseGlRing() {
    if (pboReady && pboRing[0]) {
        pglDeleteBuffers(kTexRing,pboRing);
    }
    for (int i=0; i<kTexRing; ++i) {
        pboRing[i]=0;
        if (texRing[i]) {
            GLuint id=static_cast<GLuint>(texRing[i]);
            glDeleteTextures(1,&id);
            texRing[i]=0;
        }
        texWidths[i]=0;
        texDirty[i]={};
    }
    activeSlot=0;
    dirty=false;
}

void copyRectRows(uint8_t* dst,const uint8_t* src,int srcWidth,int x,int y,int uw,int uh) {
    const size_t rowBytes=static_cast<size_t>(uw)*4;
    for (int row=0; row<uh; ++row) {
        std::memcpy(dst+static_cast<size_t>(row)*rowBytes,
                    src+(static_cast<size_t>(y+row)*srcWidth+x)*4,
                    rowBytes);
    }
}

void bindImage() {
    initGlRing();
    if (!dirty) {
        XPLMBindTexture2d(texRing[activeSlot],0);
        return;
    }
    activeSlot=(activeSlot+1)%kTexRing;
    XPLMBindTexture2d(texRing[activeSlot],0);

    constexpr GLenum bgra=0x80E1, clampToBorder=0x812D;
    constexpr GLenum texBaseLevel=0x813C, texMaxLevel=0x813D;
    constexpr GLenum pboTarget=0x88EC, pboBinding=0x88EF, streamDraw=0x88E0;
    constexpr unsigned int mapWriteInvalidate=0x0002u|0x0008u;

    GLint align=4,rowLen=0,skipRows=0,skipPixels=0,prevPbo=0;
    glGetIntegerv(GL_UNPACK_ALIGNMENT,&align);
    glGetIntegerv(GL_UNPACK_ROW_LENGTH,&rowLen);
    glGetIntegerv(GL_UNPACK_SKIP_ROWS,&skipRows);
    glGetIntegerv(GL_UNPACK_SKIP_PIXELS,&skipPixels);
    if (pboReady) glGetIntegerv(pboBinding,&prevPbo);
    if (align!=4) glPixelStorei(GL_UNPACK_ALIGNMENT,4);
    if (rowLen!=0) glPixelStorei(GL_UNPACK_ROW_LENGTH,0);
    if (skipRows!=0) glPixelStorei(GL_UNPACK_SKIP_ROWS,0);
    if (skipPixels!=0) glPixelStorei(GL_UNPACK_SKIP_PIXELS,0);

    const auto& f=front.frame;
    const int w0=f.width, h0=f.height;
    const int w1=w0>>1, h1=h0>>1;
    const int w2=w0>>2, h2=h0>>2;

    if (texWidths[activeSlot]!=w0) {
        if (pboReady && prevPbo) pglBindBuffer(pboTarget,0);
        const float borderZero[4]={0.f,0.f,0.f,0.f};
        glTexParameteri(GL_TEXTURE_2D,texBaseLevel,0);
        glTexParameteri(GL_TEXTURE_2D,texMaxLevel,2);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,clampToBorder);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,clampToBorder);
        glTexParameterfv(GL_TEXTURE_2D,GL_TEXTURE_BORDER_COLOR,borderZero);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR_MIPMAP_LINEAR);
        glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA8,w0,h0,0,bgra,GL_UNSIGNED_BYTE,front.pixels.data());
        glTexImage2D(GL_TEXTURE_2D,1,GL_RGBA8,w1,h1,0,bgra,GL_UNSIGNED_BYTE,front.mip1.data());
        glTexImage2D(GL_TEXTURE_2D,2,GL_RGBA8,w2,h2,0,bgra,GL_UNSIGNED_BYTE,front.mip2.data());
        texWidths[activeSlot]=w0;
        texDirty[activeSlot]=front.dirty;
    } else {
        const DirtyBox up=unionBox(front.dirty,texDirty[activeSlot]);
        texDirty[activeSlot]=front.dirty;
        if (!up.empty()) {
            const int x0=up.x0, y0=up.y0, uw0=up.x1-up.x0, uh0=up.y1-up.y0;
            const int x1=x0>>1, y1=y0>>1, uw1=uw0>>1, uh1=uh0>>1;
            const int x2=x0>>2, y2=y0>>2, uw2=uw0>>2, uh2=uh0>>2;
            const size_t b0=static_cast<size_t>(uw0)*uh0*4;
            const size_t b1=static_cast<size_t>(uw1)*uh1*4;
            const size_t b2=static_cast<size_t>(uw2)*uh2*4;
            const size_t total=b0+b1+b2;
            bool uploadedViaPbo=false;
            if (pboReady && pboRing[activeSlot]) {
                pglBindBuffer(pboTarget,pboRing[activeSlot]);
                pglBufferData(pboTarget,static_cast<ptrdiff_t>(total),nullptr,streamDraw);
                void* mapped=pglMapBufferRange(pboTarget,0,static_cast<ptrdiff_t>(total),mapWriteInvalidate);
                if (mapped) {
                    auto* dst=static_cast<uint8_t*>(mapped);
                    copyRectRows(dst,front.pixels.data(),w0,x0,y0,uw0,uh0);
                    copyRectRows(dst+b0,front.mip1.data(),w1,x1,y1,uw1,uh1);
                    copyRectRows(dst+b0+b1,front.mip2.data(),w2,x2,y2,uw2,uh2);
                    if (pglUnmapBuffer(pboTarget)) {
                        glTexSubImage2D(GL_TEXTURE_2D,0,x0,y0,uw0,uh0,bgra,GL_UNSIGNED_BYTE,reinterpret_cast<const void*>(uintptr_t(0)));
                        glTexSubImage2D(GL_TEXTURE_2D,1,x1,y1,uw1,uh1,bgra,GL_UNSIGNED_BYTE,reinterpret_cast<const void*>(b0));
                        glTexSubImage2D(GL_TEXTURE_2D,2,x2,y2,uw2,uh2,bgra,GL_UNSIGNED_BYTE,reinterpret_cast<const void*>(b0+b1));
                        uploadedViaPbo=true;
                    }
                }
                pglBindBuffer(pboTarget,0);
            }
            if (!uploadedViaPbo) {
                if (pboReady && prevPbo) pglBindBuffer(pboTarget,0);
                glPixelStorei(GL_UNPACK_ROW_LENGTH,w0);
                glTexSubImage2D(GL_TEXTURE_2D,0,x0,y0,uw0,uh0,bgra,GL_UNSIGNED_BYTE,
                                front.pixels.data()+(static_cast<size_t>(y0)*w0+x0)*4);
                glPixelStorei(GL_UNPACK_ROW_LENGTH,w1);
                glTexSubImage2D(GL_TEXTURE_2D,1,x1,y1,uw1,uh1,bgra,GL_UNSIGNED_BYTE,
                                front.mip1.data()+(static_cast<size_t>(y1)*w1+x1)*4);
                glPixelStorei(GL_UNPACK_ROW_LENGTH,w2);
                glTexSubImage2D(GL_TEXTURE_2D,2,x2,y2,uw2,uh2,bgra,GL_UNSIGNED_BYTE,
                                front.mip2.data()+(static_cast<size_t>(y2)*w2+x2)*4);
                glPixelStorei(GL_UNPACK_ROW_LENGTH,0);
            }
        }
    }

    if (pboReady && prevPbo) pglBindBuffer(pboTarget,static_cast<GLuint>(prevPbo));
    if (align!=4) glPixelStorei(GL_UNPACK_ALIGNMENT,align);
    if (rowLen!=0) glPixelStorei(GL_UNPACK_ROW_LENGTH,rowLen);
    if (skipRows!=0) glPixelStorei(GL_UNPACK_SKIP_ROWS,skipRows);
    if (skipPixels!=0) glPixelStorei(GL_UNPACK_SKIP_PIXELS,skipPixels);
    dirty=false;
}

void draw(XPLMWindowID window,void*) {
    if (failed && !reported) {
        XPLMDebugString("[ToLissHUD] Offscreen rendering failed. Disable and re-enable the plugin to retry.\n");
        reported=true;
    }
    const double now=XPLMGetElapsedTime();
    controls.animate(now);
    avionics.poll(now);
    if (!visible || failed || controls.target>0 || controls.stow>.001 || controls.brightness<.01) {
        validSince=now;
        stats={};
        return;
    }
    int l,t,r,b;
    XPLMGetWindowGeometry(window,&l,&t,&r,&b);
    const int w=r-l,h=t-b;
    Collimator view;
    double camYaw=0,camPitch=0;
    const double tick=seconds();
    if (!sampleView(view,w,h,camYaw,camPitch)) {
        stats={};
        validSince=now;
        return;
    }
    bool wantSubmit=false;
    {
        std::lock_guard guard(lock);
        wantSubmit=cadence.peek(tick);
    }
    Frame f;
    if (wantSubmit) {
        if (!sampleState(f,now,camYaw,camPitch)) {
            stats={};
            validSince=now;
            return;
        }
    }
    bool skippedUpload=false;
    {
        std::lock_guard guard(lock);
        if (wantSubmit && cadence.due(tick)) {
            ++stats.submitted;
            stats.replaced+=pending;
            submittedAt=tick;
            // Redraw glyphs and curves at double density for close-up views.
            double density=.5*w*std::hypot(view.matrix[0][0],view.matrix[0][1],view.matrix[0][2])/Collimator::focal;
            request=std::move(f);
            const double threshold=front.frame.width>Collimator::width ? .85 : 1.0;
            view.prepare(request,density>threshold ? 2 : 1);
            pending=true;
            wake.notify_one();
        }
        if (ready) {
            if (result.unchanged && !front.pixels.empty()) {
                front.submitted=result.submitted;
                front.queueMs=result.queueMs;
                front.renderMs=result.renderMs;
                front.sources=result.sources;
                front.fas=result.fas;
                front.frame.time=result.frame.time;
                front.frame.fasId=result.frame.fasId;
                lastFas=front.fas;
                lastFasId=front.frame.fasId;
                ready=false;
                skippedUpload=true;
            } else {
                std::swap(front,result);
                ready=false;
                dirty=true;
                lastFas=front.fas;
                lastFasId=front.frame.fasId;
            }
        }
    }
    const auto& old=front.frame;
    if (front.pixels.empty() || old.time<validSince) return;
    if (tick-front.submitted>.25) {
        stats.record(tick,dirty,false,0,true);
        dirty=false;
        return;
    }
    struct Vertex { Vec2 ndc; double q; };
    std::array<Vertex,16> vertices;
    for (size_t i=0;i<vertices.size();++i) {
        auto& v=vertices[i];
        if (!view.project(view.pane[i].x,view.pane[i].y,v.ndc,&v.q)) return;
    }
    XPLMSetGraphicsState(0,2,0,0,1,0,0);
    const bool fresh=dirty;
    const double uploadStart=fresh ? seconds() : 0.0;
    bindImage();
    const double uploadMs=fresh ? (seconds()-uploadStart)*1000 : 0.0;
    stats.record(tick,fresh,skippedUpload,uploadMs,false);

    GLboolean wasCull=glIsEnabled(GL_CULL_FACE);
    if (wasCull) glDisable(GL_CULL_FACE);
    glBlendFunc(GL_ONE,GL_ONE_MINUS_SRC_ALPHA);
    glColor4f(1,1,1,1);
    // The overlay is orthographic. Interpolate (u/w,v/w,1/w) to recover
    // the exact projective map across the convex pane even during head turns.
    glBegin(GL_TRIANGLE_FAN);
    for (size_t i=0;i<vertices.size();++i) {
        auto [ndc,q]=vertices[i];
        glTexCoord4d(view.pane[i].x*q/Collimator::width,view.pane[i].y*q/Collimator::height,0,q);
        glVertex2d(l+w*.5*(1+ndc.x),b+h*.5*(1+ndc.y));
    }
    glEnd();
    glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    if (wasCull) glEnable(GL_CULL_FACE);

    if (now>=nextLog || firstFrame) {
        char line[256];
        std::snprintf(line,sizeof line,"[ToLissHUD] Flight overlay %dx%d, lit=%d texture=%dx%d pbo=%d zoomX=%.4f brightness=%.2f age=%.3f yaw=%.2f pitch=%.2f\n",
                      w,h,front.dirty.lit,old.width,old.height,int(pboReady),std::hypot(view.matrix[0][0],view.matrix[0][1],view.matrix[0][2]),old.brightness,now-old.time,camYaw,camPitch);
        XPLMDebugString(line);
        nextLog=now+60;
        firstFrame=false;
    }
}
bool createOverlay() {
    XPLMCreateWindow_t info{};
    info.structSize=sizeof info;
    XPLMGetScreenBoundsGlobal(&info.left,&info.top,&info.right,&info.bottom);
    info.layer=xplm_WindowLayerFlightOverlay;
    info.decorateAsFloatingWindow=xplm_WindowDecorationNone;
    info.visible=1;
    info.drawWindowFunc=draw;
    info.handleMouseClickFunc=[](XPLMWindowID,int,int,XPLMMouseStatus,void*){return 0;};
    info.handleRightClickFunc=info.handleMouseClickFunc;
    info.handleMouseWheelFunc=[](XPLMWindowID,int,int,int,int,void*){return 0;};
    info.handleCursorFunc=[](XPLMWindowID,int,int,void*)->XPLMCursorStatus{return xplm_CursorDefault;};
    info.handleKeyFunc=[](XPLMWindowID,char,XPLMKeyFlags,char,void*,int){};
    overlay=XPLMCreateWindowEx(&info);
    if (!overlay) return false;
    XPLMSetWindowGravity(overlay,0,1,1,0);
    return true;
}
}

PLUGIN_API int XPluginStart(char* name,char* sig,char* desc) {
    strcpy_s(name,256,"ToLiss HUD");
    strcpy_s(sig,256,"eyderoe.toliss320hud");
    strcpy_s(desc,256,"Airbus HUD v0.3 for Laminar A330-300, ToLiss A320 and Calibra A330-200 / X-Plane 12 (Birdie port)");
    chinese=isChineseLanguage();
    toggle=XPLMCreateCommand("ToLissHUD/toggle",chinese?"切换 ToLiss HUD":"Toggle ToLiss HUD");
    parentItem=XPLMAppendMenuItem(XPLMFindPluginsMenu(),"ToLiss HUD",nullptr,0);
    menu=XPLMCreateMenu("ToLiss HUD",XPLMFindPluginsMenu(),parentItem,onMenu,nullptr);
    menuItem=XPLMAppendMenuItemWithCommand(menu,chinese?"显示 HUD":"Show HUD",toggle);
    XPLMAppendMenuSeparator(menu);
    aboutItem=XPLMAppendMenuItem(menu,chinese?"关于":"About",&aboutItem,0);
    controls.start();
    char file[2048]{};
    XPLMGetPluginInfo(XPLMGetMyID(),nullptr,file,nullptr,nullptr);
    pluginDir=std::filesystem::u8path(file).parent_path().parent_path();
    {
        char root[2048]{};
        XPLMGetSystemPath(root);
        simRoot=std::filesystem::u8path(root);
    }
    runways.load(pluginDir/"runways.txt");
    return 1;
}
PLUGIN_API int XPluginEnable() {
    for (auto& i:inputs) {
        i.ref=XPLMFindDataRef(i.name);
        if (!i.ref) {
            XPLMDebugString("[ToLissHUD] Missing dataref: ");
            XPLMDebugString(i.name); XPLMDebugString("\n");
            return 0;
        }
    }
    lastFas={}; lastFasId.clear();
    avionics={};
    phases={};
    char acfName[512]{}, acfPath[4096]{};
    XPLMGetNthAircraftModel(0,acfName,acfPath);
    const auto selection=detectProfile(pluginDir,acfName);
    lr330=selection.profile==AircraftProfile::Laminar;
    calibra=selection.profile!=AircraftProfile::ToLiss;
    paneVersion=calibra ? installedPane(pluginDir.parent_path().parent_path()/"objects") : A330Pane::Original;
    if (calibra) XPLMDebugString(paneVersion==A330Pane::V3 ? "[ToLissHUD] A330 pane v3\n" :
        paneVersion==A330Pane::V2 ? "[ToLissHUD] A330 pane v2\n" :
        "[ToLissHUD] Legacy A330 aperture (no revised glass)\n");
    char source[160]{};
    std::snprintf(source,sizeof source,"[ToLissHUD] Profile source: %s\n",selection.source);
    XPLMDebugString(source);
    avionics.calibra=calibra;
    if(lr330) XPLMDebugString("[ToLissHUD] v0.3 Laminar A330-300 profile\n");
    else if(calibra) XPLMDebugString("[ToLissHUD] Calibra A330-200 profile\n");
    else XPLMDebugString("[ToLissHUD] v0.3 ToLiss A320 profile\n");
    stations={};
    aircraftMatrix=XPLMFindDataRef("sim/graphics/view/acf_matrix");
    viewType=XPLMFindDataRef("sim/graphics/view/view_type");
    if (!aircraftMatrix || !viewType) return 0;
    outside=XPLMFindDataRef("sim/graphics/view/view_is_external");
    vr=XPLMFindDataRef("sim/graphics/VR/enabled");
    ground=XPLMFindDataRef("sim/flightmodel/failures/onground_any");
    projection=XPLMFindDataRef("sim/graphics/view/projection_matrix_3d");
    servos=XPLMFindDataRef("sim/cockpit2/autopilot/servos_on");
    if (!outside||!vr||!ground||!projection||!servos) return 0;
    servosType=XPLMGetDataRefTypes(servos);
    stopping=pending=ready=reported=false;
    firstFrame=true;
    failed=false;
    front={}; result={};
    cadence={}; stats={}; retry=0; ap1=ap2=nullptr; ap1Type=ap2Type=0;
    validSince=nextLog=0;
    if (!createOverlay()) return 0;
    try { worker=std::thread(renderLoop); }
    catch (...) { XPLMDestroyWindow(overlay); overlay=nullptr; return 0; }
    if(!lr330 && !nd.start(simRoot,calibra ? NdCapture::calibraPanel : NdCapture::tolissPanel))
        XPLMDebugString("[ToLissHUD] ND reader unavailable, using runway fallback.\n");
    XPLMRegisterCommandHandler(toggle,onToggle,1,nullptr);
    XPLMCheckMenuItem(menu,menuItem,visible?xplm_Menu_Checked:xplm_Menu_Unchecked);
    XPLMDebugString("[ToLissHUD] Enabled\n");
    return 1;
}
PLUGIN_API void XPluginDisable() {
    nd.stop();
    aboutRelease();
    if (aboutWindow) { XPLMDestroyWindow(aboutWindow); aboutWindow=nullptr; }
    XPLMDestroyWindow(overlay); overlay=nullptr;
    XPLMUnregisterCommandHandler(toggle,onToggle,1,nullptr);
    { std::lock_guard guard(lock); stopping=true; }
    wake.notify_one();
    if (worker.joinable()) worker.join();
    releaseGlRing();
}
PLUGIN_API void XPluginStop() {
    aboutRelease();
    if (aboutWindow) { XPLMDestroyWindow(aboutWindow); aboutWindow=nullptr; }
    controls.stop();
    XPLMDestroyMenu(menu);
    XPLMRemoveMenuItem(XPLMFindPluginsMenu(),parentItem);
}
PLUGIN_API void XPluginReceiveMessage(XPLMPluginID sender,int msg,void* arg) {
    if (sender==XPLM_PLUGIN_XPLANE && ((msg==XPLM_MSG_PLANE_LOADED && !arg) || msg==XPLM_MSG_AIRPORT_LOADED)) {
        lastFas={}; lastFasId.clear();
        const bool wasCalibra=avionics.calibra;
        avionics={};
        avionics.calibra=wasCalibra;
        nd.reset();
        stations={};
    }
}
