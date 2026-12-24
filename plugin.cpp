// SPDX-License-Identifier: GPL-3.0-only
#include "hud.hpp"
#include <windows.h>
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
#include <cstring>
#include <filesystem>
#include <fstream>
#include "avionics.hpp"
#include "nd_capture.hpp"
#include "controls.hpp"

#include <cstdio>

namespace {
using namespace port;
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
XPLMDataRef outside,vr,ground,projection,servos,ap1,ap2;
double retry=0;
bool engaged(XPLMDataRef ref) {
    if (!ref) return false;
    return (XPLMGetDataRefTypes(ref)&xplmType_Int) ? XPLMGetDatai(ref)!=0 : XPLMGetDataf(ref)>.5f;
}
NdResult lastFas;
std::string lastFasId;
bool sample(Frame& f,Collimator& view,int w,int h) {
    if (XPLMGetDatai(viewType)!=1026 || w<100 || h<100 || XPLMGetDatai(outside) || XPLMGetDatai(vr)) return false;
    auto& s=f.s;
    for (auto& i:inputs) {
        double v=XPLMGetDataf(i.ref)*i.factor;
        if (!std::isfinite(v) && i.field!=&SimState::wind_dir && i.field!=&SimState::wind_kt) return false;
        s.*i.field=v;
    }
    s.cam_yaw=wrap180(s.cam_yaw);
    s.cam_pitch=wrap180(s.cam_pitch);
    if (std::abs(s.cam_yaw)>40 || std::abs(s.cam_pitch)>35) return false;
    s.cam_ok=s.cam_cockpit=true;
    s.on_ground=XPLMGetDatai(ground);
    f.time=XPLMGetElapsedTime();
    if (!calibra && f.time>=retry && (!ap1 || !ap2)) {
        ap1=XPLMFindDataRef("AirbusFBW/AP1Engage");
        ap2=XPLMFindDataRef("AirbusFBW/AP2Engage");
        retry=f.time+5;
    }
    f.ap=engaged(ap1)||engaged(ap2)||((!ap1||!ap2)&&engaged(servos));
    float m[16]{},aircraft[16]{};
    if (XPLMGetDatavf(projection,m,0,16)!=16 ||
        XPLMGetDatavf(aircraftMatrix,aircraft,0,16)!=16 || !view.update(aircraft,m,calibra,lr330,paneVersion)) return false;
    f.brightness=controls.brightness;
    f.xwind=controls.xwind>.5f;
    f.declutter=controls.declutter;
    avionics.sample(f);
    static PhaseLogic phases;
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

// Only the simulator thread touches XPLM and GL. Keep at most one pending sample.
using Clock=std::chrono::steady_clock;
double seconds() {
    return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}
struct Image {
    double submitted=0,renderMs=0,queueMs=0;
    unsigned sources=0;
    NdResult fas;
    Frame frame;
    std::vector<uint8_t> pixels;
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
        if (!hud.render(output.frame,output.pixels)) { failed=true; return; }
        output.renderMs=(seconds()-start)*1000;
        output.sources=hud.sources;
        std::lock_guard guard(lock);
        std::swap(output,result);
        ready=true;
    }
} catch (...) { failed=true; }

XPLMMenuID menu;
XPLMCommandRef toggle;
int parentItem,menuItem;
XPLMWindowID overlay=nullptr;
double nextLog=0;
bool visible=true,reported=false,firstFrame=true;
RenderCadence cadence;
double validSince=0;
struct FrameStats {
    double start=0,lastDraw=0,maxDrawGap=0,maxAge=0,maxQueue=0,maxRender=0,maxUpload=0;
    int draws=0,submitted=0,replaced=0,presented=0,stale=0,changes=0;
    unsigned sources=0,peakSources=0;
    void record(double now,bool fresh,double uploadMs,bool expired) {
        if(!draws) {
            start=now;
            sources=front.sources;
        } else maxDrawGap=std::max(maxDrawGap,(now-lastDraw)*1000);
        lastDraw=now;
        ++draws;
        stale+=expired;
        const double age=(now-front.submitted)*1000;
        if(age>maxAge) { maxAge=age; peakSources=front.sources; }
        if(fresh) {
            presented+=!expired;
            changes+=sources!=front.sources;
            sources=front.sources;
            maxQueue=std::max(maxQueue,front.queueMs);
            maxRender=std::max(maxRender,front.renderMs);
            maxUpload=std::max(maxUpload,uploadMs);
        }
        // Aggregate on the simulator thread. Avoid per-frame logging and I/O.
        if(now-start<10) return;
        char line[384];
        std::snprintf(line,sizeof line,
            "[ToLissHUD] Timing %.2fs draws=%d submitted=%d replaced=%d presented=%d stale=%d "
            "max_ms drawGap=%.2f queue=%.2f render=%.2f upload=%.2f age=%.2f PFDmaskAtMaxAge=%u changes=%d\n",
            now-start,draws,submitted,replaced,presented,stale,maxDrawGap,maxQueue,maxRender,maxUpload,maxAge,peakSources,changes);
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
// XPLM owns texture binding state. Only upload when the worker publishes a frame.
int texture=0,textureWidth=0;
bool dirty=false;
using GenerateMipmap=void (APIENTRY *)(GLenum);
GenerateMipmap mipmap=nullptr;
void bindImage() {
    if (!texture) {
        XPLMGenerateTextureNumbers(&texture,1);
        for (auto name:{"glGenerateMipmap","glGenerateMipmapEXT"}) {
            auto proc=wglGetProcAddress(name);
            // Some Windows drivers use sentinel addresses for missing functions.
            auto addr=reinterpret_cast<uintptr_t>(proc);
            if (addr>3 && addr!=UINTPTR_MAX) {
                mipmap=reinterpret_cast<GenerateMipmap>(proc);
                break;
            }
        }
    }
    XPLMBindTexture2d(texture,0);
    if (!dirty) return;
    constexpr GLenum bgra=0x80E1, clampToBorder=0x812D;
    glPushClientAttrib(GL_CLIENT_PIXEL_STORE_BIT);
    glPixelStorei(GL_UNPACK_ALIGNMENT,4);
    glPixelStorei(GL_UNPACK_ROW_LENGTH,0);
    glPixelStorei(GL_UNPACK_SKIP_PIXELS,0);
    glPixelStorei(GL_UNPACK_SKIP_ROWS,0);
    const auto& f=front.frame;
    if (textureWidth!=f.width) {
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,clampToBorder);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,clampToBorder);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,mipmap?GL_LINEAR_MIPMAP_LINEAR:GL_LINEAR);
        glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA8,f.width,f.height,0,bgra,GL_UNSIGNED_BYTE,front.pixels.data());
        textureWidth=f.width;
    } else {
        glTexSubImage2D(GL_TEXTURE_2D,0,0,0,f.width,f.height,bgra,GL_UNSIGNED_BYTE,front.pixels.data());
    }
    if (mipmap) mipmap(GL_TEXTURE_2D);
    glPopClientAttrib();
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
    Frame f;
    Collimator view;
    const double tick=seconds();
    if (!sample(f,view,w,h)) { stats={}; validSince=XPLMGetElapsedTime(); return; }
    {
        std::lock_guard guard(lock);
        if (cadence.due(tick)) {
            ++stats.submitted;
            stats.replaced+=pending;
            submittedAt=tick;
            // Redraw glyphs and curves at double density for close-up views.
            double density=.5*w*std::hypot(view.matrix[0][0],view.matrix[0][1],view.matrix[0][2])/Collimator::focal;
            request=f;
            const double threshold=front.frame.width>Collimator::width ? .85 : 1.0;
            view.prepare(request,density>threshold ? 2 : 1);
            pending=true;
            wake.notify_one();
        }
        if (ready) {
            std::swap(front,result); ready=false; dirty=true;
            lastFas=front.fas; lastFasId=front.frame.fasId;
        }
    }
    const auto& old=front.frame;
    if (front.pixels.empty() || old.time<validSince) return;
    if (tick-front.submitted>.25) {
        stats.record(tick,dirty,0,true);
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
    const double uploadStart=seconds();
    bindImage();
    stats.record(tick,fresh,(seconds()-uploadStart)*1000,false);
    glPushAttrib(GL_COLOR_BUFFER_BIT|GL_CURRENT_BIT|GL_POLYGON_BIT);
    glDisable(GL_CULL_FACE);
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
    glPopAttrib();
    if (now>=nextLog || firstFrame) {
        int lit=0;
        for (size_t i=1;i<front.pixels.size();i+=4) lit+=front.pixels[i]>30;
        char line[256];
        std::snprintf(line,sizeof line,"[ToLissHUD] Flight overlay %dx%d, lit=%d texture=%dx%d mipmap=%d zoomX=%.4f brightness=%.2f age=%.3f yaw=%.2f pitch=%.2f\n",
                      w,h,lit,old.width,old.height,int(mipmap!=nullptr),std::hypot(view.matrix[0][0],view.matrix[0][1],view.matrix[0][2]),old.brightness,now-old.time,f.s.cam_yaw,f.s.cam_pitch);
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
    toggle=XPLMCreateCommand("ToLissHUD/toggle","Toggle ToLiss HUD");
    parentItem=XPLMAppendMenuItem(XPLMFindPluginsMenu(),"ToLiss HUD",nullptr,0);
    menu=XPLMCreateMenu("ToLiss HUD",XPLMFindPluginsMenu(),parentItem,nullptr,nullptr);
    menuItem=XPLMAppendMenuItemWithCommand(menu,"Show HUD",toggle);
    controls.start(menu);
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
    stopping=pending=ready=reported=false;
    firstFrame=true;
    failed=false;
    front={}; result={};
    cadence={}; stats={}; retry=0; ap1=ap2=nullptr;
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
    XPLMDestroyWindow(overlay); overlay=nullptr;
    XPLMUnregisterCommandHandler(toggle,onToggle,1,nullptr);
    { std::lock_guard guard(lock); stopping=true; }
    wake.notify_one();
    if (worker.joinable()) worker.join();
    if (texture) {
        GLuint id=texture;
        glDeleteTextures(1,&id);
        texture=textureWidth=0;
    }
    dirty=false;
}
PLUGIN_API void XPluginStop() {
    controls.stop();
    XPLMDestroyMenu(menu);
    XPLMRemoveMenuItem(XPLMFindPluginsMenu(),parentItem);
}
PLUGIN_API void XPluginReceiveMessage(XPLMPluginID sender,int msg,void* arg) {
    if (sender==XPLM_PLUGIN_XPLANE && ((msg==XPLM_MSG_PLANE_LOADED && !arg) || msg==XPLM_MSG_AIRPORT_LOADED)) {
        lastFas={}; lastFasId.clear();
        avionics.dest={};
        avionics.primary=GpsPrimary::Unknown;
        nd.reset();
        stations={};
    }
}

