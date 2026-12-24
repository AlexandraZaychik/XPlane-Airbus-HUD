// SPDX-License-Identifier: GPL-3.0-only
// Replay bottom-up XP samples through real WGL and both production callbacks.
// Only SDK dispatch and the simulator clock are simulated.
#include "hud.hpp"
#include <XPLMDefs.h>
#undef XPLM_API
#define XPLM_API
#include "nd_capture.hpp"
#include <iostream>

namespace {
struct Hook { XPLMDrawCallback_f fn; int before; void* ref; };
std::map<int,Hook> hooks;
float seconds=0;
}
float XPLMGetElapsedTime() { return seconds; }
void XPLMDebugString(const char* line) { std::cout<<line; }
XPLMDataRef XPLMFindDataRef(const char*) {return &seconds;}
int XPLMGetDatai(XPLMDataRef) {return 2;}
int XPLMRegisterDrawCallback(XPLMDrawCallback_f fn,XPLMDrawingPhase p,int before,void* ref) {
    return hooks.emplace(p,Hook{fn,before,ref}).second;
}
int XPLMUnregisterDrawCallback(XPLMDrawCallback_f fn,XPLMDrawingPhase p,int before,void* ref) {
    const auto h=hooks.at(p);
    return h.fn==fn && h.before==before && h.ref==ref && hooks.erase(p);
}
int main(int argc,char** argv) {
    using namespace port;
    if(argc<3 || argc>5 || (argc==5 && std::string_view(argv[4])!="calibra")) return 2;
    const bool calibra=argc==5;
    const auto layout=calibra ? NdCapture::calibraPanel : NdCapture::tolissPanel;
    auto window=CreateWindowW(L"STATIC",L"ND replay",WS_POPUP,0,0,32,32,nullptr,nullptr,nullptr,nullptr);
    auto dc=GetDC(window);
    PIXELFORMATDESCRIPTOR fmt{};
    fmt.nSize=sizeof(fmt); fmt.nVersion=1; fmt.dwFlags=PFD_DRAW_TO_WINDOW|PFD_SUPPORT_OPENGL;
    fmt.iPixelType=PFD_TYPE_RGBA; fmt.cColorBits=32;
    if(!window || !SetPixelFormat(dc,ChoosePixelFormat(dc,&fmt),&fmt)) return 3;
    auto ctx=wglCreateContext(dc);
    if(!ctx || !wglMakeCurrent(dc,ctx)) return 4;
    auto gen=NdCapture::proc<void (APIENTRY*)(GLsizei,GLuint*)>("glGenFramebuffers");
    auto bind=NdCapture::proc<NdCapture::Bind>("glBindFramebuffer");
    auto attach=NdCapture::proc<void (APIENTRY*)(GLenum,GLenum,GLenum,GLuint,GLint)>("glFramebufferTexture2D");
    if(!gen || !bind || !attach) return 5;
    constexpr GLenum fb=0x8d40;
    GLuint panel,tex;
    gen(1,&panel); bind(fb,panel);
    glGenTextures(1,&tex); glBindTexture(GL_TEXTURE_2D,tex);
    glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA8,layout.width,layout.height,0,GL_RGBA,GL_UNSIGNED_BYTE,nullptr);
    attach(fb,0x8ce0,GL_TEXTURE_2D,tex,0);
    glViewport(0,0,layout.width,layout.height);
    glPixelStorei(GL_PACK_ALIGNMENT,8);
    glPixelStorei(GL_PACK_ROW_LENGTH,300);
    NdCapture nd;
    if(!nd.start(argv[1],layout)) return 6;
    Runways db;
    Runway rw{};
    rw.icao="ZUUU"; rw.name="02L"; rw.lat=30.578526; rw.lon=103.947; rw.hdg=21.84;
    if(argc>=4) db.load(argv[3]);
    else { db.rows.push_back(rw); db.index["ZUUU02L"]=0; }
    Frame base{};
    base.s.lat=30.466; base.s.lon=103.894; base.s.trk_true=22;
    base.s.on_ground=false; base.fmsApproach=base.ls=true;
    base.s.gs_kt=135; base.s.radio_alt_ft=2100; base.s.vs_fpm=-700;
    nd.fallback(base,db);
    std::ifstream data(argv[2],std::ios::binary);
    const int foTop=calibra ? 755 : 1262;
    NdStrip fo;
    bool ok=true;
    auto dispatch=[](XPLMDrawingPhase p,int before) {
        auto h=hooks.at(p);
        return h.before==before && h.fn(p,before,h.ref);
    };
    for(int i=1;i<=3;++i) {
        seconds=float(i);
        bind(fb,panel);
        glClearColor(0,0,0,1);
        glClear(GL_COLOR_BUFFER_BIT);
        ok &= dispatch(xplm_Phase_Gauges,0);
        if(i<3) {
            NdStrip capt;
            if(!data.read(reinterpret_cast<char*>(capt.rgba.data()),capt.rgba.size()) ||
               !data.read(reinterpret_cast<char*>(fo.rgba.data()),fo.rgba.size())) ok=false;
            glTexSubImage2D(GL_TEXTURE_2D,0,layout.x,layout.height-layout.top-NdStrip::h,
                NdStrip::w,NdStrip::h,GL_RGBA,GL_UNSIGNED_BYTE,capt.rgba.data());
        }
        // Leave the FO title visible when CAPT goes blank.
        glTexSubImage2D(GL_TEXTURE_2D,0,layout.x,layout.height-foTop-NdStrip::h,
            NdStrip::w,NdStrip::h,GL_RGBA,GL_UNSIGNED_BYTE,fo.rgba.data());
        bind(fb,0);
        ok &= dispatch(xplm_Phase_Window,1);
        for(auto [name,expected]:{std::pair{0x8caa,0}, {0x8ca6,0}, {GL_PACK_ALIGNMENT,8}, {GL_PACK_ROW_LENGTH,300}}) {
            GLint v=-1; glGetIntegerv(name,&v); ok &= v==expected;
        }
        ok &= glGetError()==GL_NO_ERROR;
        bool done=false;
        for(int j=0;j<200 && !done;++j) {
            Sleep(5);
            std::lock_guard guard(nd.mutex);
            done=nd.latest.time==seconds;
        }
        Frame f=base; f.time=seconds;
        auto result=nd.fallback(f,db);
        const auto* selected=db.select(f);
        ok &= (i==2 ? selected && selected->icao=="ZUUU" && selected->name=="02L" : !selected);
        result.apply(f);
        ok &= done && f.airport+f.runway==(i==2?"ZUUU02L":"") && f.procedure==(i==2?"I02LX":"");
    }
    Frame mcdu=base; mcdu.airport="ZUUU"; mcdu.runway="02R";
    nd.fallback(mcdu,db);
    seconds=4;
    bind(fb,panel);
    ok &= dispatch(xplm_Phase_Gauges,0) && dispatch(xplm_Phase_Window,1);
    bind(fb,0);
    ok &= nd.nearby.empty() && nd.latest.time<0 && nd.next==0 && mcdu.runway=="02R";
    base.time=5;
    nd.fallback(base,db);
    ok &= !nd.nearby.empty() && base.airport.empty();
    nd.stop();
    ok &= hooks.empty();
    glDeleteTextures(1,&tex);
    wglMakeCurrent(nullptr,nullptr); wglDeleteContext(ctx);
    ReleaseDC(window,dc); DestroyWindow(window);
    std::cout<<(ok?"PASS":"FAIL")<<" WGL callbacks, late panel write, OCR worker, GL state, blank frame and shutdown\n";
    return ok?0:1;
}
