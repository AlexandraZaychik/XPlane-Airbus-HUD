// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "procedure.hpp"
#include <ocradlib.h>
#include <memory>

namespace port {
// Captain's ND on the lit panel.
// Input is GL_RGBA, bottom row first. No screen or camera coordinates.
struct NdStrip {
    static constexpr int w=280, h=53;
    std::array<unsigned char,w*h*4> rgba{};
};

inline std::string readNd(const NdStrip& input) {
    std::array<unsigned char,NdStrip::w*NdStrip::h> green{};
    unsigned peak=0;
    for(int y=0;y<NdStrip::h;++y) for(int x=0;x<NdStrip::w;++x) {
        const auto* p=&input.rgba[((NdStrip::h-1-y)*NdStrip::w+x)*4];
        unsigned v=std::max(0,int(p[1])-std::max(p[0],p[2]));
        peak=std::max(peak,v);
        green[y*NdStrip::w+x]=static_cast<unsigned char>(v);
    }
    if(peak<20) return {};
    std::unique_ptr<OCRAD_Descriptor,decltype(&OCRAD_close)> handle(OCRAD_open(),OCRAD_close);
    auto* d=handle.get();
    OCRAD_Pixmap pix{green.data(),NdStrip::h,NdStrip::w,OCRAD_greymap};
    if(!d || OCRAD_set_image(d,&pix,true) || OCRAD_set_threshold(d,255-int(peak*0.45)) ||
       OCRAD_recognize(d,false) || OCRAD_result_blocks(d)!=1 || OCRAD_result_lines(d,0)!=1) return {};
    auto* line=OCRAD_result_line(d,0,0);
    if(!line) return {};
    auto s=std::string(line);
    if(s.ends_with('\n')) s.pop_back();
    return trim(s);
}

}
