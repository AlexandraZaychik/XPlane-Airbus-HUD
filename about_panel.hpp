// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <windows.h>
#include <objidl.h>
#include <gdiplus.h>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace port {
// Shared by the plugin and offline preview. Top-down BGRA, rendered at 2x.
constexpr int about_width=520,about_height=328,about_scale=2;
constexpr int about_link_x=36,about_link_y=210,about_link_w=448,about_link_h=54;
constexpr int about_close_x=420,about_close_y=282,about_close_w=64,about_close_h=26;
constexpr const wchar_t* about_url=L"https://github.com/AlexandraZaychik/XPlane-Airbus-HUD";

inline void addRoundRect(Gdiplus::GraphicsPath& path,float x,float y,float w,float h,float r) {
    const float d=r*2.f;
    path.AddArc(x,y,d,d,180.f,90.f);
    path.AddArc(x+w-d,y,d,d,270.f,90.f);
    path.AddArc(x+w-d,y+h-d,d,d,0.f,90.f);
    path.AddArc(x,y+h-d,d,d,90.f,90.f);
    path.CloseFigure();
}

inline std::vector<unsigned char> raster_about_panel(bool chinese,const std::string& version="0.3") {
    using namespace Gdiplus;
    GdiplusStartupInput input;
    ULONG_PTR token=0;
    if (GdiplusStartup(&token,&input,nullptr)!=Ok)
        throw std::runtime_error("About: cannot initialize GDI+");

    std::vector<unsigned char> pixels;
    try {
        const int pw=about_width*about_scale,ph=about_height*about_scale;
        Bitmap surface(pw,ph,PixelFormat32bppARGB);
        {
            Graphics g(&surface);
            g.SetSmoothingMode(SmoothingModeAntiAlias);
            g.SetTextRenderingHint(TextRenderingHintClearTypeGridFit);
            g.SetPixelOffsetMode(PixelOffsetModeHighQuality);
            g.ScaleTransform(static_cast<REAL>(about_scale),static_cast<REAL>(about_scale));

            const float W=static_cast<float>(about_width),H=static_cast<float>(about_height);

            // Cool architectural palette inspired by minimal slate diagrams
            const Color bgWhite(255,248,250,252);
            const Color panelTint(255,236,241,245);
            const Color borderLight(255,202,214,224);
            const Color lineSlate(255,107,126,140);
            const Color lineMuted(255,168,186,198);
            const Color dashTeal(255,126,162,172);
            const Color ink(255,44,58,69);
            const Color inkBody(255,66,83,96);
            const Color inkMuted(255,118,136,150);
            const Color inkDim(255,146,162,174);

            // Pure cool white background & hairline border
            g.Clear(bgWhite);
            Pen outerPen(borderLight,1.f);
            g.DrawRectangle(&outerPen,0.5f,0.5f,W-1.f,H-1.f);

            // Subtle technical blueprint FPV motif in the upper-right area
            const float mx=364.f,my=62.f;
            Pen fineDash(Color(150,152,178,188),1.f);
            const REAL dashPattern[2]={3.f,3.f};
            fineDash.SetDashPattern(dashPattern,2);
            g.DrawLine(&fineDash,mx-28.f,my,mx+28.f,my);
            g.DrawLine(&fineDash,mx,my-20.f,mx,my+20.f);
            // Delicate horizon ticks
            Pen motifPen(lineMuted,1.1f);
            g.DrawLine(&motifPen,mx-22.f,my-11.f,mx-13.f,my-11.f);
            g.DrawLine(&motifPen,mx+13.f,my-11.f,mx+22.f,my-11.f);
            g.DrawLine(&motifPen,mx-22.f,my+11.f,mx-13.f,my+11.f);
            g.DrawLine(&motifPen,mx+13.f,my+11.f,mx+22.f,my+11.f);
            // Minimal FPV symbol
            SolidBrush fpvBg(panelTint);
            Pen fpvPen(dashTeal,1.25f);
            g.FillEllipse(&fpvBg,mx-5.5f,my-5.5f,11.f,11.f);
            g.DrawEllipse(&fpvPen,mx-5.5f,my-5.5f,11.f,11.f);
            g.DrawLine(&fpvPen,mx-5.5f,my,mx-12.f,my);
            g.DrawLine(&fpvPen,mx+5.5f,my,mx+12.f,my);
            g.DrawLine(&fpvPen,mx,my-5.5f,mx,my-10.5f);

            // Fonts
            const wchar_t* uiFontName=chinese ? L"Microsoft YaHei UI" : L"Segoe UI";
            FontFamily uiFamily(uiFontName);
            FontFamily latinFamily(L"Segoe UI");
            FontFamily monoFamily(L"Consolas");

            auto drawText=[&](const std::wstring& s,const FontFamily& fam,float size,int style,
                              const Color& color,float x,float y,float w,float h,
                              StringAlignment hAlign=StringAlignmentNear,
                              StringAlignment vAlign=StringAlignmentNear) {
                Font f(&fam,size,style,UnitPixel);
                SolidBrush brush(color);
                StringFormat fmt;
                fmt.SetAlignment(hAlign);
                fmt.SetLineAlignment(vAlign);
                fmt.SetFormatFlags(StringFormatFlagsNoWrap);
                RectF r(x,y,w,h);
                g.DrawString(s.c_str(),static_cast<int>(s.size()),&f,r,&fmt,&brush);
            };

            // Title & metadata
            drawText(L"ToLiss HUD",latinFamily,25.f,FontStyleBold,ink,36.f,35.f,260.f,34.f);
            const std::wstring ver(version.begin(),version.end());
            const std::wstring meta=chinese
                ? (L"v"+ver+L"  ·  GPLv3  ·  开源")
                : (L"v"+ver+L"  ·  GPLv3  ·  Open Source");
            drawText(meta,uiFamily,12.f,FontStyleRegular,inkMuted,37.f,71.f,260.f,20.f);

            // Pill badge matching reference AP1 callout style
            const float bw=chinese ? 72.f : 58.f,bh=24.f,bx=W-36.f-bw,by=50.f;
            GraphicsPath badgePath;
            addRoundRect(badgePath,bx,by,bw,bh,12.f);
            SolidBrush badgeBg(Color(255,255,255,255));
            Pen badgePen(lineSlate,1.1f);
            g.FillPath(&badgeBg,&badgePath);
            g.DrawPath(&badgePen,&badgePath);
            drawText(chinese ? L"免费软件" : L"FREE",uiFamily,10.5f,FontStyleBold,ink,
                     bx,by,bw,bh,StringAlignmentCenter,StringAlignmentCenter);

            // Dashed technical divider
            Pen divPen(Color(255,160,182,192),1.f);
            const REAL divDash[2]={4.f,3.f};
            divPen.SetDashPattern(divDash,2);
            g.DrawLine(&divPen,36.f,108.f,W-36.f,108.f);

            // Description & author
            drawText(chinese ? L"本插件为免费软件，源代码遵循 GPLv3 协议开源。"
                             : L"This plugin is free software, open-sourced under GPLv3.",
                     uiFamily,13.5f,FontStyleRegular,inkBody,
                     36.f,126.f,W-72.f,22.f);
            drawText(chinese ? L"作者：布洛妮娅"
                             : L"Author: Bronya (\u5e03\u6d1b\u59ae\u5a05)",
                     uiFamily,12.5f,FontStyleRegular,ink,
                     36.f,152.f,W-72.f,22.f);
            drawText(L"ToLiss A320  /  Laminar A330-300  /  Calibra A330-200",
                     latinFamily,12.f,FontStyleRegular,inkMuted,
                     36.f,177.f,W-72.f,20.f);

            // Clickable GitHub repository card (cool flat slate tint)
            const float lx=static_cast<float>(about_link_x),ly=static_cast<float>(about_link_y);
            const float lw=static_cast<float>(about_link_w),lh=static_cast<float>(about_link_h);
            GraphicsPath cardPath;
            addRoundRect(cardPath,lx,ly,lw,lh,6.f);
            SolidBrush cardFill(panelTint);
            Pen cardBorder(borderLight,1.f);
            g.FillPath(&cardFill,&cardPath);
            g.DrawPath(&cardBorder,&cardPath);

            drawText(L"GITHUB",latinFamily,9.5f,FontStyleBold,inkMuted,
                     lx+16.f,ly+10.f,200.f,14.f);
            drawText(L"github.com/AlexandraZaychik/XPlane-Airbus-HUD",monoFamily,12.f,FontStyleRegular,
                     ink,lx+16.f,ly+27.f,340.f,18.f);

            // Subtle white outlined Open button
            const float obw=66.f,obh=26.f,obx=lx+lw-14.f-obw,oby=ly+(lh-obh)*0.5f;
            GraphicsPath btnPath;
            addRoundRect(btnPath,obx,oby,obw,obh,5.f);
            SolidBrush btnFill(Color(255,255,255,255));
            Pen btnPen(lineSlate,1.f);
            g.FillPath(&btnFill,&btnPath);
            g.DrawPath(&btnPen,&btnPath);
            drawText(chinese ? L"打开 ↗" : L"Open ↗",uiFamily,11.f,FontStyleRegular,ink,
                     obx,oby,obw,obh,StringAlignmentCenter,StringAlignmentCenter);

            // Footer & close button
            drawText(chinese ? L"X-Plane 12  ·  按 Esc 也可关闭" : L"X-Plane 12  ·  Press Esc to close",
                     uiFamily,11.f,FontStyleRegular,inkDim,
                     36.f,282.f,260.f,26.f,StringAlignmentNear,StringAlignmentCenter);

            const float cbx=static_cast<float>(about_close_x),cby=static_cast<float>(about_close_y);
            const float cbw=static_cast<float>(about_close_w),cbh=static_cast<float>(about_close_h);
            GraphicsPath closePath;
            addRoundRect(closePath,cbx,cby,cbw,cbh,5.f);
            g.FillPath(&btnFill,&closePath);
            g.DrawPath(&btnPen,&closePath);
            drawText(chinese ? L"关闭" : L"Close",uiFamily,11.f,FontStyleRegular,ink,
                     cbx,cby,cbw,cbh,StringAlignmentCenter,StringAlignmentCenter);
        }

        BitmapData data{};
        Rect lockRect(0,0,pw,ph);
        if (surface.LockBits(&lockRect,ImageLockModeRead,PixelFormat32bppARGB,&data)!=Ok)
            throw std::runtime_error("About: cannot lock bitmap");
        pixels.resize(static_cast<size_t>(pw)*ph*4);
        const auto* src=static_cast<const unsigned char*>(data.Scan0);
        for (int y=0;y<ph;++y) {
            std::memcpy(pixels.data()+static_cast<size_t>(y)*pw*4,
                        src+static_cast<size_t>(y)*data.Stride,
                        static_cast<size_t>(pw)*4);
        }
        surface.UnlockBits(&data);
    } catch (...) {
        GdiplusShutdown(token);
        throw;
    }
    GdiplusShutdown(token);
    return pixels;
}
}
