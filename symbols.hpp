// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "approach_geometry.hpp"
#include <cwchar>

namespace port {
using Canvas=hud::Batch;
inline std::wstring digits(double v,const wchar_t* fmt=L"%.0f") {
    wchar_t buf[32]{};
    std::swprintf(buf,32,fmt,v);
    return buf;
}
inline void ring(Canvas& b,double x,double y,double r,bool solid=false) {
    Polyline p;
    for(int i=0;i<20;i++) p.push_back({x+r*std::cos(i*kPi/10),y+r*std::sin(i*kPi/10)});
    if(solid) b.fill(p,true); else b.line(p,2.6,true,true);
}
inline Vec2 direction(const SimState& s,double az,double elevation) {
    auto a=rad(az),e=rad(elevation);
    auto d=aircraft_rotation(s).tmul({std::sin(a)*std::cos(e),std::cos(a)*std::cos(e),std::sin(e)});
    if(d.z<.1) return {-9999,-9999};
    constexpr double focal=36.5714*180/kPi;
    return {640+focal*d.x/d.z,329.143-focal*d.y/d.z};
}
constexpr double tapeMid=510.5, shortMid=317., fullSpan=181.6;
inline Polyline needle(double dots,bool vertical,double centre=510.,double locY=820.,double spacing=54.) {
    Polyline out;
    if(!std::isfinite(dots)) return out;
    double offset=std::clamp(dots,-2.,2.)*spacing;
    const double tip=std::copysign(15.,dots);
    Polyline shape{{0,-11},{tip,0},{0,11}};
    if(std::abs(dots)<=2) {shape.push_back({-tip,0});shape.push_back({0,-11});}
    for(auto p:shape)
        out.push_back(vertical?Vec2{1000+p.y,centre+offset+p.x}:Vec2{640+offset+p.x,locY+p.y});
    return out;
}
inline void vorInfo(Canvas& b,const Pfd::Vor& v) {
    if(!v.receiver) return;
    auto id=v.ident;
    double freq=std::isfinite(v.freq)?v.freq:v.dmeFreq;
    if(id.empty() && std::isfinite(freq)) id=digits(freq,L"%.2f");
    if(id.empty()) return;
    b.text(64,758,L"VOR"+std::to_wstring(v.receiver),23,hud::kStart,true);
    b.text(64,785,id,23,hud::kStart,true);
    if(std::isfinite(v.distance)) b.text(64,812,digits(v.distance,L"%.1f")+L" NM",23,hud::kStart,true);
}
inline void landingScale(Canvas& b,const Frame& f,const Guidance& g,bool horizontalOnly) {
    const auto& p=f.p;
    const bool low=f.s.on_ground;
    const bool landing=landingDisplay(f);
    const double locY=low?621.:landing?786.:820., spacing=low?34.:54.;
    const double centre=f.xwind?shortMid:tapeMid;
    const auto mode=f.ls?landingMode(f):LandingMode::Radio;
    auto scale=[&](double dots,bool vertical,double since){
        if(!Guidance::steadyOrBright(since,f.simTime)) return;
        if(!std::isfinite(dots) && !f.s.on_ground) {
            const double at=vertical?g.gsAt:g.locAt;
            if(at>=0 && !Guidance::faultBright(at,f.simTime)) return;
            if(vertical) {
                // CSN 24508 fig 127: F above the G/S stack, with a short rule.
                if(flsVertical(mode)) {
                    b.text(1000,centre-46,L"F",24,hud::kMid,true);
                    b.line(Polyline{{992,centre-39},{1008,centre-39}},2,true);
                }
                for(int j=0;j<3;++j) b.text(1000,centre-17+25*j,std::wstring(1,L"G/S"[j]),24,hud::kMid,true);
            } else b.text(640,locY+9,mode==LandingMode::Floc?L"F-LOC":L"LOC",25,hud::kMid,true);
            return;
        }
        for(int i:{-2,-1,1,2}) ring(b,vertical?1000:640+i*spacing,vertical?centre+i*spacing:locY,low?6:5);
        if(vertical) b.line(Polyline{{978,centre},{1022,centre}},3,true);
        else b.line(Polyline{{640,locY-18},{640,locY+18}},3,true);
        auto diamond=needle(dots,vertical,centre,locY,spacing);
        if(diamond.empty()) return;
        if(!vertical) {
            const double x=diamond.front().x;
            auto outline=[&](double width,double height) {
                auto shape=diamond;
                for(auto& q:shape) {
                    q.x=x+(q.x-x)*width/15.;
                    q.y=locY+(q.y-locY)*height/11.;
                }
                b.line(shape,3,true);
            };
            if(mode==LandingMode::Floc) {
                outline(spacing*.5,spacing*.25);
                outline(spacing*.28,spacing*.14);
            } else {
                outline(spacing*.5,spacing*.25);
                if(mode!=LandingMode::Radio)
                    b.text(640-2*spacing,locY-21,mode==LandingMode::LocFls?L"LOC":L"B/C",23,hud::kStart,true);
            }
        } else if(flsVertical(mode)) {
            // CSN 24508 figs 125-126: F-G/S outer diamond matches G/S size with inner nested outline.
            const double y=diamond.front().y;
            for(double scaleFactor:{1.,.50}) {
                auto shape=diamond;
                for(auto& q:shape) {
                    q.x=1000+(q.x-1000)*scaleFactor*14./11.;
                    q.y=y+(q.y-y)*scaleFactor*21./15.;
                }
                b.line(shape,3,true);
            }
        } else {
            auto shape=diamond;
            const double y=diamond.front().y;
            for(auto& q:shape) {
                q.x=1000+(q.x-1000)*14./11.;
                q.y=y+(q.y-y)*21./15.;
            }
            b.line(shape,3,true);
        }
    };
    scale(p.loc,false,g.locScaleSince);
    // CSN 13266 #25: flashing L/DEV at top-left of LOC scale when FINAL armed/engaged with LS on.
    if(g.ldevConflictAt>=0 && Guidance::blinkOn(f.simTime-g.ldevConflictAt))
        b.text(640-2*spacing-16,locY-19,L"L/DEV",21,hud::kEnd,true);
    if(horizontalOnly) return;
    scale(p.gs,true,g.gsScaleSince);
    // CSN 13266 #11: flashing V/DEV at top of G/S scale when FINAL or non-LS approach selected with LS on.
    if(g.vdevConflictAt>=0 && Guidance::blinkOn(f.simTime-g.vdevConflictAt))
        b.text(1000,centre-2*spacing-20,L"V/DEV",21,hud::kMid,true);
    if(!p.marker.empty()) b.text(1000,centre+2*spacing+38.,p.marker,23,hud::kMid,true);
    const bool gls=!flsVertical(mode) && glsIndicated(f);
    // CSN 24508 figures 137-139. Do not display a tuned ILS as an FLS facility.
    if(!g.stationFlag.empty()) {
        if(Guidance::faultBright(g.stationAt,f.simTime))
            b.text(64,785,g.stationFlag,23,hud::kStart,true);
    } else if(flsVertical(mode)) {
        if(f.flsAnchor && std::isfinite(f.procedureFpa)) {
            const auto& anchor=*f.flsAnchor;
            auto id=(anchor.endpoint?std::string("EP"):f.airport)+f.runway;
            b.text(64,758,std::wstring(id.begin(),id.end()),23,hud::kStart,true);
            b.text(64,785,digits(-f.procedureFpa,L"%.1f")+L"\u00b0",23,hud::kStart,true);
            double nm=std::hypot(anchor.position.x,anchor.position.y)/1852.;
            b.text(64,812,digits(nm,L"%.1f")+L" NM",23,hud::kStart,true);
        }
    } else if(gls) {
        const auto id=p.channel>0 && !p.ident.empty() ? p.ident : !f.glsIdent.empty() ? f.glsIdent : p.ident;
        const int ch=p.channel>0 ? p.channel : f.glsChannel;
        if(!id.empty()) b.text(64,758,id,23,hud::kStart,true);
        if(ch>0) b.text(64,785,digits(ch,L"%05.0f"),23,hud::kStart,true);
        if(std::isfinite(p.dme)) b.text(64,812,digits(p.dme,L"%.1f")+L" NM",23,hud::kStart,true);
    } else {
        if(!p.ident.empty()) b.text(64,758,p.ident,23,hud::kStart,true);
        if(std::isfinite(p.freq)) b.text(64,785,digits(p.freq,L"%.2f"),23,hud::kStart,true);
        if(std::isfinite(p.dme)) b.text(64,812,digits(p.dme,L"%.1f")+L" NM",23,hud::kStart,true);
    }
    const bool hasGlsCourse=gls && (std::isfinite(f.glsCourse) || p.channel>0);
    const double course=mode==LandingMode::Floc && f.flsAnchor ? f.flsAnchor->trueCourse :
        gls && (p.channel<=0 || !std::isfinite(p.course)) && std::isfinite(f.glsCourse) ? f.glsCourse :
        p.course+f.s.hdg_true-f.s.hdg_mag;
    if(std::isfinite(course)&&(mode==LandingMode::Floc || std::isfinite(p.freq) || hasGlsCourse)&&p.hdgOK) {
        auto q=direction(f.s,course,0);
        if(q.x>15 && q.x<1265) {
            // Figures 129-130. LOC with F-G/S retains the single shaft.
            if(mode==LandingMode::Floc) {
                for(double x:{q.x-3.5,q.x+3.5}) b.line(Polyline{{x,q.y},{x,q.y-54}},3,true);
            } else b.line(Polyline{{q.x,q.y},{q.x,q.y-54}},3,true);
            b.line(Polyline{{q.x-11,q.y-18},{q.x+11,q.y-18}},3,true);
        }
    }
}
}

namespace port {
inline double targetSpeed(const Frame& f) {
    return f.phase!=Phase::Rollout && f.p.takeoff && std::isfinite(f.p.v2)?f.p.v2:f.p.speed;
}
inline void box(Canvas& b,double x,double y,double w,double h,bool fill=false) {
    Polyline points{{x-w,y-h},{x+w,y-h},{x+w,y+h},{x-w,y+h}};
    if(fill) b.fill(points,true); else b.line(points,2.5,true,true);
}
// DSC-34-SURV-70a-20-30, PDF 13-14. Trend is the predicted IAS change in 10 s.
inline bool speedTrendVisible(bool visible,double change) {
    return std::isfinite(change) && (visible ? std::abs(change)>=1 : std::abs(change)>2);
}
inline std::wstring metricDigits(double meters,double feet) {
    if(!std::isfinite(meters)) meters=10*std::round(feet*.03048);
    return digits(meters==0?0:meters,L"%05.0f");
}
// Both short tapes sit just above the aircraft reference. Keep baro and wind
// anchored to the full display (DSC-34-SURV-70a-20-40, PDF 40, 42).

constexpr double speedHalf=10*4.25, altHalf=250*.32;
// Keep the horizon out of the two instrument strips, including in a bank.
// Work in the same angular canvas as the flight path symbols.
inline void flightHorizon(Canvas& b,const Frame& f) {
    const auto& s=f.s;
    const bool reduced=f.declutter==2;
    const bool shortSpeed=f.xwind || reduced;
    const double mid=shortSpeed?shortMid:tapeMid;
    const double sh=shortSpeed?speedHalf:fullSpan, ah=f.xwind?altHalf:fullSpan;
    const bool altitude=!reduced && f.phase!=Phase::Rollout;
    Polyline left{{50,mid-sh},{168,mid-sh},{168,mid+sh},{50,mid+sh}};
    const double altBottom=mid+ah+(f.xwind && f.p.altitude<f.s.ind_alt_ft-250 && !f.p.metric?34:0);
    Polyline right{{1024,mid-ah},{1157,mid-ah},{1157,altBottom},{1024,altBottom}};
    const bool gsScale=!reduced && !s.on_ground && (f.ls || f.p.npa) && f.phase!=Phase::Takeoff;
    if(gsScale) for(int j:{0,3}) right[j].x=972;
    Polyline line{direction(s,s.hdg_true-30,0),direction(s,s.hdg_true+30,0)};
    for(const auto& part:clip_segments_outside(line,left)) {
        if(!altitude) b.line(part,2.6,true);
        else for(const auto& segment:clip_segments_outside(part,right)) b.line(segment,2.6,true);
    }
    if(reduced || !f.p.hdgOK) return;
    auto obscured=[&](Vec2 p) {
        return (gsScale && p.x>949 && p.x<1030 && std::abs(p.y-mid)<150) ||
               (!reduced && f.fmsApproach && p.x>184 && p.x<320 && std::abs(p.y-mid+48)<52) ||
               (p.x>=50 && p.x<=188 && std::abs(p.y-mid)<=sh+3) ||
               (altitude && p.x>=1024 && p.x<=1157 && p.y>=mid-ah-3 && p.y<=altBottom+3);
    };
    const int start=int(std::floor(s.hdg_mag/5))*5;
    for(int h=start-20;h<=start+20;h+=5) {
        double az=s.hdg_true+h-s.hdg_mag;
        auto tick=direction(s,az,0);
        auto end=direction(s,az,h%10?-.22:-.35);
        if(obscured(tick) || obscured(end)) continue;
        b.line(Polyline{tick,end},2.4,true);
        if(h%10) continue;
        auto label=direction(s,az,-.76);
        if(obscured(label)) continue;
        auto l=direction(s,az-.5,0),r=direction(s,az+.5,0);
        b.text(label.x,label.y+8,digits((h+360)%360/10,L"%02.0f"),21,hud::kMid,true,
               deg(std::atan2(r.y-l.y,r.x-l.x)),0);
    }
}
// DSC-34-SURV-70a-20-30 PDF 12-13. The track diamond is needed near
// the horizon. The wider landing band includes the sampled 3-degree final.
inline void headingReferences(Canvas& b,const Frame& f) {
    const auto& s=f.s;
    auto at=[&](double az,double offset){return direction(s,az,offset/36.5714);};
    b.line(Polyline{at(s.hdg_true,16),at(s.hdg_true,-15)},2.6,true);
    if(std::isfinite(f.p.headingTarget)) {
        const double offset=wrap180(f.p.headingTarget-s.hdg_mag);
        auto q=at(s.hdg_true+std::clamp(offset,-12.,12.),0);
        if(std::abs(offset)<=12)
            b.line(Polyline{{q.x,q.y-2},{q.x-10,q.y-20},{q.x+10,q.y-20}},3,true,true);
        else b.text(q.x,q.y-12,digits(std::fmod(std::round(f.p.headingTarget)+360.,360.),L"%03.0f"),23,hud::kMid,true);
    }
    if(!std::isfinite(s.trk_true) || s.gs_kt<=0) return;
    double t=s.trk_true;
    // Do not put a second diamond inside the FPV (CSN 24508, fig 135).
    const double path=deg(std::atan2(s.vy_fps*.3048,s.gs_kt*1852./3600));
    if(std::abs(path)>(landingDisplay(f)?3.5:1.)) return;
    const auto marker=at(t,-8), fpv=direction(s,t,path);
    if(std::hypot(marker.x-fpv.x,marker.y-fpv.y)<26) return;
    if(std::abs(wrap180(t-s.hdg_true))>12.) return;
    b.line(Polyline{at(t,0),at(t+.2,-8),at(t,-16),at(t-.2,-8)},2.6,true,true);
}
// CSN 00013228.0001001 illus 002 / 039 / 041 / 042 / 043.
constexpr double altLineX=1113.112, altTextX=1100.0;
constexpr double altBarLeft=1048.0, altBarRight=1150.8;
constexpr double altBugLeft=1034.0, altBugRight=1068.0, altBugHalfH=35.0;
constexpr double altBugNotch=5.0, altBugNotchH=5.5, altBugGapH=13.0;
struct AltRect { double x0,y0,x1,y1; };
inline AltRect altReadoutBox(bool xwind,double mid,double indAlt) {
    return xwind?AltRect{1056.0,mid-19.0,1148.0,mid+19.0}
                :AltRect{std::abs(indAlt)+20.0>=10000.0?1043.0:1057.3,mid-19.1,1150.8,mid+19.1};
}
inline void altitudeBug(Canvas& b,hud::Scene& bugFill,double y,bool managed,
                        const AltRect& readout,bool hasCutout,double cutoutLeft) {
    const double yTop=y-altBugHalfH, yBot=y+altBugHalfH;
    auto leftAt=[&](double py) {
        const double d=std::abs(py-y);
        return d<altBugNotchH?altBugLeft+altBugNotch*(1.-d/altBugNotchH):altBugLeft;
    };
    auto rightAt=[&](double py) {
        double r=altBugRight;
        if(py>readout.y0 && py<readout.y1) r=std::min(r,readout.x0);
        if(hasCutout && py>y-altBugGapH && py<y+altBugGapH) r=std::min(r,cutoutLeft);
        return r;
    };
    if(managed) {
        // CSN 00013228 illus 041: single seam-free polygon carved around the readout box and digits.
        std::vector<double> ys{yTop,yBot,y-altBugNotchH,y,y+altBugNotchH};
        if(readout.y0>yTop && readout.y0<yBot) ys.push_back(readout.y0);
        if(readout.y1>yTop && readout.y1<yBot) ys.push_back(readout.y1);
        if(hasCutout) {
            if(y-altBugGapH>yTop && y-altBugGapH<yBot) ys.push_back(y-altBugGapH);
            if(y+altBugGapH>yTop && y+altBugGapH<yBot) ys.push_back(y+altBugGapH);
        }
        std::sort(ys.begin(),ys.end());
        ys.erase(std::unique(ys.begin(),ys.end(),[](double a,double c){return std::abs(a-c)<1e-6;}),ys.end());
        Polyline poly;
        poly.push_back({altBugLeft,ys.front()});
        for(size_t i=0;i+1<ys.size();++i) {
            const double ya=ys[i], yb=ys[i+1], r=rightAt((ya+yb)*.5);
            poly.push_back({r,ya});
            poly.push_back({r,yb});
        }
        poly.push_back({altBugLeft,ys.back()});
        for(size_t i=ys.size()-1;i-->0;) poly.push_back({leftAt(ys[i]),ys[i]});
        bugFill.has_main=true;
        bugFill.main.fill(poly,true);
    }
    const Polyline readoutPoly{{readout.x0,readout.y0},{readout.x1,readout.y0},
                               {readout.x1,readout.y1},{readout.x0,readout.y1}};
    auto stroke=[&](const Polyline& seg) {
        for(const auto& part:clip_segments_outside(seg,readoutPoly)) b.line(part,2.5,true);
    };
    stroke({{altBugRight,yTop},{altBugLeft,yTop},{altBugLeft,y-altBugNotchH},
            {altBugLeft+altBugNotch,y},{altBugLeft,y+altBugNotchH},{altBugLeft,yBot},{altBugRight,yBot}});
    if(hasCutout) {
        stroke({{altBugRight,yTop},{altBugRight,y-altBugGapH}});
        stroke({{altBugRight,y+altBugGapH},{altBugRight,yBot}});
    } else {
        stroke({{altBugRight,yTop},{altBugRight,yBot}});
    }
}
// CSN 00013228.0001001 illus 042 / 043: out-of-range target sits clear above/below the bar, right-aligned.
inline void targetAltLabel(Canvas& b,hud::Scene& inverse,double barRight,double edgeY,bool above,
                           const std::wstring& str,bool managed) {
    constexpr double size=25.0, glyphH=22.0, padX=6.0, padY=4.0, gap=5.5;
    if(!managed) {
        b.text(barRight-2.0,above?edgeY-gap-1.5:edgeY+gap+glyphH+1.5,str,size,hud::kEnd,true);
        return;
    }
    const double width=str.size()*17.5+padX*2.0;
    const double height=glyphH+padY*2.0;
    const double x1=barRight, x0=x1-width;
    const double y0=above?edgeY-gap-height:edgeY+gap, y1=y0+height;
    b.fill({{x0,y0},{x1,y0},{x1,y1},{x0,y1}},true);
    inverse.has_main=true; inverse.rgb[1]=0; inverse.outline=0;
    inverse.main.text((x0+x1)*.5,y1-padY,str,size,hud::kMid,true);
}
inline void reverseLabel(Canvas& b,hud::Scene& inverse,double x,double y,const std::wstring& str,double size) {
    const bool angle=str.ends_with(L"\u00b0");
    box(b,x,y-size*(angle?.43:.35),str.size()*size*.31+4,size*(angle?.61:.51),true);
    inverse.has_main=true; inverse.rgb[1]=0; inverse.outline=0;
    inverse.main.text(x,y,str,size,hud::kMid,true);
}
// DSC-34-SURV-70a-20-30, PDF 14-15. Continuous sides with alternating
// filled and hollow cells. Keep the first solid block on the speed limit.
inline void speedBand(Canvas& b,double x,double top,double bottom,bool upper) {
    if(!(bottom>top)) return;
    const double length=bottom-top;
    box(b,x,(top+bottom)/2,5,length/2);
    for(double d=0;d<length;d+=20) {
        const double h=std::min(12.,length-d);
        box(b,x,upper?bottom-d-h/2:top+d+h/2,5,h/2,true);
    }
}
inline void tapes(Canvas& b,hud::Scene& bugFill,hud::Scene& inverse,const Frame& f,double airTime,bool altVisible,double trend) {
    const auto& p=f.p;
    const auto& s=f.s;
    const double mid=f.xwind?shortMid:tapeMid;
    const double x=141, a=1113;
    if(altVisible && p.altOK) {
        const double span=f.xwind?altHalf:fullSpan, top=mid-span, bot=mid+span;
        const double barLeft=f.xwind?1056.0:altBarLeft, barRight=f.xwind?1148.0:altBarRight;
        const double barCenter=(barLeft+barRight)*.5;
        const AltRect readout=altReadoutBox(f.xwind,mid,s.ind_alt_ft);
        // DSC-34-SURV-70a-20-30 PDF 19-20. Reserve two target rows above the baro.
        const double baroY=tapeMid+fullSpan+(p.metric?100:72);
        if(p.stdBaro || s.baro_mb>0) {
            const double bx=p.metric && p.stdBaro?a-39:a-18;
            b.text(bx,baroY,p.stdBaro?L"STD":L"QNH "+digits(s.baro_mb),26,hud::kMid,true);
            if(p.stdBaro) box(b,bx,baroY-10,31,17);
        }
        if(p.metric && std::isfinite(s.ind_alt_ft))
            b.text(a-5,baroY+36,metricDigits(p.currentM,s.ind_alt_ft)+L" M",26,hud::kMid,true);
        // FMS profile deviation uses the altitude tape, independently of the NPA box.
        const double diff=p.profile-s.ind_alt_ft;
        if(std::isfinite(diff) && !(std::abs(p.profile-p.altitude)<120) && !f.xwind && !f.goAround && !s.on_ground) {
            const double side=diff>0?-1.:1., py=mid+side*span;
            if(std::abs(diff)<=540) ring(b,1038,mid-diff*.32,7);
            else {
                Polyline arc;
                for(int i=0;i<=12;++i) arc.push_back({1038+8*std::cos(i*kPi/12),(py-side*8)+side*8*std::sin(i*kPi/12)});
                b.line(arc,2.5,true,true);
                b.text(1025,py+7,digits(std::min(99.,std::abs(diff)/100),L"%02.0f"),21,hud::kEnd,true);
            }
        }
        bool bugVisible=false;
        double targetY=mid;
        if(std::isfinite(p.altitude)) {
            targetY=mid-(p.altitude-s.ind_alt_ft)*.32;
            const bool outside=f.xwind?(targetY<top || targetY>bot):(targetY<top+17 || targetY>bot-17);
            auto label=p.fl?L"FL"+digits(p.altitude/100,L"%03.0f"):digits(p.altitude);
            if(p.metric) {
                const bool above=p.altitude>s.ind_alt_ft;
                // Keep the lower metric pair clear of the horizon under short tapes.
                const double first=above?top-44:tapeMid+fullSpan+29;
                auto meters=metricDigits(p.targetM,p.altitude)+L"M";
                label+=L"/";
                b.text(barCenter,first,above?meters:label,26,hud::kMid,true);
                b.text(barCenter,first+31,above?label:meters,26,hud::kMid,true);
                if(p.altConstraint) box(b,barCenter,first+6,57,31);
            } else if(outside) {
                targetAltLabel(b,inverse,barRight,targetY<mid?top:bot,targetY<mid,label,p.altManaged);
            }
            if(!outside) {
                bugVisible=true;
                const double by0=f.xwind?readout.y0:478.0, by1=f.xwind?readout.y1:543.0;
                const bool showTargetDigits=std::abs(targetY-mid)>34 && std::abs(std::remainder(p.altitude,500.))>=50;
                const bool on500Label=std::abs(targetY-mid)>34 && std::abs(std::remainder(p.altitude,500.))<50 &&
                                      !(targetY>by0-12 && targetY<by1+18);
                const bool hasCutout=showTargetDigits || on500Label;
                const double cutoutLeft=(on500Label || std::abs(p.altitude)>=10000)?1049.0:1064.0;
                altitudeBug(b,bugFill,targetY,p.altManaged,readout,hasCutout,cutoutLeft);
                // Multiples of 500 already have tape numerals. Keep the drum unobstructed.
                if(showTargetDigits)
                    b.text(altTextX,targetY+10.0,digits(p.altitude/100,L"%02.0f"),23,hud::kEnd,true);
            }
        }
        // Right-aligned 500-ft tape numerals; suppress when colliding with a non-matching target bug.
        const long long lo=static_cast<long long>(std::floor((s.ind_alt_ft-650)/100.))*100;
        const long long hi=static_cast<long long>(std::trunc(s.ind_alt_ft+651));
        for(long long v=lo;v<hi;v+=100) {
            if(((v%500)+500)%500!=0) continue;
            const double ly=mid-(v-s.ind_alt_ft)*.32;
            if(!(top+14<ly && ly<bot-6)) continue;
            const double by0=f.xwind?readout.y0:478.0, by1=f.xwind?readout.y1:543.0;
            if(ly>by0-12 && ly<by1+18) continue;
            if(bugVisible && std::abs(p.altitude-double(v))>=50. && std::abs(ly-targetY)<altBugHalfH+12.) continue;
            const std::wstring txt=v>=0?digits(double(v/100),L"%03.0f"):L"-"+digits(double(std::llabs(v)/100),L"%02.0f");
            b.text(altTextX,ly+10.0,txt,23,hud::kEnd,true);
        }
    }
    if(!p.iasOK) return;
    const bool reduced=f.declutter==2;
    const bool shortTape=f.xwind || reduced;
    const double spdMid=shortTape?shortMid:tapeMid;
    const double span=shortTape?speedHalf:fullSpan, top=spdMid-span, bot=spdMid+span;
    const double ias=std::max(30.,s.ias_kt);
    auto pos=[&](double v){return spdMid-(v-ias)*4.25;};
    auto inside=[&](double y){return shortTape?(y>=top && y<=bot):(y>=top+4 && y<=bot-4);};
    {
        b.line(Polyline{{x,top},{x,bot}},3,true);
        for(double edge:{top,bot}) b.line(Polyline{{x-(s.on_ground?60:79),edge},{x+20,edge}},3,true);
        for(int v=std::max(30,int(ias/10)*10-40);v<=ias+43;v+=10) {
            double tick=pos(v);
            if(!inside(tick) || (shortTape && std::abs(tick-spdMid)<26)) continue;
            b.line(Polyline{{x-8,tick},{x,tick}},3,true);
            const bool v1Top=s.on_ground && p.takeoff && std::isfinite(p.v1) && pos(p.v1)<top+4 && std::abs(tick-(top+22))<22;
            if(v%20==0 && !v1Top)
                b.text(x-19,std::clamp(tick,top+14,bot-14)+9,digits(v,L"%03.0f"),26,hud::kEnd,true);
        }
        if(!shortTape) b.line(Polyline{{x-88,spdMid},{x-77,spdMid}},3,true);
        if(shortTape) {
            box(b,x-43,spdMid,28,16);
            b.text(x-43,spdMid+9,digits(ias,L"%03.0f"),27,hud::kMid,true);
        }
        b.line(Polyline{{x-(shortTape?15:23),spdMid},{x+8,spdMid}},3,true);
        b.line(Polyline{{x+8,spdMid},{x+19,spdMid-5.5},{x+19,spdMid+5.5}},3,true,true);
        if(trend!=0) {
            double tip=std::clamp(pos(std::max(30.,ias+trend)),top,bot);
            double base=tip+std::copysign(std::min(13.,std::abs(tip-spdMid)),trend);
            if(shortTape) {
                b.line(Polyline{{x-8,spdMid},{x-8,tip}},2.5,true);
                b.line(Polyline{{x-12.5,base},{x-8,tip},{x-3.5,base}},2.5,true);
            } else if(s.on_ground) {
                b.line(Polyline{{x-11,spdMid},{x-11,tip}},2.5,true);
                b.line(Polyline{{x-17,base},{x-11,tip},{x-5,base}},2.5,true);
            } else {
                b.line(Polyline{{x-15,spdMid},{x-15,base}},3,true);
                b.fill({{x-15,tip},{x-20,base},{x-10,base}},true);
            }
        }
        if(!reduced && s.mach>.5) b.text(x,tapeMid+fullSpan+83,digits(s.mach,L"%.3f").substr(1),26,hud::kMid,true);
    }
    double target=targetSpeed(f),y=pos(target);
    // CSN 13253 fig 005 / 13256 fig 006: hollow V2 box in Taxi, plain text above tape in Takeoff.
    const bool groundTO=s.on_ground && p.takeoff && !f.xwind;
    if(groundTO && std::isfinite(p.v2) && y<top+4) {
        if(f.phase==Phase::Taxi) box(b,x-6,top-15,24,15);
        b.text(x-6,top-6,digits(target),24,hud::kMid,true);
    } else if(inside(y)) {
        Polyline triangle{{x,y},{x+19,y-10},{x+19,y+10}};
        if(p.managed) b.fill(triangle,true); else b.line(triangle,3,true,true);
    } else if(std::isfinite(target))
        b.text(x,y<spdMid?top-9:bot+30,digits(target),26,hud::kMid,true);
    const bool desMode=f.fma[0].find(L"DES")!=std::wstring::npos && f.fma[0].find(L"OP DES")==std::wstring::npos;
    if(!reduced && !s.on_ground && p.managed && desMode &&
       p.econMin<target && target<p.econMax)
        for(double speed:{p.econMin,p.econMax}) if(inside(pos(speed)))
            for(double d:{-3.5,3.5}) b.line(Polyline{{x+3,pos(speed)+d},{x+20,pos(speed)+d}},3.2,true);
    if(!reduced && !s.on_ground && f.fmsApproach && !f.goAround && !f.xwind && std::isfinite(s.gs_kt))
        b.text(207,mid-42,L"GS "+digits(s.gs_kt),24,hud::kStart,true);
    if(f.phase==Phase::Rollout || f.phase==Phase::Rejected) return; // No airborne limits or stale takeoff flags.
    if(!s.on_ground && airTime>=10 && !p.stallMode && pos(p.vls)<bot) {
        double start=std::max(top,pos(p.vls));
        box(b,x+6,(bot+start)/2,5,(bot-start)/2);
        if(pos(p.prot)<bot) speedBand(b,x+6,std::max(top,pos(p.prot)),bot,false);
        if(pos(p.alpha)<bot) b.line(Polyline{{x+6,std::max(top,pos(p.alpha))},{x+6,bot}},9,true);
    }
    if(p.stallMode && airTime>=5 && pos(p.stall)<bot)
        speedBand(b,x+6,std::max(top,pos(p.stall)),bot,false);
    if(pos(p.vmax)>top)
        speedBand(b,x+6,top,std::min(bot,pos(p.vmax)),true);
    if(inside(pos(p.vmo+6))) {
        double limit=pos(p.vmo+6);
        for(double d:{-3.,3.}) b.line(Polyline{{x+1,limit+d},{x+18,limit+d}},3,true);
    }
    if(s.on_ground && p.takeoff && std::isfinite(p.v1) && pos(p.v1)<bot) {
        y=pos(p.v1);
        if(y<top+4)
            b.text(x-19,top+22,digits(p.v1),24,hud::kEnd,true);
        else {
            b.line(Polyline{{x-5,y},{x+15,y}},3,true);
            b.text(x+18,std::clamp(y,top+15,bot-13)+8,L"1",24,hud::kStart,true);
        }
    }
    if((p.takeoff||f.goAround)&&inside(pos(p.vr))) ring(b,x,pos(p.vr),7.5);
    if(p.flap==0 && inside(pos(p.gd))) ring(b,x,pos(p.gd),7.5);
    if(p.flap>.1 && p.flap<.9) {
        bool slat=p.flap<.4;
        y=pos(slat?p.vs:p.vf);
        if(inside(y)) {
            b.line(Polyline{{x,y},{x+12,y}},3,true);
            b.text(x+16,y+8,slat?L"S":L"F",24,hud::kStart,true);
        }
    }
    if(p.flap<.9 && s.ind_alt_ft<15000 && inside(pos(p.vfe)))
        for(double d:{-4.,4.}) b.line(Polyline{{x+3,pos(p.vfe)+d},{x+25,pos(p.vfe)+d}},3,true);
}
// The convex glass clips the texture after rendering. Intersect its vertical
// sections at both outer arms, allowing for stroke width and a small inset.
inline double energyY(const Polyline& rim,double x,double requested) {
    double top=164, bottom=974;
    for(double edge:{x-74,x+74}) {
        double low=1024, high=0;
        for(size_t i=0;i<rim.size();++i) {
            auto a=rim[i], b=rim[(i+1)%rim.size()];
            if(a.x>b.x) std::swap(a,b);
            if(edge<a.x || edge>b.x || a.x==b.x) continue;
            double y=a.y+(edge-a.x)*(b.y-a.y)/(b.x-a.x);
            low=std::min(low,y);
            high=std::max(high,y);
        }
        if(low<high) {
            top=std::max(top,low+16);
            bottom=std::min(bottom,high-16);
        }
    }
    return top<=bottom?std::clamp(requested,top,bottom):std::clamp(requested,164.,974.);
}

// DSC-34-SURV-70a-20-30 PDF 24-25. Keep the tips just outside the 48-unit wings.
inline void energy(Canvas& b,const Frame& f,const Guidance& g,double x,double y,double rawX,double rawY) {
    const double dy=36.5714*g.energyDegrees(f.s.on_ground);
    const double ey=energyY(f.paneCanvas,x,rawY-dy);
    const bool limited=!f.s.on_ground && std::abs(g.energyRate)>6;
    for(double k:{-1.,1.}) {
        const Vec2 tip{x+k*53,ey};
        if(!limited && x==rawX && ey==rawY-dy) {
            b.line(Polyline{{x+k*69,ey-11},tip,{x+k*69,ey+11}},3,true);
        } else {
            // The renderer's standard 18-unit dash would fill almost an entire arm.
            for(double side:{-1.,1.}) {
                const Vec2 arm{k*16,side*11};
                // Shorter than one dash: use flat caps so the gaps survive downsampling.
                for(double t:{0.,.4,.8})
                    b.line(Polyline{tip+t*arm,tip+(t+.2)*arm},3,true,false,true);
            }
        }
    }
    const double delta=f.s.ias_kt-targetSpeed(f);
    if(f.s.on_ground||!f.p.iasOK||!std::isfinite(delta)||std::abs(delta)<.5) return;
    // CSN 13235 figs 041/043/045: centered on left wing with vertical gap; 6 crisp dashes when >20 kt.
    const double baseY=y-std::copysign(5.,delta);
    const double h=std::clamp(delta,-20.,20.)*3;
    const double x0=x-36, x1=x-28;
    if(std::abs(delta)>20) {
        const double step=h/6.;
        for(int j=0;j<6;++j) {
            const double ya=baseY-j*step, yb=ya-step*.62;
            for(double sx:{x0,x1}) b.line(Polyline{{sx,ya},{sx,yb}},2.8,true);
        }
        b.line(Polyline{{x0,baseY-h},{x1,baseY-h}},2.8,true);
    } else b.line(Polyline{{x0,baseY},{x0,baseY-h},{x1,baseY-h},{x1,baseY}},3,true);
    if(std::abs(delta)>10) {
        double t=baseY-std::copysign(30.,delta);
        b.line(Polyline{{x0,t},{x1,t}},2,true);
    }
}
}

namespace port {
// CSN 13265 figs 006/008 & 24286 fig 016: keep reverser boxes directly above the FPV wings / spoiler blocks.
inline void reverserSymbols(Canvas& b,const Frame& f,double fx,double fy) {
    const double cy=std::max(fy-45.,152.);
    for(int i=0;i<2;++i) {
        using R=Pfd::Reverse;
        auto r=f.p.reversers[i];
        if(r==R::Stowed) continue;
        const double x=fx+(i?29.:-29.);
        if(r==R::Transit) {
            for(double side:{-1.,1.}) for(double start:{-16.,-4.,8.}) {
                b.line(Polyline{{x+start,cy+16*side},{x+start+8,cy+16*side}},2.5,true);
                b.line(Polyline{{x+16*side,cy+start},{x+16*side,cy+start+8}},2.5,true);
            }
        } else {
            box(b,x,cy,16,16);
            if(r==R::Deployed) b.text(x,cy+9,L"R",24,hud::kMid,true);
            else for(double side:{-1.,1.})
                b.line(Polyline{{x-16,cy+side*16},{x+16,cy-side*16}},2.5,true);
        }
    }
}
// CSN 13220 fig 007: solid sideslip trapezoid for beta target (engine failure).
inline void betaTargetSymbol(Canvas& b,const Frame& f,double rollDy) {
    const auto& s=f.s;
    const double cx=640., cy=329.143, dy=rollDy*36.5714;
    const double ang=rad(s.bank_deg), ca=std::cos(ang), sa=std::sin(ang);
    auto rot=[&](double qx,double qy) {
        const double rx=qx-cx, ry=qy-cy;
        return Vec2{cx+rx*ca-ry*sa,cy+rx*sa+ry*ca+dy};
    };
    const double slipK=std::clamp((s.ias_kt-30.)/20.,0.,1.);
    const double slip=std::clamp(s.beta_deg*6.*slipK,-30.,30.);
    b.fill({rot(629+slip,164.85),rot(621+slip,181),rot(659+slip,181.07),rot(651+slip,164.85)},true);
}
// CSN 13223 fig 002: hollow downward V whose bottom apex sits at the compressed-gear tailstrike pitch limit.
inline void tailStrikeIndicator(Canvas& b,const Frame& f,const Guidance& g) {
    if(!g.tailStrikeBright(f.simTime)) return;
    const auto apex=direction(f.s,f.s.hdg_true,a320TailStrikeDeg);
    if(apex.x==-9999 || apex.y<125 || apex.y>1000) return;
    b.set_xform({});
    const double ang=rad(f.s.bank_deg), ca=std::cos(ang), sa=std::sin(ang);
    auto pt=[&](double dx,double dy) {
        return Vec2{apex.x+dx*ca-dy*sa,apex.y+dx*sa+dy*ca};
    };
    b.line(Polyline{pt(18.88,-40),pt(33.564,-40),pt(0,0),pt(-33.564,-40),pt(-18.88,-40),pt(0,-17.5)},3.2,true,true);
}
inline bool rolling(const Frame& f) {
    return f.phase==Phase::Rollout || f.phase==Phase::Rejected;
}
// DSC-34-SURV-70a-20-30, PDF 34. The readout uses true north, the arrow is nose-relative.
inline void windIndicator(Canvas& b,const Frame& f) {
    const auto& s=f.s;
    if(f.phase==Phase::Taxi || f.declutter==2 || !f.p.iasOK || !(s.ias_kt>100)) return;
    const double x=landingDisplay(f)?322:s.on_ground?295:362;
    if(!std::isfinite(s.wind_dir) || !std::isfinite(s.wind_kt) || s.wind_kt<0) {
        b.text(x,246,L"---/--",23,hud::kMid,true);
        return;
    }
    double wd=std::fmod(std::round(s.wind_dir)+360.,360.);
    b.text(x,246,digits(wd,L"%03.0f")+L"/"+digits(s.wind_kt),23,hud::kMid,true);
    if(s.wind_kt<=2 || !f.p.hdgOK) return;
    double angle=rad(s.wind_dir-s.hdg_true),dx=-std::sin(angle),dy=std::cos(angle);
    auto pt=[&](double along,double side){return Vec2{x+along*dx-side*dy,275+along*dy+side*dx};};
    b.line(Polyline{pt(-17,0),pt(17,0)},3,true);
    b.fill({pt(17,0),pt(3,-7),pt(3,7)},true);
}
inline void groundSymbols(Canvas& b,const Frame& f,const Guidance& g) {
    if(f.phase==Phase::Taxi) b.text(207,437,L"GS "+digits(f.s.gs_kt),24,hud::kStart,true);
    const bool low=f.phase==Phase::Taxi;
    // Ground negative pitch rungs: 4 segments (outer hook + 3 dashes) matching CSN green renders.
    if(!rolling(f) && !f.taxiReduced && f.p.attOK) {
        for(int pitch : {-5,-10,-15}) {
            for(double side : {-1.,1.}) {
                auto at=[&](double offset) {
                    return direction(f.s,f.s.hdg_true+side*offset,pitch);
                };
                auto outer=at(4.02);
                if(outer.y<130 || outer.y>1000) continue;
                b.line(Polyline{{outer.x,outer.y-11},outer,at(3.75)},3.2,true);
                for(double start:{3.58,3.15,2.72})
                    b.line(Polyline{at(start),at(start-.28)},3.2,true);
                auto label=at(4.24);
                b.text(label.x,label.y+9,digits(pitch),27,side<0?hud::kEnd:hud::kStart,true);
            }
        }
    }
    if(f.taxiReduced) {
        const double y=842.;
        b.line(Polyline{{578,y},{702,y}},3,true);
        b.line(Polyline{{640,y},{640,y-26}},3,true);
    }
    const auto& mode=f.fma[0];
    bool runwayMode=f.phase==Phase::Takeoff && mode.find(L"RWY")!=mode.npos && mode.find(L"RWY TRK")==mode.npos;
    bool rolloutMode=rolling(f) && mode.find(L"ROLL OUT")!=mode.npos;
    if(f.p.attOK && f.p.hdgOK && std::isfinite(f.p.loc) && (runwayMode || rolloutMode)) {
        auto q=direction(f.s,f.s.hdg_true,0);
        b.line(Polyline{{q.x-13,q.y+57},{q.x,q.y+76},{q.x+13,q.y+57}},3,true,true);
        if(f.fd && std::isfinite(f.p.yaw)) {
            double x=q.x+f.p.yaw*180,y=q.y+119;
            Polyline bar{{x-6,y+27},{x-6,y-15},{x,y-28},{x+6,y-15},{x+6,y+27}};
            if(f.p.betaTarget) b.fill(bar,true); else b.line(bar,3,true,true);
        }
    }
    if(!rolling(f)) return;
    b.text(207,437,L"GS "+digits(f.s.gs_kt),24,hud::kStart,true);
    if(g.accel>=0) return;
    // CSN 13243 fig 016 / 13265 fig 006: DECEL below the speed tape at >=80% of selected A/BRK rate.
    // Standard A320 target rates (m/s^2): LOW 1.7, MED 3.0, MAX/RTO ~6.0 (estimated from gs_kt diff).
    const double targetDecel=f.p.brake==1?1.7:f.p.brake==2?3.0:f.p.brake==3?6.0:0.;
    if(targetDecel>0 && -g.accel>=.8*targetDecel) {
        const double target=targetSpeed(f);
        const bool targetBelow=f.p.iasOK && std::isfinite(target) &&
            (tapeMid-(target-std::max(30.,f.s.ias_kt))*4.25)>tapeMid+fullSpan-4;
        b.text(141,tapeMid+fullSpan+(targetBelow?56.:30.),L"DECEL",24,hud::kMid,true);
    }
    double y=tapeMid+std::clamp(-g.accel*42.,0.,210.);
    if(f.p.brake==1 || f.p.brake==2 || f.p.brake==3) {
        const std::wstring label=f.p.brake==1?L"LOW":f.p.brake==2?L"MED":L"MAX";
        box(b,268,y-9,30,16);
        b.text(268,y,label,24,hud::kMid,true);
    }
    b.line(Polyline{{190,tapeMid},{224,tapeMid}},3,true);
    if(y>tapeMid+5.) b.line(Polyline{{207,tapeMid},{207,y},{192,y-19},{207,y},{222,y-19}},3,true);
}
// DSC-34-SURV-70a-20-30, PDF 31 and 33. Signed elevation, not measured FPV.
inline void finalFpaSymbol(Canvas& b,hud::Scene& inverse,const Frame& f,const Guidance& g) {
    const bool proc=procedureCue(f);
    const auto mode=landingMode(f);
    const bool dashed=!f.ls || flsVertical(mode);
    const double angle=finalFpa(f);
    auto at=[&](double offset){return direction(f.s,f.s.trk_true+offset,angle);};
    // CSN 24508 figs 131-135, 142: 5 crisp dashes on each dashed wing; tighter gap to LS/angle labels.
    const double inner=proc?1.:2.05, outer=proc?5.5:4.6;
    auto left=at(-outer), right=at(outer);
    if(left.x==-9999 || right.x==-9999) return;
    // Only the short touchdown ticks may straddle a runway edge. Trim the
    // longer FPA strokes against the projected outline on wide/offset finals.
    Polyline pavement;
    if(f.ls && f.geometry) {
        const auto& r=f.geometry->runway;
        const auto& s=f.s;
        const auto eye=aircraft_rotation(s)*Vec3{s.cam_eye_x,s.cam_eye_y,s.cam_eye_z};
        const double a=rad(r.hdg);
        const auto c=f.geometry->centre;
        for(auto sign:Polyline{{-1,-1},{1,-1},{1,1},{-1,1}}) {
            const double d=sign.y*r.length*.5,w=sign.x*r.width*.5;
            double east=c.x-eye.x+d*std::sin(a)+w*std::cos(a);
            double north=c.y-eye.y+d*std::cos(a)-w*std::sin(a);
            double range=std::hypot(east,north);
            double height=s.alt_ft*.3048+eye.z-r.alt_m+range*range/(2*kEarthRadius);
            auto q=direction(s,deg(std::atan2(east,north)),-deg(std::atan2(height,range)));
            if(q.x==-9999) {pavement.clear(); break;}
            pavement.push_back(q);
        }
    }
    auto segment=[&](Vec2 a,Vec2 c) {
        auto emit=[&](const Polyline& pts) {
            if(pavement.empty()) b.line(pts,2.6,true);
            else for(const auto& part:clip_segments_outside(pts,pavement)) b.line(part,2.6,true);
        };
        if(!dashed) { emit({a,c}); return; }
        constexpr int count=5;
        const Vec2 span=c-a;
        const double step=1./(count-0.38);
        for(int j=0;j<count;++j) {
            const double t0=j*step, t1=std::min(1.,t0+step*.62);
            emit({a+t0*span,a+t1*span});
        }
    };
    segment(left,at(-inner));
    segment(at(inner),right);
    if(f.ls) {
        const double hw=2*25*.31+4;
        box(b,right.x+7+hw,right.y+10-25*.35,hw,25*.58,true);
        inverse.has_main=true; inverse.rgb[1]=0; inverse.outline=0;
        inverse.main.text(right.x+7+hw,right.y+10,L"LS",25,hud::kMid,true);
    } else {
        const bool selected=!proc && f.p.trkFpa && std::isfinite(f.p.selectedFpa);
        const auto label=digits(angle,proc||selected?L"%.1f":L"%.0f")+L"\u00b0";
        if(selected) b.text(right.x+8,right.y+8,label,22,hud::kStart,true);
        else {
            const double hw=label.size()*22*.31+4;
            reverseLabel(b,inverse,right.x+8+hw,right.y+8,label,22);
        }
        if(selected && f.fd && f.simTime<g.fpaUntil) {
            auto q=at(0);ring(b,q.x,q.y,5,true);
        }
    }
}
inline void approach(Canvas& b,const Frame& f,const Guidance& g,const Runway* runway,double runwayTurn) {
    if(!runway || !f.p.attOK || !f.p.hdgOK) return;
    const auto& s=f.s;
    const auto& p=f.p;
    const auto& r=*runway;
    const bool floc=f.ls && landingMode(f)==LandingMode::Floc;
    const bool gls=f.ls && !flsVertical(landingMode(f)) && glsIndicated(f);
    double crs=floc ? (f.flsAnchor?f.flsAnchor->trueCourse+runwayTurn:r.hdg) :
        gls && (p.channel<=0 || !std::isfinite(p.course)) && std::isfinite(f.glsCourse) ? f.glsCourse+runwayTurn :
        f.ls && std::isfinite(p.course)?p.course+s.hdg_true-s.hdg_mag+runwayTurn:r.hdg;
    if(std::abs(wrap180(crs-r.hdg))>15) return;
    auto offset=f.geometry->centre;
    auto eye=aircraft_rotation(s)*Vec3{s.cam_eye_x,s.cam_eye_y,s.cam_eye_z};
    double a=rad(r.hdg),h=s.alt_ft*.3048+eye.z-r.alt_m;
    double along=(offset.x-eye.x)*std::sin(a)+(offset.y-eye.y)*std::cos(a);
    double right=axisRight(offset,eye,r.hdg);
    if(h<=0 || along<=0) return;
    // Radio LOC uses the transmitter. F-LOC stops at the verified final
    // point and must not fall back to an unrelated tuned transmitter.
    auto beam=f.geometry->station;
    if(floc) {
        beam.reset();
        if(f.flsAnchor) beam=f.flsAnchor->position;
    } else if(gls) {
        // GLS has no runway-aligned VHF localizer antenna (earth_nav.dat row 15
        // locates the off-runway GBAS station). Anchor at the approach threshold.
        beam=Vec2{offset.x-.5*r.length*std::sin(a),offset.y-.5*r.length*std::cos(a)};
    }
    const bool hasCourse=floc || std::isfinite(p.course) || (gls && std::isfinite(f.glsCourse));
    if(f.ls && beam && hasCourse && std::isfinite(p.loc) &&
       !(g.excessSince>=0 && f.simTime-g.excessSince>2 && !Guidance::blinkOn(f.simTime-g.excessSince-2))){
        auto station=*beam;
        double farDistance=(station.x-eye.x)*std::sin(rad(crs))+(station.y-eye.y)*std::cos(rad(crs));
        double beamOffset=axisRight(station,eye,crs);
        auto axis=[&](double d) {
            auto range=std::hypot(d,beamOffset);
            return direction(s,crs+deg(std::atan2(beamOffset,d)),-deg(std::atan2(h+range*range/(2*kEarthRadius),range)));
        };
        // FIG-030-01: the LOC extension ends at the approach threshold.
        const double threshold=along-r.length*.5;
        const double stop=floc?farDistance:std::min(farDistance,locThresholdDistance(threshold,beamOffset,crs-r.hdg));
        const double start=std::max(h*2.5,10.);
        if(threshold>0 && stop>start) {
            auto near=axis(start),far=axis(stop);
            // End at the lateral deviation strip; keep the threshold end
            // projected in the aircraft frame even when banking or crabbed.
            const double limit=landingDisplay(f)?798.:832.;
            if(near.y>limit && far.y<limit)
                near=far+((limit-far.y)/(near.y-far.y))*(near-far);
            if(near.x>-5000 && far.x>-5000 && far.y<limit) b.line(Polyline{near,far},2.6,true,false,floc);
        }
    }
    double dist;
    if(f.ls) {
        // CSN 24508 fig 135: a 45 px G/S needle displacement gives a
        // 27 px touchdown displacement. This is a visual gain, not a
        // receiver calibration. Zero deviation always sits on final FPA.
        if(!std::isfinite(p.gs) || !std::isfinite(p.loc) ||
           !Guidance::steadyOrBright(g.gsExcessSince,f.simTime)) return;
        const double descent=-finalFpa(f)+std::clamp(p.gs,-2.,2.)*(54.*.60/36.5714);
        if(!(descent>0)) return;
        dist=h/std::tan(rad(descent));
    } else {
        if(!std::isfinite(f.npaTouchdownM)) return;
        dist=along-r.length*.5+f.npaTouchdownM;
    }
    if(!(dist>0)) return;
    // CSN 24508 / 135. Only the paved part of either sideline can carry
    // a tick. Do not pin an out-of-runway intersection to a false target.
    auto edge=[&](double lateral) {
        if(f.ls && std::abs(lateral)>=dist) return Vec2{-9999,-9999};
        const double forward=f.ls?std::sqrt(dist*dist-lateral*lateral):dist;
        if(std::abs(forward-along)>r.length*.5) return Vec2{-9999,-9999};
        return direction(s,r.hdg+deg(std::atan2(lateral,forward)),
                         -deg(std::atan2(h,std::hypot(forward,lateral))));
    };
    const auto left=edge(right-r.width*.5),rightEdge=edge(right+r.width*.5);
    if(left.x<-5000 || rightEdge.x<-5000) return;
    const auto delta=rightEdge-left;
    const double span=std::hypot(delta.x,delta.y);
    // Both ticks point inward. Preserve a central gap as perspective narrows.
    const double length=std::min(f.ls?22.:16.,.5*(span-6.));
    if(!(length>1.5)) return;
    const auto inward=(1./span)*delta;
    b.line(Polyline{left+1.5*inward,left+length*inward},3,true);
    b.line(Polyline{rightEdge-1.5*inward,rightEdge-length*inward},3,true);
}
inline void nonPrecision(Canvas& b,const Frame& f,const Guidance& g) {
    const auto& p=f.p;
    for(bool vertical:{false,true}) {
        const double dots=vertical?p.vdev:p.ldev;
        const double centre=f.xwind?shortMid:tapeMid;
        auto at=[&](double d,double side){return vertical?Vec2{1000+side,centre+d}:Vec2{640+d,820+side};};
        // CSN 13266 #10, #26: replace invalid L/DEV or V/DEV scale with fault flag (9 s flash then steady).
        if(!std::isfinite(dots)) {
            const double flagAt=vertical?g.vdevAt:g.ldevAt;
            if(flagAt<0 || Guidance::faultBright(flagAt,f.simTime)) {
                if(vertical) {
                    for(int j=0;j<5;++j)
                        b.text(1000,centre-42+23*j,std::wstring(1,L"V/DEV"[j]),22,hud::kMid,true);
                } else {
                    b.text(640,829,L"L/DEV",25,hud::kMid,true);
                }
            }
            continue;
        }
        for(int i:{-2,-1,1,2}) {auto q=at(i*54.,0);ring(b,q.x,q.y,5);}
        b.line(Polyline{at(0,-18),at(0,18)},3,true);
        double d=54*std::clamp(dots,-2.,2.);
        if(std::abs(dots)<=2) {
            auto q=at(d,0);box(b,q.x,q.y,vertical?15:9,vertical?9:15);
        } else {
            double edge=d+std::copysign(9.,d);
            b.line(Polyline{at(d,-15),at(edge,-15),at(edge,15),at(d,15)},3,true);
        }
    }
}
}
