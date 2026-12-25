// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "symbols.hpp"

namespace birdie::hud {
void altitude_frame(Batch&, const Settings&, double);
void altitude_major_digits(Scene&, const Batch&, double, const Settings&, double);
}

namespace port {
// Keep the original phase even when a draw callback arrives slightly late.
// Never queue a burst of catch-up renders after a pause.
struct RenderCadence {
    double next=-1;
    bool peek(double now) const {
        return !(now+.001<next);
    }
    bool due(double now) {
        constexpr double period=1./60;
        if(now+.001<next) return false;
        next=(now-next>=period ? now : next)+period;
        return true;
    }
};

// Keep each ToLiss pair coherent across a brief read failure. Explicit
// invalidity, a time discontinuity or a sustained loss clears the pair.
struct PfdPair {
    double a=0,b=0,seen=-1;
    void sample(double& x,double& y,double now,bool enabled,double tau=0) {
        const double dt=now-seen;
        if(!enabled || dt<0 || dt>.15) seen=-1;
        if(enabled && std::isfinite(x) && std::isfinite(y)) {
            auto track=[&](double old,double value) {
                if(seen<0 || tau==0) return value;
                // Filter small angular noise, but shorten lag during manoeuvres.
                const double gain=1+std::min(12.,std::abs(value-old)/.12);
                return old+(value-old)*(-std::expm1(-dt*gain/tau));
            };
            a=track(a,x); b=track(b,y); seen=now;
        }
        x=seen<0?absent:a; y=seen<0?absent:b;
    }
};
struct TolissInputs {
    PfdPair attitude,vector,orders,vertical;
    double lastSim=-1;
    void update(Frame& f) {
        if(!f.toliss || f.simTime<lastSim || f.simTime-lastSim>1) *this={};
        if(!f.toliss) return;
        lastSim=f.simTime;
        auto& p=f.p;
        attitude.sample(p.pitch,p.bank,f.time,p.attOK,.085);
        p.attOK=p.attOK && std::isfinite(p.pitch);
        vector.sample(p.drift,p.fpa,f.time,p.attOK && p.hdgOK && !f.s.on_ground,.12);
        orders.sample(p.fdPitch,p.fdRoll,f.time,p.attOK && f.fd && !f.s.on_ground);
        double vs=p.vertical;
        vertical.sample(p.vertical,vs,f.time,p.altOK);
        // Never leave XP motion in the display state when a channel expires.
        f.s.pitch_deg=f.s.bank_deg=f.s.vy_fps=0;
    }
};

// Pfd::read has already checked the dataref ranges. Never use disagreement
// with the simulator as a validity test for a captain-side indication.
inline unsigned applyPfd(Frame& f) {
    unsigned sources=0;
    const auto& p=f.p;
    if(p.attOK && std::isfinite(p.pitch)) { f.s.pitch_deg=-p.pitch; sources|=1; }
    if(p.attOK && std::isfinite(p.bank)) { f.s.bank_deg=-p.bank; sources|=2; }
    if(p.altOK && std::isfinite(p.vertical)) { f.s.vy_fps=p.vertical/60; sources|=4; }
    if(p.altOK && std::isfinite(p.captAlt)) f.s.ind_alt_ft=p.captAlt;
    if(p.iasOK && std::isfinite(p.captIas)) f.s.ias_kt=p.captIas;
    return sources;
}

inline OptVec2 pfdVector(const Frame& f) {
    const auto& p=f.p;
    if(f.s.on_ground || !p.attOK || !p.hdgOK || !std::isfinite(p.drift) || !std::isfinite(p.fpa))
        return {};
    auto v=direction(f.s,f.s.hdg_true+p.drift,p.fpa);
    if(v.x==-9999 && v.y==-9999) return {};
    return v;
}

// DSC-34-SURV-70a-20-30 p.18. Limit in the aircraft plane before applying head rotation.
inline void vectorSymbol(hud::Batch& batch, const Frame& frame, const Model& model,const Guidance& guidance,unsigned& sources) {
    // Stationary track is undefined. Blend from the nose on the horizon
    // to measured track without changing the speed used for acceleration.
    const auto& s=frame.s;
    auto q=direction(s,s.hdg_true,0);
    double u=q.x,w=q.y;
    if(auto v=pfdVector(frame)) {
        u=v->x; w=v->y;
        sources|=8;
    } else if(frame.toliss && !s.on_ground) {
        return;
    } else if(!s.on_ground || s.gs_kt>2) {
        if(!model.velocity() || norm_xy(*model.velocity())<=1) {
            if(!s.on_ground) return;
        } else {
            auto v=aircraft_rotation(s).tmul(*model.velocity());
            if(v.z<=0) return;
            constexpr double focal=36.5714*180/kPi;
            const double k=s.on_ground?std::clamp((s.gs_kt-2.)/3.,0.,1.):1.;
            u+=k*(640+focal*v.x/v.z-u);
            w+=k*(329.143-focal*v.y/v.z-w);
        }
    }
    double x = std::clamp(u, 255., frame.ls?895.:990.), y = std::clamp(w, 164., 974.);
    batch.set_xform({});
    if(!rolling(frame)) energy(batch,frame,guidance,x,y,u,w);
    director(batch,frame,guidance,u,w);
    // CSN 13256: during takeoff roll, show FPV only when FD is ON (always shown airborne).
    const bool showFpv=!(s.on_ground && frame.phase==Phase::Takeoff && !frame.fd);
    const double ra=frame.s.radio_alt_ft;
    const bool showRa=!frame.s.on_ground && ra>=0 && ra<2500;
    const bool showDh=showRa && Guidance::visibleSince(guidance.dhAt,frame.simTime);
    const double base=std::min(y+(landingDisplay(frame)?80.:91.),978.);
    if (showRa) {
        int step=ra>=50?10:ra>=10?5:1;
        const bool bold=frame.dh>0 && ra<frame.dh+100;
        double size=ra>400?24:bold?34:29;
        auto value=std::to_wstring(std::lround(ra/step)*step);
        batch.text(x,base,value,size,hud::kMid,true);
        if (bold) batch.text(x+1.5,base,value,size,hud::kMid,true);
        if (showDh)
            batch.text(x,base+34,L"DH",28,hud::kMid,true);
    }
    // CSN 13220: show beta target cue below FPV when active in normal/D1 (text wording inferred).
    if(!frame.s.on_ground && frame.declutter!=2 && frame.p.betaTarget) {
        const double by=std::min(base+(showDh?64.:showRa?34.:0.),978.);
        batch.text(x,by,L"BETA TARGET",19,hud::kMid,true);
    }
    bool clipped = x != u || y != w;
    auto stroke = [&](Polyline points, bool close = false) {
        if (!clipped) {
            batch.line(points, 3.5, true, close);
            return;
        }
        // Short segments remain distinct even when the HUD is zoomed out.
        if (close) points.push_back(points.front());
        double distance = 0;
        for (size_t i = 1; i < points.size(); ++i) {
            auto a = points[i-1], d = points[i] - a;
            double len = std::hypot(d.x, d.y);
            for (double dash = -std::fmod(distance, 12.); dash < len; dash += 12.) {
                double begin = std::max(0., dash), end = std::min(len, dash+7);
                if (end > begin)
                    batch.line(Polyline{a + (begin/len)*d, a + (end/len)*d}, 3.5, true);
            }
            distance += len;
        }
    };
    if(showFpv) {
        constexpr double r = 16;
        if (frame.ap) stroke({{x-r,y},{x,y-r},{x+r,y},{x,y+r}}, true);
        else {
            Polyline circle;
            for (int i=0; i<32; ++i) circle.push_back({x+r*std::cos(i*kPi/16),y+r*std::sin(i*kPi/16)});
            stroke(circle,true);
        }
        stroke({{x-r,y},{x-48,y}});
        stroke({{x+r,y},{x+48,y}});
        stroke({{x,y-r},{x,y-32}});
    }
    // FCOM PDF 23, 53. Both stems start on the FPV wings, inside the delta bar.
    if(rolling(frame) && frame.p.spoilers)
        for(double side:{-1.,1.}) box(batch,x+side*37,y-14,10,10,true);
    if(rolling(frame)) reverserSymbols(batch,frame,x,y);
    if (guidance.pulse) {
        for (double ax:{x-26.,x+26.}) {
            batch.line(Polyline{{ax,y},{ax,y-15}},3.5,true);
            batch.fill({{ax,y-26},{ax-6.5,y-14},{ax+6.5,y-14}},true);
        }
    }
}

struct Hud {
    ApproachStabilizer runwayMotion;
    TolissInputs inputs;
    unsigned sources=0;
    bool trendVisible=false;
    Settings settings;
    Model model{settings};
    render::D2DRenderer renderer;
    Guidance guidance;
    int lastCmdW=0, lastCmdH=0;
    std::wstring lastCmdText;
    std::vector<long long> lastQuantCmds;
    std::vector<long long> scratchQuantCmds;
    Hud() {
        // Keep a faint contrast edge over bright scenery. The text halo
        // composites four times, so full opacity produces a heavy black rim.
        settings.hud_outline=.32;
        settings.text_size=1.04;
        settings.show_bird = false;
        settings.show_flare = false;
        settings.show_runway=true;
        settings.show_glide=false; // Draw the two Airbus segments in the aircraft frame.
        settings.show_tdz=false;
    }
    bool render(Frame f, std::vector<uint8_t>& pixels,
                render::D2DRenderer::DirtyBox* dirty=nullptr, bool* unchanged=nullptr) {
        inputs.update(f);
        sources=applyPfd(f);
        guidance.update(f);
        auto rw=f.geometry?&f.geometry->runway:nullptr;
        if(f.declutter==2) f.xwind=false;
        // Use Birdie's altitude drum and VS together. Its stock X-WIND
        // transform suppresses VS and displaces the drum horizontally.
        settings.xwind_mode=false;
        settings.alt_dy=f.xwind?(shortMid-tapeMid)/36.5714:0.;
        settings.alt_len=f.xwind?altHalf/fullSpan:1.;
        bool roll=rolling(f), reduced=f.declutter==2, ground=f.s.on_ground;
        bool normal=!reduced&&!f.taxiReduced;
        const bool enroute=f.phase==Phase::Flight && !ground && !f.fmsApproach && !f.gear;
        const bool compact=enroute || landingDisplay(f);
        settings.line_w=compact?.88:ground?.94:1.;
        settings.roll_dy=compact?.4:0.;
        settings.hud_outline=ground?.26:.32;
        // Use the unified CSN speed tape across all ground phases including rejected takeoff.
        settings.show_speed=false;
        settings.show_gs=false; // Ground speed and wind have independent phase rules.
        settings.show_alt=normal && !roll && f.p.altOK;
        settings.sty_alt="airbus";
        settings.sty_roll=f.p.betaTarget?"airbus_beta":"airbus";
        settings.show_roll=normal && !ground && f.p.attOK;
        settings.show_vs=normal && !ground && f.p.altOK && (!f.toliss || (sources&4));
        const bool tailStrike=tailStrikeVisible(f);
        settings.show_hdg=!reduced && f.p.hdgOK && f.p.attOK;
        // CSN 13220 / 13223 / 13261: show aircraft reference airborne (normal),
        // during ground takeoff, and in D2 when the tailstrike indicator appears.
        settings.show_att=(normal && (!ground || f.phase==Phase::Takeoff) && f.p.attOK) ||
                          (reduced && tailStrike && f.p.attOK);
        const bool horizon=f.p.attOK && std::abs(f.s.bank_deg)<=71 && f.s.pitch_deg>=-39 && f.s.pitch_deg<=20;
        const bool maskedHorizon=horizon && (normal || (reduced && landingDisplay(f))) && (!ground || f.phase==Phase::Rollout) && f.p.attOK && f.p.iasOK &&
                                 (f.p.altOK || ground) && std::abs(f.s.pitch_deg)<40;
        settings.show_horizon=horizon && !maskedHorizon;
        if(!horizon) settings.show_hdg=false;
        if(maskedHorizon) settings.show_hdg=false;
        settings.sty_ladder=compact?"compact_airbus":"airbus";
        if(f.ls && !ground && f.phase!=Phase::Takeoff) settings.sty_ladder+="_loc";
        settings.show_pitch_minor=false;
        settings.ladder_step_deg=ground||reduced||!f.p.attOK?0:5;
        settings.line_span_deg=6.5;
        settings.line_gap_deg=1.5;
        const bool initialClimb=!ground && f.phase==Phase::Takeoff;
        if(!f.p.attOK || !f.p.hdgOK) rw=nullptr;
        if(f.ls && rw) {
            const bool gls=!flsVertical(landingMode(f)) && glsIndicated(f);
            const double course=landingMode(f)==LandingMode::Floc ?
                (f.flsAnchor?f.flsAnchor->trueCourse:absent) :
                gls && (f.p.channel<=0 || !std::isfinite(f.p.course)) && std::isfinite(f.glsCourse) ? f.glsCourse :
                f.p.course+f.s.hdg_true-f.s.hdg_mag;
            if(std::isfinite(course) && std::abs(wrap180(course-rw->hdg))>15) rw=nullptr;
        }
        const double runwayTurn=runwayMotion.update(f,rw);
        model.update(f.s, f.time);
        // The port draws RA below its own FPV. Suppress the stock side readout and overlapping threshold label.
        auto display=f.s;
        display.radio_alt_ft=-1;
        display.baro_mb=0;
        Runway outline;
        if (rw) {
            outline=*rw; outline.name.clear();
            // Adapt XP metres to Birdie's geodetic interface at a neutral origin.
            // Its inverse ENU conversion then preserves the projected offsets.
            display.lat=display.lon=0;
            auto ll=offset_latlon(0,0,f.geometry->centre.x,f.geometry->centre.y);
            outline.lat=ll.x; outline.lon=ll.y;
        }
        auto scene = hud::build_scene(model, display, f.width, f.height, f.ox, f.oy, settings, rw?&outline:nullptr, {}, f.time);
        if (!scene.clip) return false;
        // Keep the moving ladder out of the three fixed FMA rows.
        scene.glow=0;
        if (!f.glass.empty()) scene.border=std::make_pair(f.glass,0.);
        hud::Scene labels;
        labels.has_main=true;
        labels.outline=scene.outline;
        labels.clip=scene.clip;
        labels.border=scene.border;
        const double focal=.5*f.height/std::tan(rad(f.s.cam_vfov)*.5);
        labels.main=hud::Batch(scene.main.homography(),focal*rad(1.)/36.5714);
        labels.main.set_finish(settings.line_w,settings.text_size);
        hud::Scene frame, majorDrum;
        if(settings.show_alt) {
            frame=labels;
            hud::altitude_frame(frame.main,settings,display.ind_alt_ft);
            majorDrum.has_main=true;
            majorDrum.outline=scene.outline;
            majorDrum.clip=scene.clip;
            majorDrum.border=scene.border;
            hud::altitude_major_digits(majorDrum,labels.main,focal*rad(1.)/36.5714,settings,display.ind_alt_ft);
        }
        hud::Scene bugFill;
        bugFill.outline=0;
        bugFill.main=labels.main;
        hud::Scene inverse;
        inverse.main=labels.main;
        auto& b=labels.main;
        windIndicator(b,f);
        if(f.p.attOK && !ground && (f.s.pitch_deg < -34 || f.s.pitch_deg>20)) {
            double sign=f.s.pitch_deg<0?1.:-1.;
            b.line(Polyline{{480,500-90*sign},{640,500+90*sign},{800,500-90*sign}},8,true);
        }
        const bool minimumVisible=settings.show_alt && Guidance::visibleSince(guidance.minimumAt,f.simTime);
        if(minimumVisible) {
            const double altMid=f.xwind?shortMid:tapeMid;
            const double altSpan=f.xwind?altHalf:fullSpan;
            const double altBot=altMid+altSpan;
            const double targetY=altMid-(f.p.altitude-f.s.ind_alt_ft)*.32;
            const bool hasTarget=std::isfinite(f.p.altitude);
            const bool targetBelow=hasTarget && (f.xwind?targetY>altBot:targetY>altBot-17);
            double minY;
            if(f.xwind) {
                minY=shortMid+altHalf+(!f.p.metric && targetBelow?62.:30.);
            } else if(f.p.metric && hasTarget && f.p.altitude<=f.s.ind_alt_ft) {
                minY=tapeMid+fullSpan+164.;
            } else if(!f.p.metric && targetBelow) {
                minY=tapeMid+fullSpan+108.;
            } else {
                minY=tapeMid+fullSpan+30.;
            }
            b.text(1095,minY,L"MINIMUM",24,hud::kMid,true);
        }
        const double trend=std::isfinite(f.p.iasTrend)?f.p.iasTrend*10.
            :std::isfinite(f.iasRateKtsSec)?f.iasRateKtsSec*10.
            :model.filters().trend10();
        trendVisible=f.p.iasOK && speedTrendVisible(trendVisible,trend);
        if(!f.taxiReduced) tapes(b,bugFill,inverse,f,guidance.airTime,settings.show_alt,trendVisible?trend:0.);
        if(reduced && f.p.attOK){
            for(double side:{-1.,1.}) {
                // Leave clearance around RA and the final FPA on approach.
                const double centre=compact?f.s.hdg_true:f.s.trk_true;
                auto at=[&](double a,double el=-5.) {
                    return direction(f.s,centre+side*(a+(compact?0.:1.35)),el);
                };
                auto label=at(3.7);
                if(label.x==-9999) continue;
                for(double a:{2.,2.45,2.9})
                    b.line(Polyline{at(a),at(a+.28)},2.6,true);
                b.line(Polyline{at(3.35),at(3.35,-4.7)},2.6,true);
                b.text(label.x,label.y+8,L"-5",22,hud::kMid,true);
            }
        }
        if(guidance.flag(0,f.simTime)) b.text(640,370,L"ATT",34,hud::kMid,true);
        if(guidance.flag(1,f.simTime)) b.text(640,875,L"HDG",29,hud::kMid,true);
        if(guidance.flag(2,f.simTime)) b.text(126,520,L"SPD",32,hud::kMid,true);
        if(guidance.flag(3,f.simTime) && normal && !roll) b.text(1100,520,L"ALT",32,hud::kMid,true);
        // CSN 13266 #23: Message Zone sits upper-center between roll scale/+5 deg and aircraft reference.
        if(!guidance.message.empty() && Guidance::faultBright(guidance.messageAt,f.simTime)) {
            const double msgSize=guidance.message.size()>12?24.:30.;
            b.text(640,296,guidance.message,msgSize,hud::kMid,true);
        }
        if(f.p.npa && !ground && !initialClimb && !reduced && !f.ls) nonPrecision(b,f,guidance);
        if(!ground && !initialClimb && !reduced && !f.ls) {
            if(guidance.reminderAt>=0) {
                if(Guidance::visibleSince(guidance.reminderAt,f.simTime))
                    b.text(64,812,L"LS",25,hud::kStart,true);
            } else vorInfo(b,f.p.vor);
        }
        if(ground) groundSymbols(b,f,guidance);
        if(!reduced && !initialClimb && (f.ls || (ground && std::isfinite(f.p.loc))))
            landingScale(b,f,guidance,ground);
        if(showFinalFpa(f,guidance)) finalFpaSymbol(b,inverse,f,guidance);
        approach(b,f,guidance,rw,runwayTurn);
        annunciations(labels.main,inverse,f,guidance);
        if (f.declutter!=2) {
            auto& b=scene.main;
            b.set_xform({});
            scene.clip=Polyline{b.map(0,130),b.map(1280,130),b.map(1280,1024),b.map(0,1024)};
        }
        if(maskedHorizon) {
            scene.main.set_xform({});
            flightHorizon(scene.main,f);
        }
        if(!ground && !reduced && horizon && f.p.hdgOK) headingReferences(scene.main,f);
        if(tailStrike) tailStrikeIndicator(scene.main,f,guidance);
        if(f.p.attOK && f.p.hdgOK) vectorSymbol(scene.main, f, model,guidance,sources);
        auto commands=hud::commands(scene,f.brightness);
        if(frame.has_main) {
            frame.clip=scene.clip;
            const double opacity=guidance.altitudeFrameBright(f.simTime)?1.:.35;
            hud::append_commands(commands,frame,f.brightness*opacity);
        }
        if(majorDrum.drum)
            hud::append_commands(commands,majorDrum,f.brightness);
        if(bugFill.has_main) {
            bugFill.clip=labels.clip;
            bugFill.border=labels.border;
            hud::append_commands(commands,bugFill,f.brightness*.62);
        }
        hud::append_commands(commands,labels,f.brightness);
        if(inverse.has_main) {
            inverse.clip=labels.clip;
            inverse.border=labels.border;
            hud::append_commands(commands,inverse,f.brightness);
        }
        if(unchanged) {
            scratchQuantCmds.resize(commands.cmds.size());
            for(size_t i=0;i<commands.cmds.size();++i) {
                const double v=commands.cmds[i];
                scratchQuantCmds[i]=std::isfinite(v)?std::llround(v*1024.):0LL;
            }
            if(f.width==lastCmdW && f.height==lastCmdH &&
               commands.text==lastCmdText && scratchQuantCmds==lastQuantCmds) {
                *unchanged=true;
                return true;
            }
            *unchanged=false;
            lastCmdW=f.width;
            lastCmdH=f.height;
            lastCmdText=commands.text;
            lastQuantCmds=scratchQuantCmds;
        }
        return renderer.render_to_memory(commands, f.width, f.height, pixels, dirty);
    }
};
}


