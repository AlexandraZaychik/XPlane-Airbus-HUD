// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "pfd.hpp"
#include "mcdu.hpp"
#include "core/geo.h"
#include "render/d2d.h"
#include <algorithm>
#include <fstream>
#include <filesystem>
#include <sstream>

namespace port {
using namespace birdie;
enum class Phase { Taxi, Takeoff, Flight, Flare, Rollout, Rejected };
struct Localizer {
    double lat,lon;
};
struct ApproachGeometry {
    Runway runway;
    Vec2 centre;
    OptVec2 station;
};
struct FlsAnchor {
    Vec2 position; // metres east/north of aircraft
    double trueCourse;
    bool endpoint;
};
struct Frame {
    std::optional<FlsAnchor> flsAnchor;
    Phase phase=Phase::Flight;
    bool taxiReduced=false, toliss=false;
    SimState s;
    Pfd p;
    double time=0, simTime=0, ox=0, oy=0, brightness=1;
    double iasRateKtsSec=absent;
    int width=0, height=0, declutter=0;
    bool ap=false, fd=false, xwind=false, gear=false, ls=false, gps=false;
    bool fmsApproach=false;
    double npaTouchdownM=absent;
    double procedureFpa=absent;
    bool ndObserved=false;
    bool ndIls=false;
    bool ndGls=false;
    std::wstring glsIdent;
    int glsChannel=0;
    double glsCourse=absent;
    std::string procedure,fasId,flsId;
    bool goAround=false, autoland=false;
    double pitchOrder=absent, bankOrder=absent, dh=0, mda=0;
    std::string airport, runway;
    std::optional<ApproachGeometry> geometry;
    std::array<std::wstring,3> fma{};
    std::wstring armed;
    bool athrArmed=false;
    Polyline glass;
    Polyline paneCanvas; // Combiner rim in unscaled HUD coordinates, before texture projection.
};

// FCOM 70a-20-30 p.32. Ordinary NAV/GPSS is not evidence of GPS PRIMARY.
inline void setNpaGuidance(Frame& f,const std::string& active,GpsPrimary primary) {
    const auto final=active.find("FINAL ");
    const auto app=final==active.npos ? active.npos : active.find_first_not_of(' ',final+5);
    const bool finalApp=(app!=active.npos && active.compare(app,3,"APP")==0) ||
                        active.find("F-APP")!=active.npos;
    if(!f.ls && finalApp) f.p.npa=true;
    f.gps=primary==GpsPrimary::Available ||
          (primary==GpsPrimary::Unknown && (finalApp || f.p.npaValid));
    // Both fallback needles come from XP GPS. Its validity flags can lag
    // behind an explicit ToLiss GPS PRIMARY LOST indication.
    if(primary==GpsPrimary::Lost) f.p.ldev=f.p.vdev=absent;
}

template<class Reader>
void readA330Approach(Frame& f,Reader& reader,GpsPrimary primary,bool finalApp) {
    if(f.ls || f.goAround || f.s.on_ground || !f.fmsApproach) return;
    const bool approach=readNum<"sim/cockpit2/radios/indicators/ian_mode">(reader,absent)==2 &&
                        readNum<"sim/cockpit/radios/gps_cdi_sensitivity">(reader,absent)>=5;
    if(!finalApp && !approach) return;
    char fasBuf[96];
    f.fasId=std::string(trimView(readText<"sim/cockpit2/radios/indicators/fas_id">(reader,fasBuf)));
    f.p.npa=true;
    f.p.npaValid=readNum<"sim/cockpit/radios/gps_fromto">(reader,absent)==1 && primary!=GpsPrimary::Lost;
    if(f.p.npaValid) {
        f.p.ldev=checked(readNum<"sim/cockpit2/radios/indicators/gps_hdef_dots_pilot">(reader,absent),-10,10);
        if(readNum<"sim/cockpit/radios/gps_has_glideslope">(reader,absent)==1)
            f.p.vdev=checked(readNum<"sim/cockpit/radios/gps_vdef_dot">(reader,absent),-10,10);
    }
    setNpaGuidance(f,finalApp?"FINAL APP":"",primary);
}

// DSC-34-SURV-70a-20-50, PDF 45-47. ToLiss can split MAN and TOGA/FLX
// over two rows. SRS and RWY are guidance modes, not thrust selections.
inline bool takeoffThrust(const Frame& f) {
    auto thrust=[](const std::wstring& row) {
        return row.find(L"TOGA")!=row.npos || row.find(L"FLX")!=row.npos ||
               row.find(L"FLEX")!=row.npos;
    };
    return thrust(f.fma[0]) || (f.fma[0].find(L"MAN")!=std::wstring::npos &&
                               thrust(f.fma[1].substr(0,9)));
}

// Persistent on XP thread so button cycles use the actual available modes.
struct PhaseLogic {
    Phase phase=Phase::Taxi;
    double last=-1;
    void apply(Frame& f,int& selection) {
        const auto& s=f.s;
        if(f.simTime<last) {phase=Phase::Taxi;last=-1;selection=0;}
        auto prev=phase;
        const auto& m=f.fma[0];
        auto has=[&](const wchar_t* token){return m.find(token)!=m.npos;};
        bool power=takeoffThrust(f);
        if(s.on_ground) {
            if(last>=0 && (prev==Phase::Flight||prev==Phase::Flare)) phase=Phase::Rollout;
            else if(prev==Phase::Takeoff && !power && s.gs_kt>20 && !has(L"RWY TRK") && !has(L"SRS"))
                phase=Phase::Rejected;
            else if(prev==Phase::Takeoff && (has(L"SRS") || has(L"RWY TRK"))) phase=Phase::Takeoff;
            else if(power && prev!=Phase::Rejected) phase=Phase::Takeoff;
            else if(s.gs_kt<30) phase=Phase::Taxi;
            // PDF 45-46: speed and preselected V-speeds alone do not activate takeoff.
            else if(prev==Phase::Taxi && has(L"ROLL OUT")) phase=Phase::Rollout;
        } else if(prev==Phase::Takeoff && s.radio_alt_ft<=50) phase=Phase::Takeoff;
        else phase=(!f.goAround && f.gear && s.radio_alt_ft>=0 && s.radio_alt_ft<=30 &&
                    (s.vs_fpm<0 || prev==Phase::Flare))?Phase::Flare:Phase::Flight;
        if(prev!=phase && (s.on_ground||prev==Phase::Taxi)) selection=0;
        if(phase==Phase::Taxi) {if(selection>1) selection=0;}
        else if(phase!=Phase::Flight && phase!=Phase::Flare) selection=0;
        f.phase=phase;
        f.taxiReduced=phase==Phase::Taxi && selection==1;
        f.declutter=f.taxiReduced?0:selection;
        f.xwind=f.xwind && !s.on_ground && phase!=Phase::Takeoff && f.declutter!=2;
        last=f.simTime;
    }
};
inline bool landingDisplay(const Frame& f) {
    return f.phase==Phase::Rollout || f.phase==Phase::Flare ||
           (f.phase==Phase::Flight && !f.goAround && (f.fmsApproach || f.gear));
}
// CSN 13223 / 13256 / 13264 / 13261: compressed MLG tailstrike pitch limit for A320/A320neo (11.7 deg).
// Do not apply this geometry to A330 profiles.
constexpr double a320TailStrikeDeg=11.7;
inline bool tailStrikeVisible(const Frame& f) {
    if(!f.toliss || !f.p.attOK) return false;
    if(f.s.on_ground) return f.phase==Phase::Takeoff;
    if(f.goAround || !f.gear) return false;
    const bool landing=f.phase==Phase::Flare ||
        (f.phase==Phase::Flight && f.s.radio_alt_ft>=0 && f.s.radio_alt_ft<400);
    if(!landing) return false;
    return f.declutter!=2 || (a320TailStrikeDeg+f.s.pitch_deg)<2.0;
}
struct DirectorAxis {
    double older=0,previous=0,value=0;
    void update(double sample,double dt) {
        if(dt<0 || dt>.25) { older=previous=value=sample; return; }
        if(dt==0) return;
        // A single bad FD target must not pull the circle across the pane.
        const double median=std::clamp(sample,std::min(older,previous),std::max(older,previous));
        older=previous;
        previous=sample;
        value+=(median-value)*(-std::expm1(-dt/.055));
    }
};

inline bool flsGuidance(const Frame& f) {
    auto fls=[](const std::wstring& row) {
        return row.find(L"F-LOC")!=row.npos || row.find(L"F-G/S")!=row.npos || row.find(L"FLS")!=row.npos;
    };
    return fls(f.armed) || std::any_of(f.fma.begin(),f.fma.end(),fls);
}
// The captain can display FLS while the FMA still reads DES / NAV.
// FLS1ID identifies a target, not an APPR engagement or a validity bit.
inline bool isRunwayTargetId(std::string_view s) {
    if(s.size()!=6 && s.size()!=7) return false;
    for(size_t i=0;i<4;++i) if(s[i]<'A' || s[i]>'Z') return false;
    if(s[4]<'0' || s[4]>'9' || s[5]<'0' || s[5]>'9') return false;
    const int rwy=(s[4]-'0')*10+(s[5]-'0');
    if(rwy<1 || rwy>36) return false;
    return s.size()==6 || s[6]=='L' || s[6]=='C' || s[6]=='R';
}
inline bool flsIndicated(const Frame& f) {
    if(flsGuidance(f)) return true;
    if(!f.toliss || !f.ls || f.p.npa || f.goAround || f.ndIls || f.ndGls ||
       f.procedure.starts_with("I") || f.procedure.starts_with("J") || f.flsId.size()<6) return false;
    if(!f.airport.empty() && !f.flsId.starts_with(f.airport)) return false;
    if(!f.runway.empty() && f.flsId.substr(4)!=f.runway) return false;
    if(f.procedure.empty() && !f.p.ident.empty()) return false;
    return isRunwayTargetId(f.flsId);
}
// CSN 24508 figures 121-124. A radio LOC with F-G/S stays single.
enum class LandingMode { Radio, Floc, LocFls, BackCourse, BackCourseFls };
inline LandingMode landingMode(const Frame& f) {
    auto has=[&](const wchar_t* text) {
        for(const auto& row:f.fma) if(row.find(text)!=std::wstring::npos) return true;
        return f.armed.find(text)!=std::wstring::npos;
    };
    const bool fls=flsIndicated(f);
    if(f.procedure.starts_with("I") || f.procedure.starts_with("J")) return LandingMode::Radio;
    if(has(L"B/C") || has(L"LOC BC"))
        return fls?LandingMode::BackCourseFls:LandingMode::BackCourse;
    if(f.procedure.starts_with("L")) return fls?LandingMode::LocFls:LandingMode::Radio;
    if(fls && !f.procedure.empty()) return LandingMode::Floc;
    if(has(L"F-LOC")) return LandingMode::Floc;
    if(fls && has(L"LOC")) return LandingMode::LocFls;
    return fls?LandingMode::Floc:LandingMode::Radio;
}
inline bool flsVertical(LandingMode mode) {
    return mode==LandingMode::Floc || mode==LandingMode::LocFls || mode==LandingMode::BackCourseFls;
}
inline bool glsIndicated(const Frame& f) {
    if(f.procedure.starts_with("I") || f.ndIls) return false;
    if(f.procedure.starts_with("J") || f.ndGls) return true;
    auto has=[&](const wchar_t* text) {
        for(const auto& row:f.fma) if(row.find(text)!=std::wstring::npos) return true;
        return f.armed.find(text)!=std::wstring::npos;
    };
    return has(L"GLS") || (f.ls && f.p.channel>0);
}
// With LS off ToLiss multiplexes L/DEV and V/DEV onto the captain
// LOC and GS channels. Apply last so CIFP cannot replace a live needle.
inline void preferCaptainNpa(Frame& f) {
    auto& p=f.p;
    if(!f.toliss || f.ls || !f.gps || !p.npaValid) return;
    if(p.locUnavailable) p.ldev=absent;
    else if(std::isfinite(p.captainLoc)) p.ldev=p.captainLoc;
    if(p.gsUnavailable || !p.altOK || !std::isfinite(f.s.ind_alt_ft)) p.vdev=absent;
    else if(std::isfinite(p.captainGs)) p.vdev=p.captainGs;
}

// Run after ND identity is resolved. A tuned NAV1 ILS cannot supply F-G/S.
inline void selectCaptainVertical(Frame& f) {
    if(!f.toliss) return;
    const bool valid=f.p.altOK && std::isfinite(f.s.ind_alt_ft);
    if(!valid) f.p.vdev=absent;
    if(f.ls && landingMode(f)==LandingMode::Floc) f.p.loc=f.p.captainLoc;
    if(f.ls && flsVertical(landingMode(f)))
        f.p.gs=valid?f.p.captainGs:absent;
}
struct Guidance {
    // Approximate transient mode boxes when the source only publishes text.
    std::wstring landingMode, thrustMode;
    double landingUntil=-1, thrustUntil=-1;
    void landingBoxes(const Frame& f) {
        const auto& row=f.fma[0];
        const bool active=landingDisplay(f);
        auto track=[&](std::wstring& value,double& until,std::wstring next) {
            if(value!=next) {value=next; until=f.simTime+10;}
        };
        track(landingMode,landingUntil,!active?L"":row.find(L"ROLL OUT")!=row.npos?L"ROLL OUT":
              row.find(L"FLARE")!=row.npos?L"FLARE":L"");
        track(thrustMode,thrustUntil,!active?L"":row.find(L"THR IDLE")<8?L"THR IDLE":
              row.find(L"BRK LO")<8?L"BRK LO":row.find(L"BRK MED")<8?L"BRK MED":L"");
    }
    bool airborne=false, ga=false, flare=false;
    double flashUntil=-1, flareAt=-10, last=-1, previousRa=-1;
    enum class Alert { Normal, Pulse, Flash };
    Alert alert=Alert::Normal;
    double alertStarted=0;
    // Start bright on each event. One second on, one second off in simulation time.
    static bool blinkOn(double elapsed) {
        return std::fmod(elapsed+1e-9,2.)<1.;
    }
    static bool steadyOrBright(double start,double now) {
        return start<0 || blinkOn(now-start);
    }
    bool altitudeFrameBright(double time) const {
        return alert==Alert::Normal || blinkOn(time-alertStarted);
    }
    double target=absent, distance=absent;
    std::array<double,4> faultAt{-1,-1,-1,-1};
    bool flag(int i,double t) const {
        return faultAt[i]>=0 && (t-faultAt[i]>=9 || blinkOn(t-faultAt[i]));
    }
    double reminderAt=-1, stationAt=-1, locAt=-1, gsAt=-1, ilsFreqAt=-1;
    double ldevAt=-1, vdevAt=-1, ldevConflictAt=-1, vdevConflictAt=-1;
    double tailStrikeAt=-1;
    double pullUpAt=-1, stallAt=-1, disconnectApAt=-1, windshearAt=-1, wsAheadAt=-1, messageAt=-1;
    std::wstring message;
    std::wstring stationFlag;
    static bool faultBright(double at,double t) {
        return at>=0 && (t-at>=9 || blinkOn(t-at));
    }
    bool tailStrikeBright(double t) const {
        return tailStrikeAt<0 || blinkOn(t-tailStrikeAt);
    }
    void alerts(const Frame& f) {
        const bool ok[]={f.p.attOK,f.p.hdgOK,f.p.iasOK,f.p.altOK};
        for(int i=0;i<4;i++) {
            if(ok[i]) faultAt[i]=-1;
            else if(faultAt[i]<0) faultAt[i]=f.simTime;
        }
        double d=std::abs(f.s.ind_alt_ft-f.p.altitude);
        if(f.s.on_ground || f.gear || !f.p.altOK || !std::isfinite(d)) {
            alert=Alert::Normal; target=distance=absent; return;
        }
        const auto previous=alert;
        if(target!=f.p.altitude || d<=200) alert=Alert::Normal;
        else if(distance<=200 || (distance<=750 && d>750 && alert==Alert::Pulse)) alert=Alert::Flash;
        else if(distance>750 && d<=750) alert=Alert::Pulse;
        if(alert!=previous) alertStarted=f.simTime;
        target=f.p.altitude; distance=d;
    }
    double excessSince=-1, gsExcessSince=-1, locScaleSince=-1, gsScaleSince=-1;
    double lift=-100, airTime=0, previousSpeed=0, accel=0;
    // Zibo HUD-Fix b738.acf: 25 units per kt/s in flight, 26.2 units per degree.
    // Ground gain is separate; keep accel in m/s虏 for the rollout deceleration scale.
    double energyRate=0;
    double energyDegrees(bool ground) const {
        return ground ? energyRate*(134./4.02/26.2)
                      : std::clamp(energyRate,-6.,6.)*(25./26.2);
    }
    bool wasFpa=false;
    double dhAt=-1, minimumAt=-1, fpaUntil=-1, lastFpa=absent;
    static bool visibleSince(double start,double t) {
        return start>=0 && (t-start>=5 || blinkOn(t-start));
    }
    bool pulse=false, showDirector=false;
    DirectorAxis directorRoll,directorPitch;
    double directorTime=-1;
    void update(const Frame& f) {
        const auto& s=f.s;
        double t=f.simTime, ra=s.radio_alt_ft;
        if (t<last || t-last>5) *this=Guidance{};
        const bool descent=!s.on_ground && f.phase!=Phase::Takeoff && !f.goAround;
        auto crossing=[&](bool below,double& at){if(!below) at=-1;else if(at<0) at=t;};
        crossing(descent && f.dh>0 && ra>=0 && ra<=f.dh,dhAt);
        crossing(descent && f.p.altOK && f.mda>0 && s.ind_alt_ft<=f.mda,minimumAt);
        const bool activeFpa=f.fma[0].find(L"FPA")!=std::wstring::npos;
        if(!f.p.trkFpa || !std::isfinite(f.p.selectedFpa)) fpaUntil=-1;
        else if(last>=0 && ((!wasFpa && activeFpa) || !std::isfinite(lastFpa) ||
                            lastFpa!=f.p.selectedFpa)) fpaUntil=t+5;
        wasFpa=activeFpa;
        lastFpa=f.p.selectedFpa;
        const auto mode=port::landingMode(f);
        const bool fls=flsVertical(mode);
        auto hasMode=[&](const wchar_t* token) {
            return f.armed.find(token)!=std::wstring::npos ||
                f.fma[0].find(token)!=std::wstring::npos || f.fma[1].find(token)!=std::wstring::npos;
        };
        const bool gls=!fls && glsIndicated(f);
        const bool ils=f.ndIls || f.procedure.starts_with("I") || hasMode(L"ILS");
        const bool engaged=hasMode(L"G/S") || hasMode(L"LOC") || hasMode(L"LAND") || hasMode(L"APPR");
        crossing(descent && !f.ls && (ils || gls || flsGuidance(f)) && engaged,reminderAt);
        const bool monitor=descent && f.ls;
        crossing(monitor && f.p.locUnavailable,locAt);
        crossing(monitor && f.p.gsUnavailable,gsAt);
        // CSN 13266 #22: show ILS fault flag when frequency is unavailable on an ILS approach.
        crossing(monitor && !fls && !gls && ils && !std::isfinite(f.p.freq),ilsFreqAt);
        // Missing OCR/anchor data alone is not evidence of an MMR failure.
        std::wstring label;
        if(locAt>=0 || gsAt>=0) {
            if(fls) label=mode==LandingMode::Floc?L"FLS":L"LOC/FLS";
            else if(gls) label=L"GLS";
            else if(ils) label=L"ILS";
        } else if(ilsFreqAt>=0) {
            label=L"ILS";
        }
        if(stationFlag!=label) { stationFlag=label; stationAt=label.empty()?-1:t; }
        // CSN 13266 #10, #26 (invalid L/DEV, V/DEV) and #11, #25 (LS pressed with FINAL / non-LS approach).
        const bool npaMonitor=descent && !f.ls && f.p.npa && f.declutter!=2;
        crossing(npaMonitor && !std::isfinite(f.p.ldev),ldevAt);
        crossing(npaMonitor && !std::isfinite(f.p.vdev),vdevAt);
        const bool finalMode=hasMode(L"FINAL");
        const bool nonLsSelected=!f.procedure.empty() && !f.procedure.starts_with("I") &&
                                 !f.procedure.starts_with("J") && !f.procedure.starts_with("L") && !fls;
        const bool lsConflict=descent && f.phase==Phase::Flight && f.fmsApproach && f.ls && f.declutter!=2;
        crossing(lsConflict && finalMode,ldevConflictAt);
        crossing(lsConflict && (finalMode || nonLsSelected),vdevConflictAt);
        // CSN 13223 / 13256 / 13264 / 13261: A320/A320neo MLG compressed tailstrike pitch limit is 11.7 deg.
        const bool tailLimitActive=f.toliss && f.p.attOK &&
            ((s.on_ground && f.phase==Phase::Takeoff) ||
             (!s.on_ground && !f.goAround && f.gear &&
              (f.phase==Phase::Flare || (f.phase==Phase::Flight && ra>=0 && ra<400))));
        crossing(tailLimitActive && (11.7+s.pitch_deg)<1.0,tailStrikeAt);
        alerts(f);
        landingBoxes(f);
        bool air=!s.on_ground;
        crossing(air && f.ls && std::abs(f.p.loc)>2,excessSince);
        crossing(air && f.ls && std::abs(f.p.gs)>2,gsExcessSince);
        auto has=[&](const wchar_t* token){return f.fma[0].find(token)!=std::wstring::npos;};
        const bool cat=ra<=1000 && (has(L"CAT 1")||has(L"CAT1")||has(L"CAT 2")||
                                    has(L"CAT2")||has(L"CAT 3")||has(L"CAT3"));
        const bool land=has(L"LAND")||has(L"FLARE");
        crossing(cat && ra>=15 && (has(L"LOC")||land) && std::abs(f.p.loc)>.25,locScaleSince);
        crossing(cat && ra>=100 && (has(L"G/S")||land) && std::abs(f.p.gs)>.25,gsScaleSince);
        if(air && !airborne && last>=0) lift=t;
        airTime=air?t-lift:0;
        // CSN 13266 #23 (Message Zone, A320 + LR/Calibra A330): documented datarefs / exact FCOM rules.
        const bool pullUpActive=air && f.p.gpwsPullUp;
        const bool wsActive=air && f.p.windshear;
        const bool wsAheadActive=air && f.p.windshearAhead;
        // Alternate/Direct law exposes VSW (stallMode) 5 s after liftoff; XP/A333 annunciators cover other triggers.
        const bool vswStall=f.p.stallMode && air && airTime>=5 &&
                            f.p.iasOK && std::isfinite(f.p.stall) && s.ias_kt>=30 && s.ias_kt<=f.p.stall;
        // CSN 13266 #23: reactive WINDSHEAR suppresses STALL STALL.
        const bool stallActive=air && !wsActive && (f.p.stallWarning || vswStall);
        const bool cat1=has(L"CAT 1") || has(L"CAT1");
        const bool disconnectApActive=descent && f.ap && ra>=0 && ra<150 && (fls || cat1);
        crossing(wsActive,windshearAt);
        crossing(pullUpActive,pullUpAt);
        crossing(stallActive,stallAt);
        crossing(wsAheadActive,wsAheadAt);
        crossing(disconnectApActive,disconnectApAt);
        // Priority: reactive windshear > terrain escape > stall recovery > predictive windshear > disconnect AP.
        if(windshearAt>=0) { message=L"WINDSHEAR"; messageAt=windshearAt; }
        else if(pullUpAt>=0) { message=L"PULL UP"; messageAt=pullUpAt; }
        else if(stallAt>=0) { message=L"STALL STALL"; messageAt=stallAt; }
        else if(wsAheadAt>=0) { message=L"W/S AHEAD"; messageAt=wsAheadAt; }
        else if(disconnectApAt>=0) { message=L"DISCONNECT AP FOR LDG"; messageAt=disconnectApAt; }
        else { message.clear(); messageAt=-1; }
        // Keep the filtered fallback warm even when the native ASI rate is available.
        constexpr double mpsPerKnot=1852./3600.;
        const double gs=s.gs_kt*mpsPerKnot;
        const double speed=air?std::hypot(gs,s.vy_fps*.3048):gs;
        if(air!=airborne) accel=0;
        else if(last>=0 && t>last && t-last<=1) {
            double raw=(speed-previousSpeed)/(t-last);
            if(std::abs(raw)<12) accel+=(raw-accel)*(1-std::exp(-(t-last)/.65));
            else accel=0;
        } else if(t!=last) accel=0;
        previousSpeed=speed;
        energyRate=air && std::isfinite(f.iasRateKtsSec)?f.iasRateKtsSec:accel/mpsPerKnot;
        if (last>=0 && air && (!airborne || (f.goAround&&!ga))) flashUntil=t+5;
        if (!air || f.phase==Phase::Takeoff || f.goAround || ra>50) {
            flare=false;
            flareAt=-10;
        } else if (!flare && f.gear && ra>=0 && ra<=30 && s.vs_fpm<0 &&
                   (previousRa>30 || last<0)) {
            flare=true;
            flareAt=t;
        }
        pulse=flare && t-flareAt<3 && blinkOn(t-flareAt);
        // ToLiss publishes relative commands. XP publishes absolute targets.
        const double roll=std::isfinite(f.p.fdRoll) ? f.p.fdRoll :
            !f.toliss && std::abs(f.bankOrder)<90 ? std::clamp(f.bankOrder+s.bank_deg,-45.,45.) : absent;
        const double pitch=std::isfinite(f.p.fdPitch) ? -f.p.fdPitch :
            !f.toliss && std::abs(f.pitchOrder)<90 ? std::clamp(-f.pitchOrder-s.pitch_deg,-10.,7.5) : absent;
        const bool active=air && f.fd && f.p.attOK && std::isfinite(roll) && std::isfinite(pitch) && (!flare || f.autoland) &&
            std::abs(s.bank_deg)<45 && s.pitch_deg>-25 && s.pitch_deg<13;
        // Keep tracking through the flash cycle. Filter only relative orders.
        if(active) {
            const double dt=directorTime<0 || ga!=f.goAround ? -1 : f.time-directorTime;
            directorRoll.update(roll,dt);
            directorPitch.update(pitch,dt);
        }
        directorTime=active?f.time:-1;
        showDirector=active && (t>=flashUntil || blinkOn(t-(flashUntil-5)));
        airborne=air; ga=f.goAround; previousRa=ra; last=t;
    }
};

struct Runways {
    std::vector<Runway> rows;
    void load(const std::filesystem::path& path) {
        std::ifstream input(path);
        std::string line;
        while (std::getline(input,line)) {
            std::istringstream stream(line);
            Runway r;
            if (stream>>r.icao>>r.name>>r.lat>>r.lon>>r.alt_m>>r.hdg>>r.length>>r.width)
                { index[r.icao+r.name]=rows.size(); rows.push_back(r); }
        }
    }
    // Search heuristic only for an unidentified airport, never a display limit.
    static bool inRange(const SimState& s,const Runway& r) {
        if(std::abs(s.lat-r.lat)>.9 || std::abs(wrap180(s.trk_true-r.hdg))>55) return false;
        auto d=enu(r.lat,r.lon,s.lat,r.lon+wrap180(s.lon-r.lon));
        return std::hypot(d.x,d.y)<=100000;
    }
    const Runway* select(const Frame& f) {
        auto& s=f.s;
        double ra=s.radio_alt_ft;
        if (f.airport.empty() || f.runway.empty() || f.declutter || s.on_ground || f.phase!=Phase::Flight ||
            !f.fmsApproach || f.goAround || !f.ls) return nullptr;
        if (f.dh>0) {
            if(ra<=f.dh) return nullptr;
        } else if (f.mda>0) {
            if(!(s.ind_alt_ft>f.mda)) return nullptr;
        } else if (ra<=30) return nullptr;
        auto it=index.find(f.airport+f.runway);
        if (it==index.end()) return nullptr;
        auto& r=rows[it->second];
        // CSN 24508: hide after crossing the threshold, not at a fixed range.
        auto d=enu(s.lat,s.lon,r.lat,s.lon+wrap180(r.lon-s.lon));
        double a=rad(r.hdg);
        return d.x*std::sin(a)+d.y*std::cos(a)>r.length*.5?&r:nullptr;
    }
    std::map<std::string,size_t> index;
};

inline void annunciations(hud::Batch& b,hud::Scene& inverse,const Frame& f,const Guidance& g) {
    b.set_xform({});
    // CSN 13253/13254/13265: omit N/D label in Taxi and Rejected; show N/D1 in Takeoff/Flight/Flare.
    if(f.phase==Phase::Taxi) return;
    if((!f.s.on_ground || f.phase==Phase::Takeoff) && f.declutter!=2)
        b.text(1000,875,f.declutter==1?L"D1":L"N",24,hud::kMid,true);

    if (f.declutter==2 || (f.phase==Phase::Flight && !f.ls && f.p.npa && !f.ap && !f.fd)) return;
    const bool compact=landingDisplay(f) || (f.phase==Phase::Flight && !f.fmsApproach && !f.gear);
    auto spacing=[&](size_t n) {
        return compact?std::min(17.,760./n):std::min(22.,980./n);
    };
    auto rows=f.fma;
    const bool takeoff=f.s.on_ground && f.phase==Phase::Takeoff;
    const bool rejected=f.phase==Phase::Rejected;
    if(takeoff || rejected) {
        // Preserve published text. Supply MAX only in an unoccupied thrust cell.
        const auto width=std::max({size_t(40),rows[0].size(),rows[1].size(),rows[2].size()});
        for(auto& line:rows) line.resize(width,L' ');
        // Some sources publish MAN TOGA in one field, others in two rows.
        if(takeoff && rows[0].find(L"MAN TOGA")==0 && rows[1].find_first_not_of(L' ')>=8) {
            rows[0].replace(0,8,L"MAN     ");
            rows[1].replace(0,4,L"TOGA");
        }
        auto& cell=rows[rejected?0:2];
        const std::wstring brakeLabel=rejected?L"BRK RTO":L"BRK MAX";
        if(f.p.brake==3 && cell.find_first_not_of(L' ')>=brakeLabel.size() &&
           std::none_of(rows.begin(),rows.end(),[](const auto& r){return r.find(L"BRK")!=r.npos;}))
            cell.replace(0,brakeLabel.size(),brakeLabel);
    }
    const bool splitToga=takeoff && rows[0].find(L"MAN")<6 && (rows[1].find(L"TOGA")<6 || rows[1].find(L"FLX")<6);
    const double armedPx=compact?16.:20.;
    const double sepY1=compact?60.:58.5, sepY2=compact?95.:93.5;
    // CSN 13241 fig 008 / 13256 fig 006 / 13257 fig 010: thin, crisp dashes
    // (~56% ink, ~44% gap) centered vertically between engaged and armed rows.
    // Birdie strokes use square caps (+w total length), so subtract w/2 per end.
    auto separator=[&](double x,double y,double dx,size_t chars) {
        constexpr double stroke=2.;
        const int count=std::clamp(int(std::ceil(double(chars)*.85)),5,7);
        const double step=(compact?1.08:1.12)*dx;
        const double half=std::max(1.5,.28*step-.5*stroke);
        for(int j=0;j<count;++j) {
            const double mid=x+(double(j)-.5*(count-1))*step;
            b.line(Polyline{{mid-half,y},{mid+half,y}},stroke,true);
        }
    };
    // A locally inferred brake label must never resize the published FMA grid.
    if(landingDisplay(f) && (f.p.brake==1 || f.p.brake==2) &&
       rows[1].find_first_not_of(L' ')>=8 &&
       std::none_of(rows.begin(),rows.end(),[](const auto& r){return r.find(L"BRK")!=r.npos;})) {
        const auto width=std::max({rows[0].size(),rows[1].size(),rows[2].size()});
        const size_t columns=width>=8?width:40;
        const double dx=spacing(columns);
        const auto idle=rows[0].find(L"THR IDLE");
        const double centre=640+((idle<8?idle+4.:3.5)-columns*.5)*dx;
        const std::wstring label=f.p.brake==1?L"BRK LO":L"BRK MED";
        separator(centre,sepY1,dx,label.size());
        b.text(centre,83,label,armedPx,hud::kMid,true);
    }
    for (int row=0;row<3;++row) {
        const auto& line=rows[row];
        if (line.empty()) continue;
        double dx=spacing(line.size());
        auto highlight=[&](std::wstring token){
            auto start=line.rfind(token);
            if(start==line.npos) return;
            size_t end=line.find(L' ',start);
            if(end==line.npos) end=line.size();
            double a=640+(double(start)-line.size()*.5)*dx-3;
            double z=a+(end-start)*dx+6, y=48.+row*35;
            b.line(Polyline{{a,y-31},{z,y-31},{z,y+5},{a,y+5}},2,true,true);
        };
        const double thrustX=640+(3.5-.5*line.size())*dx;
        // Centre a combined vertical/lateral mode if there is room before CAT.
        const auto modeAt=row==0 && !g.landingMode.empty()?line.find(g.landingMode):line.npos;
        const bool centred=modeAt!=line.npos && modeAt>=8 &&
            line.find_first_not_of(L' ',modeAt+g.landingMode.size())>=line.size()/2+5;
        if(row==0) {
            auto frameMode=[&](const std::wstring& token,double until) {
                auto at=line.find(token);
                if(token.empty() || at==line.npos || f.simTime>=until) return;
                double cx=centred && at==modeAt?640.:640+(at+.5*token.size()-.5*line.size())*dx;
                double half=.5*std::max(size_t(8),token.size())*dx+3;
                b.line(Polyline{{cx-half,23},{cx+half,23},{cx+half,53},{cx-half,53}},2.5,true,true);
            };
            frameMode(g.landingMode,g.landingUntil);
            frameMode(g.thrustMode,g.thrustUntil);
        }
        if(row==0 && splitToga) {
            double left=thrustX-2*dx-3, right=thrustX+2*dx+3;
            b.line(Polyline{{left,17},{right,17},{right,86},{left,86}},2,true,true);
        }
        if(rejected && line.find(L"BRK RTO")<9) {
            double left=640+(double(line.find(L"BRK RTO"))-.5*line.size())*dx-3;
            double right=left+7*dx+6,y=48.+row*35;
            b.line(Polyline{{left,y-31},{right,y-31},{right,y+5},{left,y+5}},2,true,true);
        }
        auto athr=row==2 && f.athrArmed?line.find(L"A/THR"):line.npos;
        if(athr!=line.npos) {
            const double cx=640+(double(athr)+2.-.5*(line.size()-1))*dx;
            separator(cx,sepY2,dx,5);
            b.text(cx,48+row*35,L"A/THR",armedPx,hud::kMid,true);
        }
        if(row==0 && f.p.boxAP) highlight(L"AP");
        if(row==1 && f.p.boxFD) {
            const auto fd=line.find(L"1FD")!=line.npos?L"1FD":line.find(L"2FD")!=line.npos?L"2FD":L"-FD";
            highlight(fd);
        }
        if(row==2 && f.p.boxThr && !f.athrArmed) highlight(L"A/THR");
        auto armedAt=[&](size_t i){
            return row==1 && i<f.armed.size() && line[i]!=L' ' && f.armed[i]!=L' ';
        };
        if(row==1) {
            // Render each armed phrase tightly centered on its column, matching CSN 13241 / 13256.
            const size_t n=std::min(line.size(),f.armed.size());
            for(size_t i=0;i<n;) {
                if(!armedAt(i)) { ++i; continue; }
                const size_t start=i;
                while(armedAt(i) || (i<n && armedAt(i+1))) ++i;
                size_t end=i;
                while(end>start && line[end-1]==L' ') --end;
                const double cx=640+(.5*(start+end-1)-.5*(line.size()-1))*dx;
                const std::wstring token=line.substr(start,end-start);
                separator(cx,sepY1,dx,token.size());
                if(f.p.altConstraint && token==L"ALT") {
                    inverse.has_main=true;inverse.rgb[1]=0;inverse.outline=0;
                    const double hw=std::max(1.5*dx,24.)+2.;
                    b.fill({{cx-hw,62},{cx+hw,62},{cx+hw,87},{cx-hw,87}},true);
                    inverse.main.text(cx,83,token,armedPx,hud::kMid,true);
                } else {
                    b.text(cx,83,token,armedPx,hud::kMid,true);
                }
            }
        }
        for (size_t i=0;i<line.size();++i) {
            if (line[i]==L' ') continue;
            if (row==1 && i<f.armed.size() && f.armed[i]!=L' ') continue;
            if (athr!=line.npos && i>=athr && i<athr+5) continue;
            double x=640+(i-(line.size()-1)*.5)*dx;
            if(centred && i>=modeAt && i<modeAt+g.landingMode.size())
                x=640+(double(i-modeAt)-.5*(g.landingMode.size()-1))*dx;
            if(splitToga && row<2) {
                const wchar_t* prefix=row==0?L"MAN":(rows[1].find(L"FLX")<6?L"FLX":L"TOGA");
                size_t first=line.find(prefix);
                if(first!=line.npos) {
                    size_t end=line.find(L' ',first);
                    if(end==line.npos) end=line.size();
                    if(i>=first && i<end)
                        x=thrustX+(double(i-first)-.5*(double(end-first)-1.))*dx;
                }
            }
            b.text(x,48+row*35,std::wstring(1,line[i]),std::min(32.,1.46*dx),hud::kMid,true);
        }
    }
}

inline Vec2 direction(const SimState&,double,double);
// CSN 24508, figures 131-134, 142 and 165.
inline bool procedureCue(const Frame& f) {
    return !f.ls && std::isfinite(f.procedureFpa) &&
        (f.procedure.starts_with("R") || f.procedure.starts_with("H"));
}
inline double finalFpa(const Frame& f) {
    // An unrelated tuned ILS may still publish its slope during FLS.
    if(f.ls && !f.procedure.empty() && !f.procedure.starts_with("I") &&
       std::isfinite(f.procedureFpa)) return f.procedureFpa;
    if(f.ls && std::isfinite(f.p.slope)) return -f.p.slope;
    if((f.ls && std::isfinite(f.procedureFpa)) || procedureCue(f)) return f.procedureFpa;
    return f.p.trkFpa?f.p.selectedFpa:-3.;
}
inline bool showFinalFpa(const Frame& f,const Guidance& g) {
    // CSN 13245 fig 004 / 13260 fig 004: D1 hides final approach FPA; normal and D2 show it.
    return !f.s.on_ground && f.phase==Phase::Flight && f.fmsApproach && f.declutter!=1 &&
        (f.ls || procedureCue(f) || f.p.trkFpa || (!f.fd && !f.ap) || f.declutter==2) &&
        !f.goAround && !g.flare && f.p.attOK && std::isfinite(finalFpa(f));
}
inline void director(hud::Batch& b,const Frame& f,const Guidance& g,double x,double y) {

    if (!g.showDirector) return;
    const double roll=g.directorRoll.value, pitch=g.directorPitch.value;
    double u=x+13*roll, v=y+37*pitch+std::sin(rad(f.s.bank_deg))*13*roll;
    double cx=std::clamp(u,238.,f.ls?940.:1004.), cy=std::clamp(v,153.,975.);
    if((f.ls || !showFinalFpa(f,g)) && f.p.trkFpa && f.simTime<g.fpaUntil && std::isfinite(f.p.selectedFpa) &&
       f.fma[0].find(L"FPA")!=std::wstring::npos) {
        auto target=direction(f.s,f.s.trk_true,f.p.selectedFpa);
        if(target.y>150 && target.y<960) {
            Polyline dot;
            for(double a:linspace(0,2*kPi,17)) dot.push_back({cx+4*std::cos(a),target.y+4*std::sin(a)});
            b.fill(dot,true);
            wchar_t value[16]{};
            std::swprintf(value,16,L"%.1f\u00b0",f.p.selectedFpa);
            b.text(cx+19,target.y+8,value,22,hud::kStart,true);
        }
    }
    if (cx!=u || cy!=v) {
        bool side=cx!=u;
        for (int i=-2;i<=2;i++) {
            double d=i*12;
            b.line(side?Polyline{{cx,cy+d-3},{cx,cy+d+3}}:Polyline{{cx+d-3,cy},{cx+d+3,cy}},3,true);
        }
    } else {
        Polyline circle;
        for (double a:linspace(0,2*kPi,25)) circle.push_back({cx+9*std::cos(a),cy+9*std::sin(a)});
        b.line(circle,3,true,true);
    }
}
}
