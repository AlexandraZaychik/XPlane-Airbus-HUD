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
struct Frame {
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
    std::string procedure,fasId;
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
    auto n=[&](const char* key){return reader.number(key,absent);};
    const bool approach=n("sim/cockpit2/radios/indicators/ian_mode")==2 &&
                        n("sim/cockpit/radios/gps_cdi_sensitivity")>=5;
    if(!finalApp && !approach) return;
    f.fasId=trim(reader.layer("sim/cockpit2/radios/indicators/fas_id"));
    f.p.npa=true;
    f.p.npaValid=n("sim/cockpit/radios/gps_fromto")==1 && primary!=GpsPrimary::Lost;
    if(f.p.npaValid) {
        f.p.ldev=checked(n("sim/cockpit2/radios/indicators/gps_hdef_dots_pilot"),-10,10);
        if(n("sim/cockpit/radios/gps_has_glideslope")==1)
            f.p.vdev=checked(n("sim/cockpit/radios/gps_vdef_dot"),-10,10);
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
        else if(distance>750 && d<=750 && alert!=Alert::Flash) alert=Alert::Pulse;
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
        if(!f.p.trkFpa || !std::isfinite(f.p.selectedFpa)) fpaUntil=-1;
        else if(std::isfinite(lastFpa) && lastFpa!=f.p.selectedFpa) fpaUntil=t+5;
        lastFpa=f.p.selectedFpa;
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
    static bool inRange(const SimState& s,const Runway& r) {
        if(std::abs(s.lat-r.lat)>.25 || std::abs(wrap180(s.trk_true-r.hdg))>55) return false;
        auto d=enu(r.lat,r.lon,s.lat,r.lon+wrap180(s.lon-r.lon));
        return std::hypot(d.x,d.y)<=27000;
    }
    const Runway* select(const Frame& f) {
        auto& s=f.s;
        double ra=s.radio_alt_ft;
        if (f.airport.empty() || f.runway.empty() || f.declutter || s.on_ground || f.phase!=Phase::Flight ||
            !f.fmsApproach || f.goAround || (!f.ls&&!f.gps) || (!f.ls && !f.ap && !f.fd)
            || !(ra>=0 && ra<=5000) || s.gs_kt<50 || s.vs_fpm>500) {
            return nullptr;
        }
        if (f.dh>0) {
            if(ra<=f.dh) return nullptr;
        } else if (f.mda>0) {
            if(!(s.ind_alt_ft>f.mda)) return nullptr;
        } else if (ra<=(f.ls?30:400)) return nullptr;
        auto it=index.find(f.airport+f.runway);
        if (it==index.end()) return nullptr;
        auto& r=rows[it->second];
        return inRange(s,r)?&r:nullptr;
    }
    std::map<std::string,size_t> index;
};

inline void annunciations(hud::Batch& b,hud::Scene& inverse,const Frame& f,const Guidance& g) {
    b.set_xform({});
    if(f.phase==Phase::Taxi) {
        b.text(1000,875,f.taxiReduced?L"D":L"N",24,hud::kMid,true);
        return;
    }
    if((!f.s.on_ground || f.phase==Phase::Takeoff || f.phase==Phase::Rejected) && f.declutter!=2)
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
        if(f.p.brake==3 && cell.find_first_not_of(L' ')>=7 &&
           std::none_of(rows.begin(),rows.end(),[](const auto& r){return r.find(L"BRK")!=r.npos;}))
            cell.replace(0,7,L"BRK MAX");
    }
    const bool splitToga=takeoff && rows[0].find(L"MAN")<6 && rows[1].find(L"TOGA")<6;
    auto separator=[&](double x,double y,double dx) {
        const double step=.88*dx;
        for(int j=-3;j<=3;++j) {
            double mid=x+j*step;
            b.line(Polyline{{mid-.31*step,y},{mid+.31*step,y}},3,true);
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
        separator(centre,56,dx);
        for(size_t i=0;i<label.size();++i)
            if(label[i]!=L' ') b.text(centre+(double(i)-.5*(label.size()-1))*dx,83,
                                      std::wstring(1,label[i]),13,hud::kMid,true);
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
            b.line(Polyline{{left,17},{right,17},{right,88},{left,88}},2,true,true);
        }
        if(rejected && line.find(L"BRK MAX")<9) {
            double left=640+(double(line.find(L"BRK MAX"))-.5*line.size())*dx-3;
            double right=left+7*dx+6,y=48.+row*35;
            b.line(Polyline{{left,y-31},{right,y-31},{right,y+5},{left,y+5}},2,true,true);
        }
        auto athr=row==2 && f.athrArmed?line.find(L"A/THR"):line.npos;
        if(athr!=line.npos) separator(640+(athr+2.5-.5*line.size())*dx,91,dx);
        if(row==0 && f.p.boxAP) highlight(L"AP");
        if(row==1 && f.p.boxFD) highlight(line.find(L"1FD")!=line.npos?L"1FD":L"-FD");
        if(row==2 && f.p.boxThr && !f.athrArmed) highlight(L"A/THR");
        for (size_t i=0;i<line.size();++i) {
            if (line[i]==L' ') continue;
            bool armed=(row==1 && i<f.armed.size() && f.armed[i]!=L' ') ||
                       (athr!=line.npos && i>=athr && i<athr+5);
            double x=640+(i-(line.size()-1)*.5)*dx;
            if(centred && i>=modeAt && i<modeAt+g.landingMode.size())
                x=640+(double(i-modeAt)-.5*(g.landingMode.size()-1))*dx;
            if(splitToga && row<2) {
                size_t first=line.find(row==0?L"MAN":L"TOGA");
                if(i>=first && i<first+3+row) x=thrustX+(double(i-first)-1-.5*row)*dx;
            }
            auto alt=line.find(L"ALT");
            bool cst=row==1 && armed && f.p.altConstraint && alt!=line.npos && i>=alt && i<alt+3;
            if(cst) {
                inverse.has_main=true;inverse.rgb[1]=0;inverse.outline=0;
                b.fill({{x-dx*.51,65},{x+dx*.51,65},{x+dx*.51,87},{x-dx*.51,87}},true);
            }
            (cst?inverse.main:b).text(x,48+row*35,std::wstring(1,line[i]),armed?(compact?13:17):std::min(32.,1.46*dx),hud::kMid,true);
        }
    }
    // DSC-34-SURV-70a-20-30 p.27. Separate only the columns with armed
    // modes. Use the same character grid as row two, excluding FD status.
    const auto& row=rows[1];
    if(!row.empty()) {
        const double dx=spacing(row.size());
        const auto n=std::min(row.size(),f.armed.size());
        auto armed=[&](size_t i){return i<n && row[i]!=L' ' && f.armed[i]!=L' ';};
        for(size_t i=0;i<n;) {
            if(!armed(i)) { ++i; continue; }
            const size_t start=i;
            while(armed(i) || (i<n && armed(i+1))) ++i;
            const double x=640+(.5*(start+i)-.5*row.size())*dx;
            separator(x,56,dx);
        }
    }
}

inline Vec2 direction(const SimState&,double,double);
inline void director(hud::Batch& b,const Frame& f,const Guidance& g,double x,double y) {

    if (!g.showDirector) return;
    const double roll=g.directorRoll.value, pitch=g.directorPitch.value;
    double u=x+13*roll, v=y+37*pitch+std::sin(rad(f.s.bank_deg))*13*roll;
    double cx=std::clamp(u,238.,f.ls?940.:1004.), cy=std::clamp(v,153.,975.);
    if(f.p.trkFpa && f.simTime<g.fpaUntil && std::isfinite(f.p.selectedFpa) &&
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
