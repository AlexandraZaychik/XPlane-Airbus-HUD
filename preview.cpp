// SPDX-License-Identifier: GPL-3.0-only
#include "hud.hpp"
#include "projection.hpp"
#include "mcdu.hpp"
#include "npa.hpp"
#include <fstream>
#include <iostream>
int main(int argc,char** argv) {
    // Replay both float-quantized simulator timestamps and a delayed callback.
    for(int fps:{30,50,59,60,61,72,90,120,144}) {
        port::RenderCadence cadence;
        int submitted=0;
        for(int i=0;i<fps*10;++i)
            submitted+=cadence.due(float(1800.+double(i)/fps));
        if(submitted!=10*std::min(fps,60)) return 201;
        if(!cadence.due(1820.) || cadence.due(1820.001)) return 202;
    }
    for(int fps:{30,60,120}) {
        port::Guidance g;
        port::Frame f;
        f.fd=true;
        f.s.on_ground=false;
        f.s.radio_alt_ft=500;
        auto tick=[&] { f.time+=1./fps; f.simTime=f.time; g.update(f); };
        f.p.fdPitch=2; f.p.fdRoll=-4;
        for(int i=0;i<fps;++i) {
            // XP missing at startup, then moving independently of the PFD.
            if(i) { f.pitchOrder=i%2?10:-10; f.bankOrder=i%2?20:-20; }
            tick();
            if(!g.showDirector || g.directorPitch.value!=-2 || g.directorRoll.value!=-4) return 203;
            auto copy=f;
            copy.s.pitch_deg=f.pitchOrder; copy.s.bank_deg=f.bankOrder;
            copy.s.vy_fps=i; copy.s.trk_true=i;
            copy.p.pitch=3; copy.p.bank=-5; copy.p.vertical=-720;
            copy.p.drift=4; copy.p.fpa=-3;
            if(port::applyPfd(copy)!=7 || copy.s.pitch_deg!=-3 || copy.s.bank_deg!=5 ||
               copy.s.vy_fps!=-12) return 204;
            auto v=port::pfdVector(copy);
            auto expected=port::direction(copy.s,copy.s.hdg_true+4,-3);
            if(!v || v->x!=expected.x || v->y!=expected.y) return 205;
            copy.p.fpa=port::absent;
            if(port::pfdVector(copy)) return 206;
        }
        {
            port::TolissInputs inputs;
            port::Guidance strict;
            auto raw=f;
            raw.toliss=true;
            raw.p.pitch=3; raw.p.bank=-5; raw.p.fpa=-3; raw.p.drift=4; raw.p.vertical=-720;
            raw.pitchOrder=raw.bankOrder=10;
            auto sample=[&](double t) {
                auto frame=raw;
                frame.time=frame.simTime=t;
                inputs.update(frame); port::applyPfd(frame); strict.update(frame);
                return frame;
            };
            sample(0);
            for(int i=1;i<=fps;++i) {
                raw.p.pitch=3+(i%2?.03:-.03);
                raw.p.fpa=-3+(i%2?.03:-.03);
                auto frame=sample(double(i)/fps);
                if(std::abs(frame.s.pitch_deg+3)>.016 || std::abs(frame.p.fpa+3)>.016) return 216;
            }
            raw.p.fdRoll=raw.p.fpa=raw.p.pitch=raw.p.vertical=port::absent;
            auto held=sample(1.1);
            if(!strict.showDirector || !port::pfdVector(held) || held.s.vy_fps!=-12) return 217;
            raw.p.pitch=3;
            auto lost=sample(1.2);
            if(strict.showDirector || port::pfdVector(lost) || !lost.p.attOK || lost.s.vy_fps!=0) return 218;
            raw.p.attOK=false;
            if(sample(1.21).p.attOK) return 219;
        }
        f.p.fdRoll=port::absent; f.bankOrder=6; f.pitchOrder=port::absent;
        f.time+=1; tick();
        if(!g.showDirector || g.directorPitch.value!=-2 || g.directorRoll.value!=6) return 210;
        f.p.fdPitch=port::absent; tick();
        if(g.showDirector) return 211;
        f.pitchOrder=f.bankOrder=0; tick();
        f.pitchOrder=7; f.bankOrder=30; tick();
        f.pitchOrder=f.bankOrder=0; tick(); tick();
        if(std::abs(g.directorPitch.value)>.01 || std::abs(g.directorRoll.value)>.01) return 207;
        f.pitchOrder=3; f.bankOrder=10;
        for(int i=0;i<fps/5;++i) tick();
        if(g.directorPitch.value>-2.85 || g.directorRoll.value<9.5) return 208;
        f.fd=false; tick();
        f.fd=true; f.pitchOrder=-2; tick();
        if(!g.showDirector || g.directorPitch.value!=2) return 209;
    }
    {
        port::Frame f;
        port::Guidance g;
        f.s.on_ground=true; f.simTime=10.37; g.update(f);
        f.s.on_ground=false; f.s.radio_alt_ft=500;
        f.fd=f.ls=true; f.pitchOrder=f.bankOrder=0;
        f.p.loc=f.p.gs=2.5; f.fma[0]=L"G/S LOC CAT 3";
        for(double dt:{0.,.999,1.,1.999,2.,3.,4.,5.,5.5}) {
            f.time=f.simTime=10.61+dt; g.update(f);
            const bool bright=int(dt)%2==0;
            if(g.showDirector!=(dt>=5 || bright) || g.locScaleSince<0 || g.gsScaleSince<0 ||
               g.steadyOrBright(g.locScaleSince,f.simTime)!=bright ||
               g.steadyOrBright(g.gsScaleSince,f.simTime)!=bright ||
               g.steadyOrBright(g.gsExcessSince,f.simTime)!=bright) return 215;
        }
    }
    struct Mock {
        std::map<std::string,double> inputs;
        double number(std::string key,double fallback) {
            return inputs.count(key)?inputs.at(key):fallback;
        }
        std::string layer(std::string){return " IABC ";}
    } mock;
    {
        Mock source;
        source.inputs={{"sim/cockpit2/autopilot/airspeed_dial_kts",245},
                       {"sim/cockpit2/autopilot/altitude_dial_ft",11000},
                       {"laminar/A333/autopilot/metric_mode",1},
                       {"sim/cockpit2/radios/indicators/nav1_type",4},
                       {"sim/cockpit2/radios/indicators/nav1_display_horizontal",1},
                       {"sim/cockpit2/radios/indicators/nav1_hdef_dots_pilot",-.25}};
        float bugs[12]={135,140,145,0,0,210};
        port::Pfd a,b;
        a.readCalibra(source,bugs,true);
        if(a.speed!=245 || a.altitude!=11000 || !a.metric || !a.takeoff || a.v2!=145 ||
           a.gd!=210 || std::isfinite(a.loc)) return 151;
        source.inputs["sim/cockpit2/radios/indicators/nav1_type"]=40;
        b.readCalibra(source,bugs,false);
        if(b.takeoff || b.loc!=-.25 || std::isfinite(b.gs) || b.ident!=L"IABC") return 152;
    }
    {
        std::string lines[14]={" FROM"};
        lines[11]="DEST     UTC  DIST  EFOB";
        lines[12]="ZUUU02L 0341     6  52.5";
        port::Destination d;
        auto poll=[&]{d.observe(port::calibraScreen([&](int i){return lines[i];}),{});};
        poll(); poll();
        if(d.confirmed!="ZUUU02L") return 153;
        lines[12]="ZUUU02R"; lines[10]="TMPY";
        poll(); poll();
        if(d.confirmed!="ZUUU02L") return 154;
        lines[10]=""; poll(); poll();
        if(d.confirmed!="ZUUU02R") return 155;
    }
    port::Pfd pfd;
    {
        Mock source;
        port::Frame a;
        a.ls=true;
        auto angle=[&]{ a.p.read(source); return port::finalFpa(a); };
        if(angle()!=-3) return 107;
        source.inputs["AirbusFBW/HDGTRKmode"]=1;
        if(std::isfinite(angle())) return 108;
        source.inputs["sim/cockpit2/autopilot/fpa"]=-3.6;
        if(angle()!=-3.6) return 109;
        source.inputs["toliss_airbus/pfdoutputs/general/ils_slope"]=3.2;
        if(angle()!=-3.2) return 110;
        a.ls=false;
        if(angle()!=-3.6) return 111;
    }
    pfd.read(mock);
    if(std::isfinite(pfd.loc)||std::isfinite(pfd.speed)||!pfd.attOK) return 41;
    mock.inputs={{"AirbusFBW/LOConCapt",1},{"AirbusFBW/LOCvalCapt",0},
        {"AirbusFBW/ILS1IDValid",1},{"toliss_airbus/pfdoutputs/general/ils_frequency",11030},
        {"toliss_airbus/pfdoutputs/general/VLS_value",132}};
    pfd.read(mock);
    if(pfd.loc!=0||pfd.ident!=L"IABC"||pfd.freq!=110.3||pfd.vls!=132) return 42;
    mock.inputs["AirbusFBW/LOConCapt"]=0;
    pfd.read(mock);
    if(std::isfinite(pfd.loc) || !pfd.locUnavailable || pfd.gsUnavailable) return 43;
    {
        auto radio=mock;
        radio.inputs["sim/cockpit2/EFIS/EFIS_2_selection_pilot"]=2;
        radio.inputs["sim/cockpit2/radios/indicators/nav2_type"]=4;
        radio.inputs["sim/cockpit/radios/nav2_freq_hz"]=11525;
        radio.inputs["sim/cockpit2/radios/indicators/nav2_has_dme"]=1;
        radio.inputs["sim/cockpit2/radios/indicators/nav2_dme_distance_nm"]=5.5;
        port::Pfd r;
        r.read(radio);
        if(r.vor.receiver!=2 || r.vor.freq!=115.25 || r.vor.distance!=5.5 || r.vor.ident!=L"IABC") return 234;
        radio.inputs["sim/cockpit2/radios/indicators/nav2_type"]=40;
        r.read(radio);
        if(r.vor.receiver) return 235;
        port::Guidance g;
        port::Frame sample{};
        sample.ndIls=true;
        sample.armed=L"G/S";
        g.update(sample);
        if(g.reminderAt<0 || g.visibleSince(g.reminderAt,1.5) || !g.visibleSince(g.reminderAt,5.5)) return 236;
        sample.ls=true; sample.p.locUnavailable=true;
        g.update(sample);
        if(g.reminderAt>=0 || g.stationFlag!=L"ILS" || g.faultBright(g.stationAt,1.5) ||
           !g.faultBright(g.stationAt,9.5)) return 237;
        sample.ndIls=false;
        sample.armed=L"F-G/S LOC";
        g.update(sample);
        if(g.stationFlag!=L"LOC/FLS") return 238;
        sample.armed=L"F-G/S F-LOC";
        g.update(sample);
        if(g.stationFlag!=L"FLS") return 239;
        sample.armed=L"GLS";
        g.update(sample);
        if(g.stationFlag!=L"GLS") return 240;
        sample.p.locUnavailable=false;
        g.update(sample);
        if(!g.stationFlag.empty()) return 241;
        // CSN 13266 #22: ILS frequency unavailable triggers ILS flag only on ILS (not FLS).
        sample.ndIls=true; sample.armed=L"LOC G/S"; sample.p.freq=port::absent;
        g.update(sample);
        if(g.stationFlag!=L"ILS") return 259;
        sample.ndIls=false; sample.armed=L"F-G/S F-LOC";
        g.update(sample);
        if(!g.stationFlag.empty()) return 260;
        // CSN 13266 #11/#25: FINAL armed/engaged with LS on triggers conflict warnings.
        sample.ls=true; sample.fmsApproach=true; sample.s.on_ground=false;
        sample.phase=port::Phase::Flight; sample.armed=L"FINAL APP";
        g.update(sample);
        if(g.ldevConflictAt<0 || g.vdevConflictAt<0) return 261;
        sample.armed=L"F-G/S F-LOC"; sample.procedure="R02L";
        g.update(sample);
        if(g.ldevConflictAt>=0 || g.vdevConflictAt>=0) return 262;
        // GLS channel parsing and mode/conflict/reminder checks.
        if(port::glsChannel(29379)!=29379 || port::glsChannel(57202)!=57202 ||
           port::glsChannel(11030)!=0 || port::glsChannel(110.3)!=0 ||
           port::glsChannel(110300)!=0 || port::glsChannel(10800)!=0 ||
           port::glsChannel(0)!=0 || port::glsChannel(port::absent)!=0) return 272;
        {
            Mock glsSrc;
            glsSrc.inputs["toliss_airbus/pfdoutputs/general/ils_frequency"]=29379;
            port::Pfd gp; gp.read(glsSrc);
            if(gp.channel!=29379 || std::isfinite(gp.freq)) return 273;
            glsSrc.inputs.erase("toliss_airbus/pfdoutputs/general/ils_frequency");
            glsSrc.inputs["sim/cockpit/radios/nav1_freq_hz"]=22718;
            gp.read(glsSrc);
            if(gp.channel!=22718 || std::isfinite(gp.freq)) return 274;
            glsSrc.inputs["toliss_airbus/pfdoutputs/general/ils_frequency"]=11030;
            gp.read(glsSrc);
            if(gp.freq!=110.3 || gp.channel!=0) return 275;
            Mock cal;
            float bugs[12]={};
            cal.inputs["sim/cockpit/radios/nav1_freq_hz"]=29379;
            cal.inputs["sim/cockpit2/radios/indicators/nav_src_ref"]=3;
            cal.inputs["sim/cockpit2/radios/indicators/nav1_display_horizontal"]=1;
            cal.inputs["sim/cockpit2/radios/indicators/nav1_hdef_dots_pilot"]=.25;
            port::Pfd cp; cp.readCalibra(cal,bugs,false);
            if(cp.channel!=29379 || std::isfinite(cp.freq) || cp.loc!=.25) return 276;
            port::Frame gf{};
            gf.toliss=true; gf.fmsApproach=true; gf.phase=port::Phase::Flight;
            gf.ndGls=true; gf.armed=L"G/S LOC";
            port::Guidance gg; gg.update(gf);
            if(gg.reminderAt<0) return 277;
            gf.ls=true; gf.procedure="J07CZ"; gf.flsId="EDDF07C";
            gf.p.freq=port::absent; gf.glsChannel=31023;
            gg.update(gf);
            if(port::flsIndicated(gf) || port::landingMode(gf)!=port::LandingMode::Radio ||
               !port::glsIndicated(gf) || gg.ilsFreqAt>=0 || gg.ldevConflictAt>=0 || gg.vdevConflictAt>=0) return 278;
        }
    }
    std::cout<<"PFD absent, valid zero, late binding and signal loss OK\n";
    mock.inputs["AirbusFBW/MetricAlt"]=1;
    mock.inputs["AirbusFBW/ALTCapt_M"]=2050;
    mock.inputs["AirbusFBW/FCUALT_M"]=1500;
    mock.inputs["toliss_airbus/pfdoutputs/general/ap_altitude_reference"]=4900;
    mock.inputs["toliss_airbus/pfdoutputs/general/ap_alt_target_value"]=4900;
    pfd.read(mock);
    if(!pfd.metric || pfd.currentM!=2050 || pfd.targetM!=1500) return 74;
    mock.inputs["AirbusFBW/ALTisCstr"]=1;
    mock.inputs["toliss_airbus/pfdoutputs/general/ap_alt_target_value"]=6000;
    pfd.read(mock);
    if(!pfd.altConstraint || std::isfinite(pfd.targetM) ||
       port::metricDigits(pfd.targetM,pfd.altitude)!=L"01830") return 75;
    mock.inputs["AirbusFBW/MetricAlt"]=0;
    pfd.read(mock);
    if(pfd.metric || std::isfinite(pfd.currentM)) return 76;
    if(!port::needle(port::absent,true).empty()||port::needle(0,false).size()!=5||
       port::needle(-2.1,true).size()!=3||port::needle(3,false).size()!=3) return 44;
    for(bool vertical:{false,true}) for(double dots:{-2.1,2.1}) {
        auto half=port::needle(dots,vertical);
        auto axis=[&](auto q){return vertical?q.y:q.x;};
        if(half.size()!=3 || (axis(half[1])-axis(half[0]))*dots<=0 ||
           axis(half[0])!=axis(half[2])) return 183;
    }
    if(!port::Guidance::visibleSince(10,10) || !port::Guidance::visibleSince(10,10.999) || port::Guidance::visibleSince(10,11) ||
        !port::Guidance::visibleSince(10,15.4) || port::Guidance::visibleSince(-1,20)) return 184;
    mock.inputs["sim/cockpit/radios/nav1_freq_hz"]=11030;
    mock.inputs["sim/cockpit2/radios/indicators/nav1_display_vertical"]=1;
    mock.inputs["sim/cockpit2/radios/indicators/nav1_vdef_dots_pilot"]=-1.2;
    mock.inputs["AirbusFBW/NPAScalesCapt"]=1;
    mock.inputs["AirbusFBW/NPAValid"]=1;
    mock.inputs["sim/cockpit/radios/gps_fromto"]=1;
    mock.inputs["sim/cockpit2/radios/indicators/gps_hdef_dots_pilot"]=.6;
    pfd.read(mock);
    if(pfd.gs!=-1.2||pfd.ldev!=.6||std::isfinite(pfd.vdev)) return 56;
    {
        auto source=mock;
        source.inputs["AirbusFBW/GSonCapt"]=1;
        source.inputs["AirbusFBW/GSvalCapt"]=.7;
        port::Frame frame{};
        frame.toliss=frame.ls=true;
        frame.p.read(source);
        port::selectCaptainVertical(frame);
        if(frame.p.gs!=-1.2) return 242;
        frame.armed=L"F-G/S LOC";
        port::selectCaptainVertical(frame);
        if(frame.p.gs!=.7) return 243;
        source.inputs.erase("AirbusFBW/GSvalCapt");
        frame.p.read(source);
        port::selectCaptainVertical(frame);
        if(std::isfinite(frame.p.gs)) return 244;
        frame.p.altOK=false; frame.p.vdev=1; frame.p.captainGs=.7;
        port::selectCaptainVertical(frame);
        if(std::isfinite(frame.p.gs) || std::isfinite(frame.p.vdev)) return 245;
    }
    {
        auto source=mock;
        source.inputs["sim/cockpit/radios/gps_fromto"]=0;
        source.inputs["AirbusFBW/GSonCapt"]=1;
        source.inputs["AirbusFBW/LOConCapt"]=1;
        source.inputs["AirbusFBW/GSvalCapt"]=1.3916796;
        source.inputs["AirbusFBW/LOCvalCapt"]=-1.6736412;
        port::Frame f{};
        f.toliss=true; f.ls=false; f.s.ind_alt_ft=10402.886;
        f.p.read(source);
        port::setNpaGuidance(f,"DES NAV",port::GpsPrimary::Unknown);
        f.p.ldev=f.p.vdev=0;
        port::preferCaptainNpa(f);
        if(!(std::abs(f.p.ldev+1.6736412)<1e-5 && std::abs(f.p.vdev-1.3916796)<1e-5)) return 246;
        source.inputs["AirbusFBW/LOConCapt"]=0;
        f.p.read(source);
        f.p.ldev=1; f.p.altOK=false;
        port::preferCaptainNpa(f);
        if(std::isfinite(f.p.ldev)||std::isfinite(f.p.vdev)) return 247;
    }
    mock.inputs["sim/cockpit/radios/nav1_freq_hz"]=11110;
    mock.inputs["AirbusFBW/NPAValid"]=0;
    pfd.read(mock);
    if(std::isfinite(pfd.gs)||std::isfinite(pfd.ldev)) return 57;
    port::PhaseLogic phases;
    port::Frame test;
    auto phase=[&](bool ground,double ra,int selection,const wchar_t* mode){
        test.s.on_ground=ground; test.s.radio_alt_ft=ra;
        test.xwind=true; test.fma[0]=mode; test.simTime+=.2;
        phases.apply(test,selection);
        return test.phase;
    };
    using port::Phase;
    if(phase(true,0,1,L"")!=Phase::Taxi||!test.taxiReduced||test.xwind) return 45;
    test.s.gs_kt=67;
    test.p.takeoff=true;
    if(phase(true,0,0,L"1FD2")!=Phase::Taxi) return 58;
    test.p.takeoff=false;
    if(phase(true,0,1,L"1FD2")!=Phase::Taxi || !test.taxiReduced) return 59;
    if(phase(true,0,0,L"SRS  RWY")!=Phase::Taxi) return 63;
    test.s.gs_kt=0;
    test.fma[1]=L"FLX +52   CLB";
    if(phase(true,0,1,L"MAN       SRS  RWY")!=Phase::Takeoff || test.taxiReduced) return 64;
    test.fma[1].clear();
    test.s.gs_kt=100;
    if(phase(true,0,1,L"SRS RWY")!=Phase::Takeoff||test.declutter) return 46;
    if(phase(false,50,2,L"SRS")!=Phase::Takeoff||test.xwind) return 47;
    if(phase(false,51,0,L"SRS")!=Phase::Flight||!test.xwind) return 48;
    phase(false,300,2,L"LOC");
    if(test.xwind||test.declutter!=2) return 49;
    test.gear=true; test.s.vs_fpm=-100;
    if(phase(false,30,1,L"FLARE")!=Phase::Flare||!test.xwind) return 50;
    if(phase(true,0,2,L"ROLL OUT")!=Phase::Rollout||test.declutter||test.xwind) return 51;
    test.s.gs_kt=15; phase(true,0,0,L"");
    test.s.gs_kt=92; phase(true,0,0,L"TOGA");
    if(phase(true,0,0,L"")!=Phase::Rejected) return 52;
    port::Guidance g; g.update(test);
    test.simTime+=.2; test.s.gs_kt-=1; g.update(test);
    if(!(g.accel<0)) return 53;
    std::cout<<"Taxi, RTO, rotation, 50 ft, D2, flare, rollout, deceleration OK\n";
    test.s.on_ground=false; test.gear=false; test.p.altitude=10000;
    auto alert=[&](double alt){test.s.ind_alt_ft=alt; g.alerts(test); return g.alert;};
    using Alert=port::Guidance::Alert;
    if(alert(9000)!=Alert::Normal||alert(9300)!=Alert::Pulse||
       alert(9900)!=Alert::Normal||alert(10201)!=Alert::Flash) return 54;
    const double start=g.alertStarted;
    if(!g.altitudeFrameBright(start) || !g.altitudeFrameBright(start+.999) ||
       g.altitudeFrameBright(start+1.) || g.altitudeFrameBright(start+1.999) ||
       !g.altitudeFrameBright(start+2.)) return 120;
    test.p.altOK=false; g.alerts(test);
    if(!g.flag(3,test.simTime)||g.flag(3,test.simTime+1.32)||!g.flag(3,test.simTime+9.32)) return 55;
    std::cout<<"Altitude alert sequence and 9 second flag timeout OK\n";
    test.p.loc=2.5; test.ls=true;
    g.update(test);
    test.simTime+=2.1; g.update(test);
    if(g.excessSince<0||test.simTime-g.excessSince<=2) return 58;
    test.p.loc=0; g.update(test);
    if(g.excessSince>=0) return 59;
    port::Hud hud;
    if (!hud.renderer.init_offscreen()) return 1;
    // Parked A320, off-axis cockpit view captured from XP12. Exercise the actual pane clip.
    {
        port::Frame f;
        f.width=1359; f.height=841; f.time=1; f.brightness=.55;
        auto& s=f.s;
        s.cam_ok=s.cam_cockpit=s.on_ground=true;
        s.cam_yaw=6.62255; s.cam_pitch=-1.93924; s.cam_vfov=port::deg(2*std::atan(1./2.5365074));
        s.cam_eye_x=-.6073; s.cam_eye_y=2.031; s.cam_eye_z=13.684;
        s.pitch_deg=.198; s.bank_deg=.034; s.hdg_true=21.868; s.hdg_mag=24.245;
        s.ind_alt_ft=s.alt_ft=1689; s.radio_alt_ft=-.97; s.baro_mb=1013;
        const float a[]={.9933274f,.00391955f,-.11526208f,0,-.000017f,.99942726f,.0338396f,0,
            .11532871f,-.03361184f,.9927586f,0,2.18145f,-2.4874406f,13.446394f,1};
        const float p[]={1.5696856f,0,0,0,0,2.5365074f,0,0,0,0,-1,-1,0,0,-.06403928f,0};
        std::vector<uint8_t> pixels;
        port::Hud parked;
        port::Collimator view;
        if (!view.update(a,p)) return 20;
        view.prepare(f);
        if (!parked.renderer.init_offscreen() || !parked.render(f,pixels)) return 20;
        // Compare the same symbol against an independent projection of a distant
        // aircraft-fixed target, without producing another raster between zooms.
        port::Vec2 base;
        if (!view.project(730,400,base)) return 23;
        const auto left=view.pane[0].x;
        for (float zoom:{1.f,1.1f,2.f,4.f,.75f,1.f}) {
            float z[16]; std::copy_n(p,16,z);
            z[0]*=zoom; z[5]*=zoom; z[8]=.03f; z[9]=-.05f;
            port::Vec2 q;
            if (!view.update(a,z) || !view.project(730,400,q) ||
                std::abs(q.x-(base.x*zoom-z[8]))>1e-6 ||
                std::abs(q.y-(base.y*zoom-z[9]))>1e-6 || view.pane[0].x!=left) return 24;
        }
        float moved[16]; std::copy_n(a,16,moved);
        for (int i=0;i<3;++i) moved[12+i]-=.05f*a[i];
        port::Vec2 movedRay;
        if (!view.update(moved,p) || !view.project(730,400,movedRay) ||
            std::hypot(movedRay.x-base.x,movedRay.y-base.y)>1e-8 ||
            std::abs(view.pane[0].x-left)<200) return 25;
        const float straight[]={1,0,0,0,0,1,0,0,0,0,1,0,.6073f,-2.031f,13.684f,1};
        if (!view.update(straight,p) || !view.project(640,329.143,movedRay) ||
            std::hypot(movedRay.x,movedRay.y)>1e-8) return 26;
        // The original A330 pane has the same eye-relative opening as the A320.
        const float a320[]={1,0,0,0,0,1,0,0,0,0,1,0,1.65f*.3048f,-6.56f*.3048f,44.79f*.3048f,1};
        const float a332[]={1,0,0,0,0,1,0,0,0,0,1,0,1.61f*.3048f,-6.50f*.3048f,81.374f*.3048f,1};
        if(!view.update(a320,p)) return 153;
        const auto rim=view.pane;
        if(!view.update(a332,p,true)) return 154;
        for(size_t j=0;j<rim.size();++j) {
            if(std::hypot(rim[j].x-view.pane[j].x,rim[j].y-view.pane[j].y)>.02) return 155;
            auto a=rim[j],b=rim[(j+1)%rim.size()];
            for(auto pt:rim)
                if((b.x-a.x)*(pt.y-a.y)-(b.y-a.y)*(pt.x-a.x)>1e-6) return 156;
        }
        // Bound the upper and right edges by the inside of the deployed frame.
        const double depth=3.8757-11.54*.3048;
        const double topEdge=view.cy-view.focal*(.709-2.16*.3048)/depth;
        const double rightEdge=view.cx+view.focal*(-.3903+1.65*.3048)/depth;
        for(auto pt:rim)
            if(pt.y<=topEdge || pt.x>=rightEdge) return 158;
        if(!view.project(640,329.143,movedRay) || std::hypot(movedRay.x,movedRay.y)>1e-8) return 157;
        if (!view.update(a332,p,true,false,port::A330Pane::V2)) return 157;
        const auto updated=view.pane;
        if (updated[0].x>=rim[0].x || updated[11].y>=rim[11].y) return 158;
        const float a333[]={1,0,0,0,0,1,0,0,0,0,1,0,1.61f*.3048f,-6.50f*.3048f,89.09f*.3048f,1};
        if (!view.update(a333,p,true,true,port::A330Pane::V2)) return 159;
        for(size_t j=0;j<updated.size();++j) {
            auto u=updated[j],v=updated[(j+1)%updated.size()];
            if(std::hypot(u.x-view.pane[j].x,u.y-view.pane[j].y)>.02) return 160;
            for(auto pt:updated)
                if((v.x-u.x)*(pt.y-u.y)-(v.y-u.y)*(pt.x-u.x)>1e-6) return 161;
        }
        if (!view.update(a332,p,true,false,port::A330Pane::V3)) return 162;
        const auto structural=view.pane;
        if (structural[0].x>=updated[0].x || structural[11].y>=updated[11].y) return 163;
        if (!view.update(a333,p,true,true,port::A330Pane::V3)) return 164;
        for(size_t j=0;j<structural.size();++j) {
            auto u=structural[j],v=structural[(j+1)%structural.size()];
            if(std::hypot(u.x-view.pane[j].x,u.y-view.pane[j].y)>.02) return 165;
            for(auto pt:structural)
                if((v.x-u.x)*(pt.y-u.y)-(v.y-u.y)*(pt.x-u.x)>1e-6) return 166;
        }
        if (!view.update(a,p)) return 27;
        port::Vec2 forward;
        if (!view.project(640,329.143,forward) ||
            std::abs(forward.x+p[0]*a[8]/a[10])>1e-6 ||
            std::abs(forward.y+p[5]*a[9]/a[10])>1e-6) return 28;
        std::cout<<"Zoom, off-axis projection, 5 cm eye shift and head rotation OK\n";
        int lit=0;
        for (size_t j=1;j<pixels.size();j+=4) lit+=pixels[j]>30;
        std::cout<<"Parked cockpit lit pixels "<<lit<<'\n';
        if (lit<100) return 21;
        // Check perspective-correct interpolation inside the glass fan.
        port::Vec2 screen{},uv{};
        double total=0;
        for (int i:{0,7,8}) {
            auto pt=view.pane[i];
            port::Vec2 projected;
            double q;
            if (!view.project(pt.x,pt.y,projected,&q)) return 22;
            screen=screen+(1./3)*projected;
            uv=uv+q*pt;
            total+=q;
        }
        port::Vec2 check;
        if (!view.project(uv.x/total,uv.y/total,check) ||
            std::hypot(check.x-screen.x,check.y-screen.y)>1e-7) return 29;
        view.prepare(f,2);
        if (!parked.render(f,pixels) || pixels.size()!=2560*2048*4) return 30;
        int highLit=0;
        for (size_t j=1;j<pixels.size();j+=4) highLit+=pixels[j]>30;
        std::cout<<"Close-up lit pixels "<<highLit<<'\n';
        if (highLit<3*lit || highLit>5*lit) return 31;
        // Lower the captured eye by 10 cm so the sloped rim cuts across
        // the canvas, then brake from 18 to 10 kt in one second.
        float lowered[16]; std::copy_n(a,16,lowered);
        for(int i=0;i<3;++i) lowered[12+i]+=.10f*a[4+i];
        if(!view.update(lowered,p)) return 73;
        f.phase=port::Phase::Taxi;
        f.iasRateKtsSec=1; // Opposite sign: braking must use GS.
        s.trk_true=s.hdg_true;
        s.pitch_deg=s.bank_deg=s.vy_fps=0;
        for(int scale:{1,2}) {
            view.prepare(f,scale);
            double ey=port::energyY(f.paneCanvas,640,1200);
            if(ey<=330 || ey>=974 || port::energyY(f.paneCanvas,640,330)!=330) return 69;
            parked.guidance={};
            f.time=f.simTime=10; s.gs_kt=18;
            if(!parked.render(f,pixels)) return 70;
            f.time=f.simTime=11; s.gs_kt=10;
            if(!parked.render(f,pixels) || parked.guidance.accel>-3) return 71;
            if(329.143-36.5714*parked.guidance.energyDegrees(true)<=ey) return 77;
            for(int side:{-1,1}) {
                int count=0;
                for(int y=int(ey-14)*scale;y<int(ey+14)*scale;++y)
                    for(int x=(640+side*61-11)*scale;x<(640+side*61+11)*scale;++x)
                        count+=pixels[(y*f.width+x)*4+1]>100;
                std::cout<<"Brake rim y="<<ey<<" scale="<<scale<<" side="<<side<<" lit="<<count<<'\n';
                if(count<20*scale*scale) return 72;
            }
        }
        // VMAX 20 kt above IAS: solid end, hollow cells and unbroken sides.
        f.phase=port::Phase::Flight; f.s.on_ground=false; f.xwind=false;
        f.s.ias_kt=165; f.p.vmax=185; f.p.iasOK=true;
        for(int scale:{1,2}) {
            port::Collimator{}.prepare(f,scale);
            if(!parked.render(f,pixels)) return 220;
            auto green=[&](int x,int y){return pixels[4*(y*scale*f.width+x*scale)+1];};
            for(int y=331;y<425;++y) if(green(152,y)<80) return 221;
            if(green(147,420)<120 || green(147,410)>70 || green(147,430)>70) return 222;
        }
        f.s.on_ground=true;
        // Short ToLiss rows used to grow from 37 to 40 cells on BRK MED.
        f.phase=port::Phase::Rollout;
        f.fma={L"THR IDLE      ROLL OUT  CAT 3   AP1+2",
               L"                        DUAL    1FD2",L"                                A/THR"};
        for(auto& line:f.fma) line.resize(37,L' ');
        for(int scale:{1,2}) {
            port::Collimator{}.prepare(f,scale);
            std::vector<uint8_t> reference;
            for(int brake:{0,2,1,0}) {
                f.p.brake=brake;
                if(!parked.render(f,pixels)) return 212;
                if(reference.empty()) { reference=pixels; continue; }
                int changed=0;
                for(int y=0;y<125*scale;++y) for(int x=0;x<f.width;++x) {
                    const auto k=(y*f.width+x)*4+1;
                    if(reference[k]==pixels[k]) continue;
                    if(y<53*scale || y>90*scale || x<320*scale || x>470*scale) return 213;
                    ++changed;
                }
                if(brake?changed<50:changed!=0) return 214;
            }
        }
    }
    port::Destination dest;
    port::Screen page{"F-PLN","FROM","DEST   DIST","ZUCK02L 1430"};
    dest.observe(page,{});
    if (!dest.confirmed.empty()) return 10;
    dest.observe(page,{});
    if (dest.confirmed!="ZUCK02L") return 11;
    page.title="TMPY";
    page.cont6="ZUCK02R";
    dest.observe(page,{}); dest.observe(page,{});
    if (dest.confirmed!="ZUCK02L") return 12;
    page.title="F-PLN"; page.cont6="ZUCK";
    dest.observe(page,{});
    if (!dest.confirmed.empty()) return 13;
    port::Runways runways; runways.load("runways.txt");
    // ZUCK R02L. Keep the offline test independent of installed nav cycles.
    const std::string threshold="RWY:RW02L,-0019,      ,01351, ,IWX ,2,   ;\n";
    const std::string finalLeg="APPCH:030,R,R02L, ,RW02L,ZU,P,C,EY M, ,302,TF, , , , , ,      ,    ,    ,    ,    , ,01401,     ,     , ,   ,-300,   , , , , , ,B,J,S;\n";
    auto profile=[](const std::string& text) {
        std::istringstream input(text);
        return port::npaTouchdown(input,"02L");
    };
    double touchdown=profile(finalLeg+threshold);
    {
        using namespace port;
        auto other=finalLeg;
        other.replace(other.find("-300"),4,"-320");
        if(!(touchdown>290 && touchdown<291) || std::isfinite(profile(threshold+finalLeg+other)) ||
           std::isfinite(profile(finalLeg)) || std::isfinite(profile(threshold))) return 160;
        if(argc>1) {
            Frame probe;
            probe.airport="ZUCK"; probe.runway="02L"; probe.gps=probe.p.npa=true;
            probe.geometry=ApproachGeometry{runways.rows.at(runways.index.at("ZUCK02L"))};
            NpaCache cache{argv[1]};
            cache.apply(probe);
            if(probe.npaTouchdownM!=touchdown) return 161;
            std::cout<<"Installed ZUCK 02L touchdown: "<<probe.npaTouchdownM<<" m\n";
        }
        auto lost=gpsMessage("GPS PRIMARY LOST"),ok=gpsMessage("GPS PRIMARY"),unknown=GpsPrimary::Unknown;
        if(lost!=GpsPrimary::Lost || ok!=GpsPrimary::Available || gpsStatus(ok,lost,ok)!=lost ||
           gpsStatus(lost,unknown,unknown)!=lost || gpsStatus(lost,ok,unknown)!=ok) return 162;
    }
    // Offline spherical XP stand-in. ZUUU 02L, IZW, sampled on final.
    for(int fps:{30,60,120}) {
        using namespace port;
        ApproachStabilizer filter;
        Frame source;
        source.toliss=true;
        source.s.on_ground=false;
        source.s.gs_kt=70*3600./1852.;
        source.s.trk_true=0;
        source.geometry=ApproachGeometry{};
        auto& geo=*source.geometry;
        geo.runway.length=3000;
        geo.runway.name="36";
        double peak=0,beamPeak=0,rawPeak=0,rawBeamPeak=0;
        for(double sign:{1.,-1.}) for(int i=0;i<=fps*2;++i) {
            source.simTime=double(i)/fps;
            double noise=i==0?0:i%2?1:-1;
            source.s.hdg_true=pymod(noise*.05,360.);
            double range=2500-70*source.simTime;
            geo.centre={sign*.15*noise,range};
            auto rawX=[&](double d) {
                return std::abs(direction(source.s,deg(std::atan2(geo.centre.x,d)),0).x-640);
            };
            rawPeak=std::max(rawPeak,rawX(range-1500));
            rawBeamPeak=std::max(rawBeamPeak,rawX(200));
            geo.station=geo.centre+Vec2{0,1700};
            auto f=source;
            const double turn=filter.update(f,&f.geometry->runway);
            auto& out=*f.geometry;
            const double a=rad(out.runway.hdg);
            auto threshold=out.centre-1500.*Vec2{std::sin(a),std::cos(a)};
            double az=deg(std::atan2(threshold.x,threshold.y));
            const double beam=axisRight(*out.station,{},turn);
            peak=std::max(peak,std::abs(direction(f.s,az,0).x-640));
            beamPeak=std::max(beamPeak,std::abs(direction(f.s,turn+deg(std::atan2(beam,200.)),0).x-640));
            if(std::abs(out.centre.x*std::sin(a)+out.centre.y*std::cos(a)-range)>1e-6 ||
               std::abs(beam-axisRight(out.centre,{},out.runway.hdg))>1e-6) return 223;
        }
        std::cout<<"Runway jitter "<<fps<<" fps: threshold "<<rawPeak<<" -> "<<peak<<" px, LOC "<<rawBeamPeak<<" -> "<<beamPeak<<" px max\n";
        if(peak>.6 || beamPeak>.9) return 224;
        geo.runway.name="36R"; geo.centre={1.,2300.};
        source.s.hdg_true=0; source.s.trk_true=90; source.s.gs_kt=2*3600./1852.;
        for(int i=0;i<fps;++i) {
            auto f=source; f.simTime+=double(i)/fps;
            f.geometry->centre.x-=2.*i/fps;
            filter.update(f,&f.geometry->runway);
            if(std::abs(f.geometry->centre.x-(1.-2.*i/fps))>1e-6) return 225;
        }
    }
    auto world=[](double lat,double lon,double alt){
        using namespace birdie;
        double a=rad(lat),b=rad(lon);
        return (6371000.+alt)*Vec3{std::cos(a)*std::cos(b),std::cos(a)*std::sin(b),std::sin(a)};
    };
    {
        using namespace port;
        SimState aircraft{};
        aircraft.lat=30.538287262162044; aircraft.lon=103.92808705935826;
        Runway r{};
        r.lat=30.578526; r.lon=103.94700455; r.hdg=21.83886; r.length=3602.43; r.alt_m=512.37;
        auto geo=projectApproach(aircraft,r,Localizer{30.595772222,103.955033333},world);
        if(!geo.station || std::abs(geo.runway.length-r.length)>1) return 115;
        auto lateral=axisRight(*geo.station,{},21.944328);
        auto centre=axisRight(geo.centre,{},21.944328);
        std::cout<<"ZUUU 02L: LOC "<<lateral<<" m, runway centre "<<centre<<" m\n";
        if(std::abs(lateral-centre)>5 || std::abs(lateral)>6) return 116;
        if(std::abs(axisRight({50,5000},{2,0,0},0)-48)>.001) return 117;
        for(double delta:{-12.,0.,7.}) {
            const double d=locThresholdDistance(1900,48,delta);
            if(std::abs(d*std::cos(rad(delta))-48*std::sin(rad(delta))-1900)>1e-6) return 177;
        }
        if(projectApproach(aircraft,r,Localizer{31.,104.},world).station) return 118;
    }
    port::Frame f;
    f.width=1280; f.height=720;
    auto& s=f.s;
    s.cam_ok=s.cam_cockpit=true;
    s.cam_vfov=35; s.cam_pitch=-5;
    s.pitch_deg=-2.5; s.hdg_mag=320; s.hdg_true=317; s.trk_true=319;
    s.ias_kt=143; s.gs_kt=139; s.vy_fps=-10.24; s.vs_fpm=-614;
    s.ind_alt_ft=s.alt_ft=1340; s.agl_ft=s.radio_alt_ft=470;
    s.baro_mb=1013; s.wind_dir=255; s.wind_kt=11;
    f.gear=f.fd=f.ls=true;
    f.fmsApproach=true;
    f.pitchOrder=3.5; f.bankOrder=4;
    f.dh=200;
    f.p.speed=136; f.p.altitude=3000; f.p.managed=true;
    f.p.vls=128; f.p.prot=121; f.p.alpha=114; f.p.flap=1; f.p.vmax=177;
    f.p.freq=110.3; f.p.ident=L"TST"; f.p.dme=2.5; f.p.course=320; f.p.slope=3.2;
    f.glass={{325,58},{955,58},{1000,105},{1000,615},{940,675},{340,675},{280,615},{280,105}};
    const auto baseline=f;
    using port::speedTrendVisible;
    if(speedTrendVisible(false,2) || !speedTrendVisible(false,-2.1) ||
       !speedTrendVisible(true,1) || speedTrendVisible(true,-.99)) return 19;
    std::vector<uint8_t> cruiseD2, landingD2;
    for (int i=0;i<106;++i) {
        if(i>=6) f=baseline;
        f.p.loc=i==2?-2.6:.45; f.p.gs=i==2?2.4:-.38;
        s.gs_kt=i==1?142:139;
        f.time=i+1; f.ap=i==1;
        if (i==2) s.trk_true=337;
        f.simTime=f.time;
        f.fma={L"SPEED    ALT      HDG               AP1  ",L"         G/S      LOC               1FD2 ",L"                          DH 200    A/THR"};
        f.armed=L"         G/S      LOC";
        if (!f.ap) f.fma[0].replace(36,3,L"   ");
        if (i==3) {
            const auto& r=runways.rows.at(runways.index.at("ZUCK02L"));
            s.trk_true=s.hdg_true=r.hdg; s.hdg_mag=19; f.p.course=19;
            auto dist=r.length*.5+1900;
            s.lat=r.lat-dist*std::cos(birdie::rad(r.hdg))/110850;
            s.lon=r.lon-dist*std::sin(birdie::rad(r.hdg))/96700;
            s.radio_alt_ft=390; s.ind_alt_ft=s.alt_ft=r.alt_m/.3048+390;
            if (runways.select(f)) return 14;
            f.airport="ZUCK"; f.runway="02L";
            f.fmsApproach=false;
            if (runways.select(f)) return 101; // Gear down before APPROACH.
            f.fmsApproach=true;
            if (runways.select(f)!=&r) return 15;
            f.gear=false;
            if (runways.select(f)!=&r) return 102;
            for(double nm:{12.8,17.3,25.}) {
                auto q=f;
                double d=nm*1852+r.length*.5;
                auto pos=birdie::offset_latlon(r.lat,r.lon,-d*std::sin(birdie::rad(r.hdg)),-d*std::cos(birdie::rad(r.hdg)));
                q.s.lat=pos.x; q.s.lon=pos.y;
                q.s.radio_alt_ft=nm*318; q.s.ind_alt_ft=q.s.alt_ft=r.alt_m/.3048+q.s.radio_alt_ft;
                if(runways.select(q)!=&r || !port::Runways::inRange(q.s,r)) return 255;
                q.s.lat=r.lat; q.s.lon=r.lon;
                if(runways.select(q)) return 256;
            }
            auto blocked=f;
            blocked.ls=false;
            if (runways.select(blocked)) return 103;
            blocked=f; blocked.declutter=1;
            if (runways.select(blocked)) return 104;
            blocked=f; blocked.s.radio_alt_ft=f.dh-50;
            if (runways.select(blocked)) return 105;
            blocked=f; blocked.goAround=true;
            if (runways.select(blocked)) return 106;
            f.fma={L"SPEED    G/S      LOC     CAT 1          ", L"                                    1FD2 ", L"                          DH 200    A/THR"};
            f.armed.clear();
        }
        if (i==4 || i==5) {
            f.gear=true;
            f.phase=Phase::Flare;
            f.armed.clear();
            s.radio_alt_ft=i==4?30:12;
            s.ind_alt_ft=s.alt_ft=1360+s.radio_alt_ft;
            f.fma={L"             FLARE             CAT 1     ",L"                                    1FD2 ",L""};
            if (runways.select(f)) return 16;
            if (i==5) f.simTime+=2;
        }
        std::vector<uint8_t> pixels;
        if(i==6) f.declutter=2;
        if(i==7) {f.declutter=1; f.xwind=true;}
        if((i>=8 && i<=11) || i==22 || i==23 || i==28) {
            f.armed.clear(); s.on_ground=true; s.vy_fps=s.vs_fpm=s.radio_alt_ft=0;
            s.gs_kt=s.ias_kt=i==8?100:i==9?85:i==10?38:120;
            f.phase=i<=9?Phase::Rollout:i==10?Phase::Taxi:Phase::Takeoff;
            f.fma={i==11?L"MAN TOGA  SRS     RWY":L"          ROLL OUT   CAT 1",L"",L""};
            f.p.yaw=.25; f.p.brake=2;
            s.pitch_deg=0;
            f.p.takeoff=i==11; f.p.v1=126; f.p.vr=135; f.p.v2=151;
            if(i==11 || i>=22) {
                s.hdg_mag=0; s.hdg_true=s.trk_true=357;
            }
            if(i>=22) {
                f.p.takeoff=true;
                f.p.v1=i==22?140:113; f.p.vr=i==22?145:130; f.p.v2=i==22?150:138;
                s.gs_kt=i==22?39:67; s.ias_kt=i==22?40:62;
                f.fma={i==22?L"1FD2":L"MAN TOGA  SRS     RWY",L"",L""};
                if(i==28) {
                    s.gs_kt=39; s.ias_kt=40;
                    f.fma={L"MAN       SRS     RWY                   ",
                           L"TOGA      CLB     NAV               1FD2",
                           L"                                   A/THR"};
                    f.armed=L"          CLB     NAV";
                    f.athrArmed=true;
                    f.p.boxThr=false;
                }
                port::PhaseLogic startup;
                int selection=0;
                startup.apply(f,selection);
                if(f.phase!=(i==22?Phase::Taxi:Phase::Takeoff)) return 65;
            }
        }
        if(i==12) { f.p.iasOK=f.p.attOK=f.p.hdgOK=f.p.altOK=false; f.ls=false; }
        if(i==13) {f.p.flap=0;f.p.gd=162;f.p.vfe=174;f.p.stdBaro=true;}
        if(i==14 || i==26) {
            using namespace port;
            hud.guidance={};
            Collimator{}.prepare(f);
            f.glass.clear();
            f.airport="ZUCK"; f.runway="02L";
            const auto& r=runways.rows.at(runways.index.at("ZUCK02L"));
            const double distance=r.length*.5+2750;
            auto pos=offset_latlon(r.lat,r.lon,-distance*std::sin(rad(r.hdg)),-distance*std::cos(rad(r.hdg)));
            s.lat=pos.x; s.lon=pos.y;
            s.hdg_true=r.hdg-1.6; s.hdg_mag=17; s.trk_true=r.hdg-1;
            s.radio_alt_ft=525; s.ind_alt_ft=s.alt_ft=r.alt_m/.3048+s.radio_alt_ft;
            s.pitch_deg=-1; f.pitchOrder=1.3; f.bankOrder=0;
            f.ls=false; f.ap=f.fd=true;
            f.p.loc=f.p.gs=f.p.course=f.p.slope=f.p.freq=f.p.dme=absent;
            f.p.ident.clear();
            // Source the needles through the same validity checks as the
            // plugin. Manual flight must not inherit FINAL APP from case 14.
            Mock npaSource;
            npaSource.inputs={{"AirbusFBW/NPAScalesCapt",1},{"AirbusFBW/NPAValid",1},
                {"sim/cockpit/radios/gps_fromto",1},{"sim/cockpit/radios/gps_has_glideslope",1},
                {"sim/cockpit2/radios/indicators/gps_hdef_dots_pilot",-.8},
                {"sim/cockpit/radios/gps_vdef_dot",.5}};
            Pfd sampled;
            sampled.read(npaSource);
            f.p.npa=sampled.npa; f.p.npaValid=sampled.npaValid;
            f.p.ldev=sampled.ldev; f.p.vdev=sampled.vdev;
            if(f.p.ldev!=-.8 || f.p.vdev!=.5) return 177;
            if(i==26) {
                f.ap=f.fd=false;
                f.fma={L"SPEED",L"",L"                         RADIO 200 A/THR "};
                f.armed.clear();
                setNpaGuidance(f,"SPEED",GpsPrimary::Unknown);
            } else {
                f.fma={L"SPEED    FINAL APP                  AP1  ",L"                                   1 FD 2",L"                         RADIO 200 A/THR "};
                f.armed.clear();
                setNpaGuidance(f,"SPEED    FINAL APP    AP1",GpsPrimary::Unknown);
                if(!f.p.npa || runways.select(f)) return 163;
                auto q=f;
                setNpaGuidance(q,"FINAL APP",GpsPrimary::Lost);
                if(q.gps || std::isfinite(q.p.ldev) || std::isfinite(q.p.vdev)) return 165;
                q=f; q.ls=true;
                auto check=[&](double radio,double baro,double dh,double mda) {
                    q.s.radio_alt_ft=radio; q.s.ind_alt_ft=baro; q.dh=dh; q.mda=mda;
                    return runways.select(q)!=nullptr;
                };
                if(!check(201,1510,200,0) || check(200,1500,200,0) ||
                   !check(300,1801,0,1800) || check(600,1800,0,1800) ||
                   !check(31,1900,0,0) || check(30,1900,0,0)) return 164;
            }
        }
        if(i==15) { f.p.flap=.25; f.p.vs=162; f.p.vfe=174; }
        if(i==16) { f.p.flap=.5; f.p.vf=159; f.p.vfe=174; f.p.altitude=1640; }
        if(i==17) {
            f.p.stallMode=true; f.p.stall=119; f.p.vmo=168;
            f.p.loc=1.2; f.p.gs=1.3; f.fma[0]=L"SPEED    G/S      LOC     CAT 3";
        }
        if(i==18) {f.taxiReduced=true; f.phase=Phase::Taxi; s.on_ground=true; s.gs_kt=16;s.vy_fps=0;s.pitch_deg=0;}
        if(i==19) {f.ls=false;f.p.altitude=3000;f.p.vls=126;f.p.flap=.75;f.p.vf=151;f.p.vfe=171;}
        if(i==20 || i==21) {
            s.ias_kt=256.9; s.gs_kt=333; s.mach=.54;
            s.ind_alt_ft=s.alt_ft=16000; s.radio_alt_ft=15000;
            s.vs_fpm=1800; s.vy_fps=30; s.pitch_deg=-6;
            f.gear=f.ls=false; f.p.flap=0; f.p.vmax=350;
            f.p.speed=291; f.p.managed=i==20; f.p.altitude=30000;
            f.fma={L"THR CLB   CLB     NAV",L"",L""};
            f.armed.clear();
            auto prior=s;
            prior.ias_kt+=i==20?-1.1:1.1;
            hud.model.update(prior,f.time-.2);
        }
        if(i==24) {
            f.phase=Phase::Takeoff; s.radio_alt_ft=40; s.vs_fpm=1500; s.vy_fps=25;
            s.pitch_deg=-10; f.p.takeoff=true; f.p.v2=150;
            f.fma={L"MAN TOGA  SRS     RWY TRK",L"",L""}; f.armed.clear();
        }
        if(i==25) {
            f.phase=Phase::Rejected; s.on_ground=true; s.radio_alt_ft=s.vs_fpm=s.vy_fps=0;
            s.pitch_deg=0; s.gs_kt=s.ias_kt=92; f.p.brake=3;
            f.fma={L"MAN BRK",L"",L""}; f.armed.clear();
            auto prior=f; prior.simTime-=.5; prior.s.gs_kt+=4;
            hud.guidance.update(prior);
        }
        if(i==27) { f.goAround=true; s.vs_fpm=1500; s.vy_fps=25; s.radio_alt_ft=25;
            f.fma={L"MAN TOGA  SRS     GA TRK",L"",L""}; f.armed.clear(); }
        if(i>=33 && i<=36) {
            f.ls=f.gear=false;
            f.p.metric=true;
            f.p.stdBaro=f.p.fl=i<35;
            f.p.altManaged=f.p.altConstraint=i==35;
            f.xwind=i==36;
            s.ind_alt_ft=s.alt_ft=i<35?27040:7000;
            s.radio_alt_ft=5000; s.baro_mb=1009;
            f.p.altitude=i==33?32000:i==34?25000:i==35?4930:7000;
            f.p.targetM=i==33?9750:i==34?7620:port::absent;
            f.p.currentM=i<35?8240:2130;
        }
        if(i>=29 && i<=32) {
            f.fd=false;
            f.iasRateKtsSec=i==29?0:i==30?1:i==31?-1:8;
            auto prior=f;
            prior.simTime-=.5;
            prior.s.gs_kt+=2;
            hud.guidance={};
            hud.guidance.update(prior);
        }
        if(i==37 || i==38) {
            f.gear=false; f.ls=false; f.p.altitude=5000;
            s.ind_alt_ft=4420; f.simTime=i==37?38.1:39.2;
            if(i==37) {
                auto prior=f; prior.simTime=37.9; prior.s.ind_alt_ft=4100;
                hud.guidance.update(prior);
            }
        }
        if(i>=39 && i<=42) {
            hud.guidance={};
            s.on_ground=true;
            s.radio_alt_ft=s.vs_fpm=s.vy_fps=s.pitch_deg=0;
            s.hdg_true=17; s.hdg_mag=19; s.trk_true=197;
            s.gs_kt=s.ias_kt=0;
            f.ls=false; f.p.loc=port::absent;
            f.phase=Phase::Taxi; f.taxiReduced=i==40;
            f.p.speed=100; f.p.altitude=100;
            s.wind_kt=s.wind_dir=port::absent;
            if(i>=41) {
                s.trk_true=s.hdg_true; s.gs_kt=s.ias_kt=93;
                f.p.brake=3; f.p.altitude=27600;
                f.phase=i==41?Phase::Takeoff:Phase::Rejected;
                f.fma={i==41?L"MAN       SRS     RWY":L"",i==41?L"TOGA      CLB     NAV               1FD2":L"          CLB     NAV               1FD2",i==41?L"                                   A/THR":L""};
                f.athrArmed=i==41;
                f.armed=L"          CLB     NAV";
                f.p.takeoff=i==41; f.p.v1=113; f.p.v2=138; f.p.vr=135;
                if(i==41) {f.p.loc=0; f.p.yaw=.32;}
                auto prior=f; prior.simTime-=.5; prior.s.gs_kt+=i==41?-4:10;
                hud.guidance.update(prior);
            }
        }
        if(i>=43 && i<49) {
            // Paired normal, D1 and D2 views with identical inputs per pair.
            hud.guidance={};
            f.gear=f.ls=f.fmsApproach=false;
            f.ap=f.fd=true; f.bankOrder=0; f.pitchOrder=2.5;
            port::Collimator{}.prepare(f);
            f.glass.clear();
            s.pitch_deg=-2.5; s.bank_deg=0;
            s.ind_alt_ft=s.alt_ft=27600; s.radio_alt_ft=10000;
            s.ias_kt=292; s.gs_kt=495; s.mach=.75;
            s.vy_fps=s.vs_fpm=0;
            s.hdg_mag=s.hdg_true=i<45?299.5:264.5;
            s.trk_true=s.hdg_true+(i<45?5.5:-.5);
            s.wind_dir=268; s.wind_kt=69;
            f.iasRateKtsSec=0;
            f.p.altitude=27600; f.p.stdBaro=f.p.fl=true;
            f.p.speed=i==43 || i==44?299:292; f.p.vmax=340; f.p.flap=0;
            f.p.loc=f.p.gs=port::absent;
            f.fma={L"SPEED    ALT CRZ    NAV             AP1  ",
                   L"                                   1 FD 2",
                   L"                                   A/THR "};
            f.armed.clear();
            port::PhaseLogic cruise;
            cruise.phase=Phase::Flight;
            int selection=(i-43)/2;
            f.xwind=i%2==0;
            cruise.apply(f,selection);
            if(f.declutter!=selection || f.xwind!=(i==44 || i==46)) return 124;
        }
        if(i>=49 && i<63) {
            // IZW final and touchdown. Each X-WIND pair shares aircraft state.
            const bool roll=i>=61, flare=i>=55 && !roll;
            hud.guidance={};
            port::Collimator{}.prepare(f);
            f.glass.clear();
            const auto& r=runways.rows.at(runways.index.at("ZUUU02L"));
            f.airport="ZUUU"; f.runway="02L";
            f.dh=0; f.mda=1820; f.ap=f.fd=f.autoland=true;
            if(roll) {
                f.p.spoilers=true;
                f.p.reversers[0]=i==61?port::Pfd::Reverse::Transit:port::Pfd::Reverse::Deployed;
                f.p.reversers[1]=i==61?port::Pfd::Reverse::Failed:port::Pfd::Reverse::Deployed;
            }
            f.p.brake=1; f.p.yaw=.015; f.bankOrder=0;
            f.p.ident=L"IZW"; f.p.freq=111.10; f.p.slope=3;
            f.p.course=24; f.p.dme=roll?.4:flare?.1:3.2;
            f.p.loc=i<55?-.19:0; f.p.gs=i<55?.05:.18;
            s.hdg_true=r.hdg-(i<55?1.45:0); s.hdg_mag=24+s.hdg_true-r.hdg;
            s.trk_true=r.hdg-(i<55?.7:0);
            const double dist=r.length*.5+5230;
            s.lat=r.lat-dist*std::cos(birdie::rad(r.hdg))/110850;
            s.lon=r.lon-dist*std::sin(birdie::rad(r.hdg))/96000;
            s.on_ground=roll; s.radio_alt_ft=roll?-1:flare?30:970;
            s.ind_alt_ft=roll?1620:flare?1660:2600;
            s.alt_ft=r.alt_m/.3048+s.radio_alt_ft;
            s.pitch_deg=roll?-1:flare?-3.25:-.4;
            f.pitchOrder=-s.pitch_deg;
            s.vs_fpm=roll?0:-715; s.vy_fps=s.vs_fpm/60;
            s.ias_kt=roll?109:flare?127:142; s.gs_kt=roll?116:s.ias_kt;
            s.wind_dir=i<55?326:205; s.wind_kt=flare?5:3; s.baro_mb=1005;
            f.p.altitude=4900; f.p.speed=i<55?130:127;
            f.p.vls=115; f.p.prot=102; f.p.alpha=99; f.p.vmax=186;
            f.iasRateKtsSec=i<55?-3.2:0;
            f.fma={roll?(i==61?L"            ROLL OUT      CAT 3    AP1+2 ":L"BRK LO      ROLL OUT      CAT 3    AP1+2 "):
                   flare?L"THR IDLE     FLARE        CAT 3    AP1+2 ":L"SPEED    G/S      LOC     CAT 3    AP1+2 ",
                   L"                            DUAL   1 FD 2",
                   roll?L"                         BARO 1820       ":L"                         BARO 1820 A/THR "};
            f.armed.clear();
            port::PhaseLogic logic;
            logic.phase=Phase::Flight; logic.last=f.simTime-.5;
            int selection=roll?i-61:((i-49)%6)/2;
            f.xwind=i%2==0;
            logic.apply(f,selection);
            if(roll) {
                auto prior=f; prior.simTime-=.5; prior.s.gs_kt+=2;
                hud.guidance.update(prior);
            }
        }
        if(i>=63 && i<=70) {
            hud.guidance={};
            port::Collimator{}.prepare(f);
            f.glass.clear();
            f.p.altitude=i==65?6000:i==66?4600:4900;
            s.ind_alt_ft=s.alt_ft=4850;
            f.p.metric=i==63;
            f.p.altManaged=i!=64;
            f.p.altConstraint=i==66;
            if(i==66) {f.fma[1]=f.armed=L"         ALT";f.p.marker=L"MM";}
            if(i==67) {f.p.gs=f.p.loc=port::absent;f.mda=4900;f.dh=0;}
            if(i==68) {f.ls=false;f.p.npa=true;f.p.ldev=3;f.p.vdev=-3;f.p.headingTarget=315;}
            if(i==70) {
                f.ls=false;f.gps=false;f.p.trkFpa=true;
                f.fma[0]=L"SPEED    FPA      TRK";
                f.p.selectedFpa=-3.2;
                auto prior=f;prior.p.selectedFpa=-3.;prior.simTime-=.1;
                hud.guidance.update(prior);
            }
            if(i==69) {s.ind_alt_ft=-200;f.p.altitude=2000;f.p.profile=1000;}
        }
        f.geometry.reset();
        if(i==88 || i==89) {
            using namespace port;
            Collimator{}.prepare(f); f.glass.clear(); hud.guidance={};
            f.airport="ZUUU"; f.runway="02L"; f.procedure="R02L";
            f.p.ident.clear(); f.fma={L"THRIDLE   DES     NAV",L"ALT",L""}; f.armed=L"ALT";
            f.toliss=true; f.flsId="ZUUU02L"; f.fd=false;
            const auto& r=runways.rows.at(runways.index.at(f.flsId));
            double d=(i==88?12.8:17.3)*1852;
            Vec2 axis{std::sin(rad(r.hdg)),std::cos(rad(r.hdg))};
            auto pos=offset_latlon(r.lat,r.lon,-(d+r.length*.5)*axis.x,-(d+r.length*.5)*axis.y);
            s.lat=pos.x; s.lon=pos.y; s.trk_true=s.hdg_true=r.hdg;
            s.radio_alt_ft=s.agl_ft=d*std::tan(rad(3.))/.3048;
            s.ind_alt_ft=s.alt_ft=r.alt_m/.3048+s.agl_ft;
            f.p.pitch=-s.pitch_deg; f.p.bank=f.p.drift=0; f.p.fpa=-3;
            f.flsAnchor=FlsAnchor{{d*axis.x,d*axis.y},r.hdg,false};
            f.procedureFpa=-3; f.p.loc=f.p.gs=0;
        }
        if(i>=90) {
            hud.guidance={};
            port::Collimator{}.prepare(f); f.glass.clear();
            f.toliss=true; f.p.pitch=-s.pitch_deg; f.p.bank=-s.bank_deg; f.p.drift=0; f.p.fpa=0;
            if(i==90) {
                s.on_ground=true; s.vy_fps=s.vs_fpm=s.radio_alt_ft=0; s.pitch_deg=0; s.bank_deg=0;
                f.p.pitch=0; f.p.bank=0;
                s.gs_kt=67; s.ias_kt=62; s.hdg_mag=0; s.hdg_true=s.trk_true=357;
                f.phase=Phase::Takeoff; f.fd=f.ap=false; f.p.takeoff=true;
                f.p.v1=113; f.p.vr=130; f.p.v2=138;
                f.fma={L"MAN TOGA  SRS     RWY",L"",L""};
                auto prior=f; prior.simTime-=.5; prior.s.gs_kt=65;
                hud.guidance.update(prior);
            } else if(i==91) {
                s.on_ground=true; s.vy_fps=s.vs_fpm=s.radio_alt_ft=0; s.pitch_deg=0; s.bank_deg=0;
                f.p.pitch=0; f.p.bank=0;
                s.gs_kt=105; s.ias_kt=108; s.hdg_mag=0; s.hdg_true=s.trk_true=357;
                f.phase=Phase::Rollout; f.p.brake=2; f.p.spoilers=true;
                f.p.reversers[0]=f.p.reversers[1]=port::Pfd::Reverse::Deployed;
                f.fma={L"BRK MED   ROLL OUT  CAT 3",L"",L""};
                auto prior=f; prior.simTime-=.5; prior.s.gs_kt=114;
                hud.guidance.update(prior);
            } else if(i>=92 && i<=94) {
                s.radio_alt_ft=120; s.ind_alt_ft=s.alt_ft=120;
                s.pitch_deg=i==93?-11.0:-10.2; f.p.pitch=-s.pitch_deg;
                s.bank_deg=0; f.p.bank=0; f.p.fpa=-2; f.declutter=i==94?2:0;
                f.phase=Phase::Flight; f.gear=true; f.fmsApproach=true; f.goAround=false;
            } else if(i==95) {
                f.ls=false; f.p.npa=true; f.p.ldev=f.p.vdev=port::absent;
                f.fma={L"SPEED    FINAL APP  AP1",L"",L""};
            } else if(i==96) {
                f.ls=true; f.fmsApproach=true; f.p.betaTarget=true; s.beta_deg=2.0;
                f.p.drift=s.trk_true-s.hdg_true;
                f.fma={L"SPEED    G/S      LOC",L"FINAL APP",L""};
                f.armed=L"FINAL APP";
            } else if(i==97 || i==98) {
                using namespace port;
                // CSN 24508 fig 131/137: GLS approach (EDDF J07CZ, G07P, ch 31023).
                // Inject stale ILS ident/slope and omit VHF station to verify GLS isolation.
                const auto& r=runways.rows.at(runways.index.at("EDDF07C"));
                const double d=2.5*1852.;
                const Vec2 axis{std::sin(rad(r.hdg)),std::cos(rad(r.hdg))};
                const auto pos=offset_latlon(r.lat,r.lon,-(d+r.length*.5)*axis.x,-(d+r.length*.5)*axis.y);
                s.lat=pos.x; s.lon=pos.y; s.hdg_true=s.trk_true=69.642; s.hdg_mag=66.;
                s.pitch_deg=-2.5; s.bank_deg=0;
                s.radio_alt_ft=s.agl_ft=d*std::tan(rad(3.))/.3048;
                s.ind_alt_ft=s.alt_ft=r.alt_m/.3048+s.agl_ft;
                f.p.pitch=-s.pitch_deg; f.p.bank=0; f.p.drift=0; f.p.fpa=-3.;
                f.airport="EDDF"; f.runway="07C"; f.procedure="J07CZ"; f.procedureFpa=-3.;
                f.ndGls=true; f.glsIdent=L"G07P"; f.glsChannel=31023; f.glsCourse=69.642;
                f.p.freq=port::absent; f.p.ident=L"IFNW"; f.p.course=port::absent; f.p.slope=3.5; f.p.dme=2.5;
                f.p.loc=0; f.p.gs=i==98?port::absent:0; f.p.gsUnavailable=i==98;
                f.ls=true; f.fmsApproach=true; f.gear=true; f.phase=Phase::Flight; f.declutter=0;
                f.fma={L"SPEED    G/S      LOC     CAT 1     AP1  ",L"                                    1FD2 ",L"                          DH 200    A/THR"};
                f.armed.clear();
            } else if(i==99 || i==100) {
                s.on_ground=true; s.vy_fps=s.vs_fpm=s.radio_alt_ft=0;
                s.pitch_deg=i==100?-11.0:-9.5; f.p.pitch=-s.pitch_deg;
                s.bank_deg=0; f.p.bank=0;
                s.gs_kt=134; s.ias_kt=132; s.hdg_mag=0; s.hdg_true=s.trk_true=357;
                f.phase=Phase::Takeoff; f.fd=true; f.ap=false; f.p.takeoff=true;
                f.p.v1=113; f.p.vr=130; f.p.v2=138;
                f.declutter=0; f.ls=false; f.fmsApproach=false; f.goAround=false;
                f.fma={L"MAN TOGA  SRS     RWY",L"",L""};
                f.armed.clear();
            } else if(i==101 || i==102) {
                // Non-metric MINIMUM with managed target altitude below the tape (normal and xwind).
                hud.guidance={};
                port::Collimator{}.prepare(f); f.glass.clear();
                f.phase=Phase::Flight; f.declutter=0; f.xwind=i==102;
                f.ls=false; f.gear=true; f.goAround=false; f.p.metric=false; f.p.stdBaro=true;
                s.on_ground=false; s.ind_alt_ft=s.alt_ft=4850; s.radio_alt_ft=800;
                f.p.altitude=3000; f.p.altManaged=true; f.p.altConstraint=false;
                f.mda=4900; f.dh=0;
                f.fma={L"SPEED    DES      NAV",L"",L""};
                f.armed.clear();
            } else if(i>=103 && i<=105) {
                // CSN 13266 #23 (A320 Message Zone): PULL UP, STALL STALL, DISCONNECT AP FOR LDG.
                hud.guidance={};
                port::Collimator{}.prepare(f); f.glass.clear();
                f.toliss=true; f.phase=Phase::Flight; f.declutter=i==105?2:0; f.xwind=false;
                f.ls=false; f.gear=true; f.goAround=false; f.ap=true; f.fd=true;
                s.on_ground=false; s.radio_alt_ft=120; s.ind_alt_ft=s.alt_ft=1200;
                s.pitch_deg=-2.5; f.p.pitch=2.5; s.bank_deg=0; f.p.bank=0;
                s.ias_kt=f.p.captIas=138; f.p.iasOK=true; f.p.altOK=true; f.p.attOK=true; f.p.hdgOK=true;
                f.p.gpwsPullUp=i==103;
                f.p.stallWarning=i==104;
                f.p.stallMode=false; f.p.stall=port::absent;
                f.fma={L"SPEED    G/S      LOC     CAT 1     AP1  ",L"",L""};
                f.armed.clear();
            }
        }
        if(auto r=runways.select(f)){
            f.geometry=port::projectApproach(s,*r,{},world);
            if(f.ls && i!=97 && i!=98) f.geometry->station=f.geometry->centre;

        }
        if((i>=71 && i<=73) || (i>=81 && i<=87)) {
            // CSN 24508 fig 135: wings level, 80 ft, runway subtends 5.7 degrees.
            port::Collimator{}.prepare(f); f.glass.clear();
            hud.guidance={};
            f.fd=f.ap=false;f.dh=0;f.mda=0;
            f.armed.clear();f.fma={};
            s.pitch_deg=-2.5;s.hdg_mag=317;s.trk_true=s.hdg_true=317;
            s.radio_alt_ft=s.agl_ft=s.alt_ft=s.ind_alt_ft=80;
            s.vy_fps=-s.gs_kt*1.68781*std::tan(birdie::rad(.9)); s.vs_fpm=s.vy_fps*60;
            f.p.speed=s.ias_kt; f.p.slope=3; f.p.course=317;
            f.p.gs=i==71?-1.45:i==72?0:.55; f.p.loc=0;
            birdie::Runway r; r.hdg=317; r.width=38; r.length=3000;
            double d=r.length*.5+376;
            birdie::Vec2 centre{d*std::sin(birdie::rad(r.hdg)),d*std::cos(birdie::rad(r.hdg))};
            f.geometry=port::ApproachGeometry{r,centre,centre};
        }
        if(i>=84 && i<=87) {
            f.ls=i==85; f.ndIls=i<=85;
            if(i<=85) f.armed=L"LOC G/S";
            if(i==85) { f.p.gs=port::absent; f.p.gsUnavailable=true; }
            if(i>=86) f.p.vor={i==86?1:2,i==86?L"TOU":L"",115.25,port::absent,5.5};
        }
        if(i>=81 && i<=83) {
            f.airport="ZUUU"; f.runway="02L"; f.procedure=i==82?"D02L":"R02L";
            f.procedureFpa=-3.; f.p.gs=0; f.p.course=95; f.p.freq=110.3;
            f.fma[0]=L"F-G/S    F-LOC";
            if(i==83) {
                f.toliss=f.ls=true; f.p.npa=false; f.ndIls=false;
                f.p.pitch=-s.pitch_deg; f.p.bank=-s.bank_deg; f.p.drift=0; f.p.fpa=-.9;
                f.flsId="ZUUU02L"; f.fma={L"THRIDLE   DES     NAV",L"ALT",L""}; f.armed=L"ALT";
                f.p.captainGs=-1.2252656; f.p.captainLoc=-2.5;
                port::selectCaptainVertical(f);
                if(port::flsGuidance(f) || port::landingMode(f)!=port::LandingMode::Floc ||
                   f.p.gs!=f.p.captainGs || f.p.loc!=f.p.captainLoc) return 248;
                auto q=f;
                q.procedure.clear(); q.p.ident.clear();
                if(!port::flsIndicated(q)) return 249;
                q.runway="02R";
                if(port::flsIndicated(q)) return 250;
                q=f; q.procedure="I02L";
                if(port::flsIndicated(q)) return 251;
                q=f; q.procedure="L02L";
                if(port::landingMode(q)!=port::LandingMode::LocFls) return 252;
                q=f; q.ls=false;
                if(port::flsIndicated(q)) return 253;
                q=f; q.p.npa=true;
                if(port::flsIndicated(q)) return 254;
            }
            if(i!=83) {
                const double d=i==82?245.:376.;
                f.flsAnchor=port::FlsAnchor{{d*std::sin(birdie::rad(317.)),d*std::cos(birdie::rad(317.))},317.,i==82};
            }
        }
        if(i>=74 && i<=80) {
            using namespace port;
            Collimator{}.prepare(f); f.glass.clear();
            hud.guidance={};
            f.armed.clear(); f.fma={}; f.geometry.reset();
            f.ls=i<78 || i==80; f.fd=f.ap=false; f.p.trkFpa=false;
            f.p.loc=i==75?2.4:-1.3;
            if(i<78 || i==80) {
                f.p.gs=i==80?absent:i==75?-2.4:-1.2;
                f.p.course=s.hdg_mag+2;
                f.p.freq=i==74?absent:110.3;
            }
            f.fma[0]=(i<76 || i==80)?L"F-G/S    F-LOC":i==76?L"F-G/S    LOC":i==77?L"LOC B/C":L"";
            if(i==78 || i==79) {
                f.procedure=i==78?"R02L":"D02L";
                f.procedureFpa=-3.2;
                if(finalFpa(f)!=(i==78?-3.2:-3.)) return 220;
            } else if(landingMode(f)!=((i<76 || i==80)?LandingMode::Floc:i==76?LandingMode::LocFls:LandingMode::BackCourse))
                return 221;
        }
        if (!hud.render(f,pixels)) { std::wcerr << hud.renderer.error(); return 2; }
        if(i==70 && (!port::showFinalFpa(f,hud.guidance) || hud.guidance.fpaUntil<=f.simTime)) return 188;
        if(i==3) {
            // Fixed camera. Compare only the approach region with individual cues removed.
            auto sample=f;
            sample.geometry->station.reset();
            std::vector<uint8_t> noAxis,noBars,withBars;
            if(!hud.render(sample,noAxis)) return 178;
            auto changed=[&](const auto& a,const auto& b,int x0,int x1,int y0,int y1) {
                int count=0;
                for(int y=y0;y<y1;y++) for(int x=x0;x<x1;x++) {
                    int k=4*(y*f.width+x)+1;
                    if(a[k]>b[k]+60) ++count;
                }
                return count;
            };
            if(changed(pixels,noAxis,632,648,339,380)>0 ||
               changed(pixels,noAxis,624,650,405,470)<35) return 179;
            sample.p.gs=port::absent;
            if(!hud.render(sample,noBars)) return 180;
            // Stay on the pavement at this range. Larger positive errors fall short.
            for(double dots:{-.65,0.,.25}) {
                sample.p.gs=dots;
                if(!hud.render(sample,withBars)) return 181;
                const int y=int(std::lround(373.5+17.7*dots));
                // At this range the left/right limits are about 9-14 px
                // from centre. Check both inward strokes and both clear margins.
                if(!changed(withBars,noBars,624,637,y-2,y+3) ||
                   !changed(withBars,noBars,641,656,y-2,y+3) ||
                   changed(withBars,noBars,620,658,y-2,y+3)<12 ||
                   changed(withBars,noBars,604,620,y-2,y+3) ||
                   changed(withBars,noBars,658,676,y-2,y+3)) return 182;
            }
            std::cout<<"LOC ends at threshold, G/S bars above, aligned and below LS OK\n";
        }
        if(i==14 || i==26) {
            if(f.geometry || port::showFinalFpa(f,hud.guidance)!=(i==26)) return 171;
        }
        if((i==37 || i==38) && (hud.guidance.alert!=Alert::Pulse ||
           hud.guidance.altitudeFrameBright(f.simTime)!=(i==37))) return 119;
        if(i>=29 && i<=32) {
            const double expected[]={0,25,-25,150};
            if(std::abs(hud.guidance.energyDegrees(false)*26.2-expected[i-29])>1e-6) return 68;
        }
        if(hud.settings.show_glide) return 112;
        if((i==3 || i==6) && !port::showFinalFpa(f,hud.guidance)) return 60;
        if(i==6 && !hud.guidance.showDirector) return 113;
        if((i==24 || i==27) && (hud.guidance.flare || port::showFinalFpa(f,hud.guidance))) return 61;
        if((i==4 || i==5) && port::showFinalFpa(f,hud.guidance)) return 114;
        if(i==25 && hud.guidance.accel>=0) return 62;
        if(i==22 || i==28 || i>=39) {
            // Cruise uses the plugin's full 1280x1024 angular canvas.
            auto lit=[&](int left,int top,int right,int bottom) {
                int count=0;
                for(int y=top;y<bottom;y++) for(int x=left;x<right;x++)
                    if(pixels[(y*1280+x)*4+1]>100) ++count;
                return count;
            };
            if(i==90) {
                // Takeoff roll with FD off: FPV ring/wings/tail hidden relative to FD on; energy carets still drawn.
                auto withFd=f; withFd.fd=true;
                std::vector<uint8_t> fdPixels;
                if(!hud.render(withFd,fdPixels)) return 263;
                int diff=0;
                for(int y=296;y<346;++y) for(int x=592;x<688;++x) {
                    int k=(y*1280+x)*4+1;
                    if(fdPixels[k]>100 && pixels[k]<40) ++diff;
                }
                const int caret=lit(566,150,600,340);
                if(diff<100 || caret<15) {
                    std::cerr<<"i=90 diff="<<diff<<" caret="<<caret<<" accel="<<hud.guidance.accel<<'\n';
                    return 263;
                }
            }
            if(i==91) {
                // Reverser R boxes follow FPV wings (around y=284), not fixed y=213; DECEL under speed tape.
                const int oldR=lit(595,197,685,229), newR=lit(595,268,685,300), decel=lit(100,708,182,732);
                if(oldR>0 || newR<150 || decel<60) {
                    std::cerr<<"i=91 oldR="<<oldR<<" newR="<<newR<<" decel="<<decel<<" accel="<<hud.guidance.accel<<'\n';
                    return 264;
                }
            }
            if(i==92 || i==93 || i==94) {
                const bool visible=port::tailStrikeVisible(f);
                if(!visible || hud.settings.show_att!=(i!=94 || visible)) {
                    std::cerr<<"i="<<i<<" visible="<<visible<<" show_att="<<hud.settings.show_att<<'\n';
                    return 265;
                }
                // Apex sits at 11.7 + pitch_deg degrees above boresight y=329.
                const int apexY=int(std::lround(329.143-(11.7+s.pitch_deg)*36.5714));
                const int chev=lit(606,apexY-42,674,apexY+2);
                if(chev<150) {
                    std::cerr<<"i="<<i<<" apexY="<<apexY<<" chev="<<chev<<'\n';
                    return 266;
                }
                if(i==93) {
                    if(hud.guidance.tailStrikeAt<0 || hud.guidance.tailStrikeBright(f.simTime+1.5)) return 267;
                }
                if(i==94) {
                    auto safe=f; safe.s.pitch_deg=-9.0;
                    if(port::tailStrikeVisible(safe)) return 268;
                }
            }
            if(i==95) {
                // Invalid NPA deviations show L/DEV and V/DEV fault flags instead of empty dots.
                const int lflag=lit(600,805,680,835), vflag=lit(985,455,1015,570);
                if(lflag<80 || vflag<80) {
                    std::cerr<<"i=95 lflag="<<lflag<<" vflag="<<vflag<<'\n';
                    return 269;
                }
            }
            if(i==96) {
                // Conflict L/DEV, V/DEV warnings with LS on + FINAL, and filled beta target + text.
                // fmsApproach sets roll_dy=0.4 deg (+14.6 px), so the trapezoid sits around y=179..196.
                const int lw=lit(445,745,518,775), vw=lit(965,365,1035,392), bt=lit(646,183,658,192);
                if(hud.guidance.ldevConflictAt<0 || hud.guidance.vdevConflictAt<0 || lw<40 || vw<40) {
                    std::cerr<<"i=96 lAt="<<hud.guidance.ldevConflictAt<<" vAt="<<hud.guidance.vdevConflictAt
                             <<" lw="<<lw<<" vw="<<vw<<'\n';
                    return 270;
                }
                // Filled trapezoid under roll triangle (solid green pixels across its interior).
                if(bt<40) {
                    std::cerr<<"i=96 betaFill="<<bt<<'\n';
                    return 271;
                }
                // In D2, roll scale and beta target cue must both be suppressed.
                {
                    auto d2On=f; d2On.declutter=2; d2On.p.betaTarget=true;
                    auto d2Off=d2On; d2Off.p.betaTarget=false;
                    auto hOn=std::make_unique<port::Hud>(), hOff=std::make_unique<port::Hud>();
                    std::vector<uint8_t> pOn, pOff;
                    if(!hOn->renderer.init_offscreen() || !hOff->renderer.init_offscreen() ||
                       !hOn->render(d2On,pOn) || !hOff->render(d2Off,pOff) ||
                       hOn->settings.show_roll || pOn!=pOff) {
                        std::cerr<<"i=96 D2 beta target leaked\n";
                        return 272;
                    }
                }
                // On ground takeoff with RWY+LOC+FD, betaTarget fills the yaw bar (no BETA TARGET text).
                {
                    auto toBase=f; toBase.s.on_ground=true; toBase.phase=Phase::Takeoff;
                    toBase.s.vy_fps=toBase.s.vs_fpm=toBase.s.radio_alt_ft=0;
                    toBase.s.pitch_deg=0; toBase.p.pitch=0; toBase.s.bank_deg=0; toBase.p.bank=0;
                    toBase.p.loc=0; toBase.p.yaw=0; toBase.fd=true; toBase.declutter=0;
                    toBase.fma={L"MAN TOGA  SRS     RWY",L"",L""}; toBase.armed.clear();
                    auto toBeta=toBase; toBeta.p.betaTarget=true;
                    auto toNorm=toBase; toNorm.p.betaTarget=false;
                    auto hBeta=std::make_unique<port::Hud>(), hNorm=std::make_unique<port::Hud>();
                    std::vector<uint8_t> pBeta, pNorm;
                    if(!hBeta->renderer.init_offscreen() || !hNorm->renderer.init_offscreen() ||
                       !hBeta->render(toBeta,pBeta) || !hNorm->render(toNorm,pNorm) || pBeta==pNorm) {
                        std::cerr<<"i=96 ground yaw bar fill missing\n";
                        return 273;
                    }
                }
            }
            if(i==97 || i==98) {
                if(!f.geometry || port::landingMode(f)!=port::LandingMode::Radio ||
                   !port::glsIndicated(f) || port::flsIndicated(f) ||
                   port::finalFpa(f)!=-3. || hud.guidance.ilsFreqAt>=0) return 279;
                if(i==97) {
                    int rows=0;
                    for(int y=560;y<760;++y) rows+=lit(620,y,650,y+1)>0;
                    const int info=lit(60,765,185,846);
                    if(!hud.guidance.stationFlag.empty() || info<150 || rows<150) {
                        std::cerr<<"i=97 info="<<info<<" rows="<<rows<<'\n';
                        return 280;
                    }
                } else {
                    const int glsFlag=lit(60,789,140,819), gsFlag=lit(985,480,1015,570);
                    if(hud.guidance.stationFlag!=L"GLS" || glsFlag<20 || gsFlag<40) {
                        std::cerr<<"i=98 glsFlag="<<glsFlag<<" gsFlag="<<gsFlag<<'\n';
                        return 281;
                    }
                }
            }
            if(i>=103 && i<=105) {
                const wchar_t* expected=i==103?L"PULL UP":i==104?L"STALL STALL":L"DISCONNECT AP FOR LDG";
                if(hud.guidance.message!=expected || lit(460,264,820,305)<100) {
                    std::wcerr<<L"i="<<i<<L" msg="<<hud.guidance.message<<L" lit="<<lit(460,264,820,305)<<L'\n';
                    return 289;
                }
                if(i==105) {
                    auto check=[&](const port::Frame& q,const std::wstring& want,int code) {
                        port::Guidance g; g.update(q);
                        if(g.message!=want) { std::wcerr<<L"msg check "<<code<<L" got "<<g.message<<L'\n'; return false; }
                        return true;
                    };
                    auto q=f; q.ap=false;
                    if(!check(q,L"",290)) return 290;
                    q=f; q.s.radio_alt_ft=150;
                    if(!check(q,L"",291)) return 291;
                    q=f; q.fma[0]=L"SPEED    G/S      LOC     CAT 3     AP1+2";
                    if(!check(q,L"",292)) return 292;
                    q.ls=true; q.fma[0]=L"SPEED    F-G/S    F-LOC   CAT 1     AP1  ";
                    if(!check(q,L"DISCONNECT AP FOR LDG",293)) return 293;
                    q.fma[0]=L"SPEED    F-G/S    F-LOC   CAT 3     AP1  ";
                    if(!check(q,L"DISCONNECT AP FOR LDG",294)) return 294;
                    q=f; q.p.stallWarning=true;
                    if(!check(q,L"STALL STALL",295)) return 295;
                    q.p.gpwsPullUp=true;
                    if(!check(q,L"PULL UP",296)) return 296;
                    q=f; q.ap=false; q.p.stallMode=true; q.p.stall=140; q.s.ias_kt=138;
                    if(!check(q,L"STALL STALL",297)) return 297;
                    q.s.ias_kt=142;
                    if(!check(q,L"",298)) return 298;
                    q=f; q.toliss=false; q.p.gpwsPullUp=true;
                    if(!check(q,L"PULL UP",299)) return 299;
                    q=f; q.toliss=false; q.p.stallWarning=true;
                    if(!check(q,L"STALL STALL",300)) return 300;
                    q=f; q.toliss=false; q.p.gpwsPullUp=false; q.p.stallWarning=false;
                    if(!check(q,L"DISCONNECT AP FOR LDG",301)) return 301;
                    q=f; q.p.stallWarning=true; q.p.windshear=true;
                    if(!check(q,L"WINDSHEAR",302)) return 302;
                    q=f; q.p.windshearAhead=true;
                    if(!check(q,L"W/S AHEAD",303)) return 303;
                    // Also verify readCalibra pulls A330 FWS stall/windshear and XP12 windshear_warning_systems.
                    struct MockAlertReader {
                        std::map<std::string,double> nums;
                        double number(const std::string& k,double d=port::absent) const {
                            auto it=nums.find(k); return it==nums.end()?d:it->second;
                        }
                        std::string layer(const std::string&) const { return {}; }
                    } mr;
                    mr.nums={{"sim/cockpit2/annunciators/GPWS",1},
                             {"laminar/A333/fws/aco_stall",1},
                             {"sim/cockpit2/annunciators/windshear_warning_systems",4}};
                    float bugs[12]{};
                    port::Pfd cp; cp.readCalibra(mr,bugs,false);
                    if(!cp.gpwsPullUp || !cp.stallWarning || cp.windshear || !cp.windshearAhead) return 304;
                    mr.nums["sim/cockpit2/annunciators/windshear_warning_systems"]=5;
                    cp={}; cp.readCalibra(mr,bugs,false);
                    if(!cp.windshear || cp.windshearAhead) return 305;
                }
            }
            if(i==101 || i==102) {
                // Verify MINIMUM is separated cleanly from the out-of-range managed target box below the tape.
                const int targetRow=i==101?lit(1040,697,1155,728):lit(1040,402,1155,433);
                const int gapRow=i==101?lit(1040,729,1155,736):lit(1040,434,1155,437);
                const int minRow=i==101?lit(1040,778,1155,803):lit(1040,438,1155,462);
                if(targetRow<100 || gapRow>0 || minRow<80) {
                    std::cerr<<"i="<<i<<" target="<<targetRow<<" gap="<<gapRow<<" min="<<minRow<<'\n';
                    return 288;
                }
            }
            if(i==99 || i==100) {
                // Ground takeoff rotation: aircraft reference stays visible at boresight alongside tailstrike V.
                const bool visible=port::tailStrikeVisible(f);
                const int apexY=int(std::lround(329.143-(11.7+s.pitch_deg)*36.5714));
                const int chev=lit(606,apexY-42,674,apexY+2);
                const int ref=lit(635,324,645,334);
                if(!visible || !hud.settings.show_att || chev<150 || ref<20) {
                    std::cerr<<"i="<<i<<" visible="<<visible<<" show_att="<<hud.settings.show_att
                             <<" apexY="<<apexY<<" chev="<<chev<<" ref="<<ref<<'\n';
                    return 282;
                }
                if(i==99 && hud.guidance.tailStrikeAt>=0) return 283;
                if(i==100) {
                    if(hud.guidance.tailStrikeAt<0 || hud.guidance.tailStrikeBright(f.simTime+1.5)) return 284;
                    auto other=f; other.toliss=false;
                    if(port::tailStrikeVisible(other)) return 285;
                    other=f; other.s.on_ground=false; other.s.radio_alt_ft=40;
                    if(port::tailStrikeVisible(other)) return 286;
                    for(auto p:{Phase::Taxi,Phase::Rollout,Phase::Rejected}) {
                        other=f; other.phase=p;
                        if(port::tailStrikeVisible(other)) return 287;
                    }
                }
            }
            if(i==88 || i==89) {
                if(!f.geometry) return 257;
                int rows=0;
                for(int y=645;y<750;++y) rows+=lit(637,y,644,y+1)>0;
                if(rows<35 || rows>90) return 258;
            }
            if(i>=84 && i<=87) {
                if((hud.guidance.reminderAt>=0)!=(i==84) ||
                   (hud.guidance.stationFlag==L"ILS")!=(i==85) ||
                   lit(64,790,190,817)<20) return 230+i-84;
                if(i==86) {
                    // Verify vertical separation: off-tape target (722) / Mach (752) / VOR1 (785..839).
                    auto mv=f; mv.s.mach=.724; mv.s.ias_kt=286; mv.p.speed=200;
                    mv.p.vor={1,L"GAO",114.7,port::absent,10.5};
                    std::vector<uint8_t> mp;
                    if(!hud.render(mv,mp)) return 234;
                    auto mlit=[&](int l,int t,int r,int b){
                        int c=0; for(int y=t;y<b;++y) for(int x=l;x<r;++x) c+=mp[(y*1280+x)*4+1]>100; return c;
                    };
                    if(mlit(100,698,185,722)<40 || mlit(100,722,185,729)>0 ||
                       mlit(100,729,185,752)<40 || mlit(60,752,200,765)>0 ||
                       mlit(60,765,200,840)<120) {
                        std::cerr<<"i=86 mv tgt="<<mlit(100,698,185,722)<<" g1="<<mlit(100,722,185,729)
                                 <<" mach="<<mlit(100,729,185,752)<<" g2="<<mlit(60,752,200,765)
                                 <<" vor="<<mlit(60,765,200,840)<<'\n';
                        return 234;
                    }
                    std::ofstream mf("hud_mach_vor.ppm",std::ios::binary);
                    mf << "P6\n1280 1024\n255\n";
                    for(size_t j=0;j<mp.size();j+=4)
                        for(int c:{2,1,0}) mf.put(char(mp[j+c]+(255-mp[j+3])*(30-c*8)/255));
                }
            }
            if(i>=81 && i<=83) {
                // The EP stops short of the threshold. No anchor must not
                // reuse the injected NAV1 station, frequency or DME.
                int rows=0;
                for(int y=645;y<750;++y) rows+=lit(637,y,644,y+1)>0;
                if(i==83) {
                    if(rows || lit(60,765,185,846)) return 222;
                } else if(rows<40 || rows>85 || lit(60,765,185,846)<150 ||
                          (lit(637,565,644,620)>20)!=(i==81)) return 223;
            }
            if(i>=71 && i<=73) {
                // CSN 24508: final FPA fixed, touchdown ticks travel along
                // the runway edges, and the LOC line starts at the threshold.
                const int barY=i==71?484:i==72?531:549;
                const int half=i==71?49:i==72?86:100;
                for(int side:{-1,1}) {
                    int x=640+side*half;
                    const int inside=x-side*12,outside=x+side*11;
                    if(lit(inside-8,barY-3,inside+8,barY+4)<31) return 189;
                    if(i!=72 && lit(outside-5,barY-2,outside+5,barY+3)) return 192;
                }
                if(lit(480,528,539,534)<90 || lit(741,528,800,534)<90) return 190;
                if(lit(637,542,643,553) || lit(637,564,643,729)<250 ||
                   lit(637,810,643,820) || lit(634,447,646,459)) return 191;
            }
            if(i==63 || i==64) {
                auto without=f;without.p.altitude=port::absent;
                std::vector<uint8_t> plain;
                if(!hud.render(without,plain)) return 185;
                for(int y=450;y<554;++y) for(int x=975;x<1024;++x) {
                    int k=4*(y*1280+x)+1;
                    if(plain[k]!=pixels[k]) return 186;
                }
                if(lit(1028,465,1043,523)<(i==63?350:60)) return 187;
            }
            if(i>=43 && i<49) {
                if(i==47) cruiseD2=pixels;
                if(i==48 && cruiseD2!=pixels) return 125;
                if((lit(1040,730,1140,800)>50)!=(i<47)) return 126; // STD
                if((lit(1109,232,1118,275)>30)!=f.xwind) return 127;
                if((lit(69,299,131,304)>90)!=(f.xwind || i>=47)) return 128;
                if((lit(280,16,1000,122)>100)!=(i<47)) return 129;
                if(i<47 && lit(1180,f.xwind?312:505,1222,f.xwind?323:516)<45) return 130;
                if(i<47 && !f.xwind && lit(65,418,128,423)>0) return 131;
            }
            if(i>=49 && i<63) {
                const bool roll=i>=61, flare=i>=55 && !roll;
                const int mode=roll?0:((i-49)%6)/2;
                const bool xw=!roll && mode!=2 && i%2==0;
                if(f.phase!=(roll?Phase::Rollout:flare?Phase::Flare:Phase::Flight) ||
                   f.declutter!=mode || f.xwind!=xw) return 132;
                if(bool(f.geometry)!=(i==49 || i==50) ||
                   port::showFinalFpa(f,hud.guidance)!=(i<51 || i==53 || i==54)) return 133;
                if(hud.guidance.pulse!=flare || hud.guidance.showDirector==roll) return 134;
                if(mode==2) {
                    if(i%2) landingD2=pixels;
                    else if(landingD2!=pixels) return 135;
                    if(lit(260,10,1020,124)>0 || lit(950,850,1050,890)>0) return 136;
                } else {
                    if(lit(roll?560:524,roll?609:775,roll?584:548,roll?633:798)<10) return 137; // LOC outer dot
                    if(!roll) {
                        int mid=xw?317:510;
                        if(lit(977,mid-3,1023,mid+4)<50 || lit(62,779,166,842)<140) return 138;
                        if(lit(280,57,412,63)<35) return 139; // Armed brake separator
                    } else if(hud.settings.show_alt || hud.settings.show_vs ||
                              hud.guidance.accel>=0 || lit(150,423,161,444)<10 ||
                              lit(235,515,302,605)<120) return 140;
                    if((flare || roll) && lit(570,21,710,26)<100) return 141;
                }
            }
            if(i==22 || i==28) {
                if((lit(360,60,920,155)>30)!=(i==28)) return 66;
                if(lit(530,548,600,576)<20 || lit(680,548,750,576)<20) return 67;
            }
            // GS zero with reversed raw track: FPV stem, chevrons; inverted T only in Taxi D1, no N/D.
            if(i==39 || i==40) {
                if(lit(636,240,644,254)<8 || lit(596,252,614,258)<3 ||
                   (lit(601,531,679,539)>55)!=(i==40) || lit(820,537,845,557)>0) return 120;
                if((lit(330,390,385,460)>20)!=(i==39)) return 121;
            }
            if(i==41 && (lit(350,243,376,258)<25 || lit(815,126,889,130)<20)) return 122;
            // Hard braking carries the arrow near bottom limit with unboxed RTO below its tip (no [MAX] box).
            if(i==42 && (hud.guidance.accel>-5 || lit(394,475,421,486)<40 || lit(425,440,470,480)>0)) return 123;
        }
        if (i==4 && (!hud.guidance.pulse || hud.guidance.showDirector)) return 17;
        if (i==5 && hud.guidance.pulse) return 18;
        std::ofstream file("hud"+std::to_string(i)+".ppm",std::ios::binary);
        file << "P6\n" << f.width << " " << f.height << "\n255\n";
        int lit=0;
        for (size_t j=0;j<pixels.size();j+=4) {
            if (pixels[j+1]>100) ++lit;
            for (int c : {2,1,0}) file.put(char(pixels[j+c]+(255-pixels[j+3])*(30-c*8)/255));
        }
        std::cout << i << " lit pixels " << lit << '\n';
        if (lit<500) return 3;
    }
}
