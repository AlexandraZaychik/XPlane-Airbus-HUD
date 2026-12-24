// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "mcdu.hpp"
#include <XPLMDataAccess.h>
#include <XPLMUtilities.h>
#include <XPLMProcessing.h>
#include <unordered_map>

namespace port {
struct Avionics {
    std::unordered_map<std::string,XPLMDataRef> refs;
    bool calibra=false;
    Destination dest;
    GpsPrimary primary=GpsPrimary::Unknown;
    double nextPoll=0, nextBind=0, lastTime=-1;
    XPLMDataRef find(const std::string& name) {
        if(calibra && (name.starts_with("AirbusFBW/") || name.starts_with("toliss_airbus/"))) return nullptr;
        auto [it,inserted]=refs.try_emplace(name,nullptr);
        if (inserted) it->second=XPLMFindDataRef(name.c_str());
        return it->second;
    }
    double number(const std::string& name,double fallback=0) {
        auto ref=find(name);
        if (!ref) return fallback;
        int type=XPLMGetDataRefTypes(ref);
        double v=type&xplmType_Int?XPLMGetDatai(ref):type&xplmType_Float?XPLMGetDataf(ref):
                 type&xplmType_Double?XPLMGetDatad(ref):fallback;
        return std::isfinite(v)?v:fallback;
    }
    std::string layer(const std::string& name) {
        auto ref=find(name);
        if (!ref) return {};
        char data[129]{};
        int type=XPLMGetDataRefTypes(ref);
        if (type&xplmType_Data) XPLMGetDatab(ref,data,0,128);
        else if (type&xplmType_IntArray) {
            int values[128]{};
            int n=XPLMGetDatavi(ref,values,0,128);
            for (int i=0;i<std::min(n,128);i++) data[i]=char(values[i]);
        }
        std::string line(data);
        for (char& c:line) if (c<32 || c>126) c=' ';
        return line;
    }
    std::string merge(std::string base,std::string colours) {
        std::string out;
        for (char col:colours) mergeLayer(out,layer(base+col));
        return out;
    }
    Screen read(int unit) {
        if(calibra) {
            auto prefix="sim/cockpit2/radios/indicators/fms_cdu"+std::to_string(unit)+"_text_line";
            return calibraScreen([&](int i){return layer(prefix+std::to_string(i));});
        }
        auto base="AirbusFBW/MCDU"+std::to_string(unit);
        auto line=[&](const char* field){ return trim(merge(base+field,"wgbamy")); };
        Screen s{line("title"),line("stitle"),line("label6"),trim(merge(base+"cont6","gw")),
                 line("label1"),line("cont1"),""};
        s.gps=gpsMessage(s.cont1);
        for (auto field:{"label2","label3","label4","label5","cont2","cont3","cont4","cont5","cont6","sp"}) {
            auto v=line(field);
            s.gps=gpsStatus(GpsPrimary::Unknown,s.gps,gpsMessage(v));
            for (auto key:{"TMPY","TEMPY","SEC F-PLN","SECONDARY"})
                if (v.find(key)!=v.npos) s.markers+=key;
        }
        return s;
    }
    void poll(double now) {
        if (now<nextPoll) return;
        nextPoll=now+.2;
        if (now>=nextBind) {
            nextBind=now+10;
            std::erase_if(refs,[](const auto& entry){return !entry.second;});
        }
        double t=number("sim/time/total_flight_time_sec");
        if (t<lastTime) { dest={}; primary=GpsPrimary::Unknown; }
        lastTime=t;
        auto left=read(1),right=read(2);
        primary=gpsStatus(primary,left.gps,right.gps);
        dest.observe(left,right);
    }
    void sample(Frame& f) {
        auto& s=f.s;
        s.lat=number("sim/flightmodel/position/latitude");
        s.lon=number("sim/flightmodel/position/longitude");
        s.alt_ft=number("sim/flightmodel/position/elevation")/.3048;
        f.simTime=number("sim/time/total_flight_time_sec");
        f.iasRateKtsSec=number("sim/cockpit2/gauges/indicators/airspeed_acceleration_kts_sec_pilot",absent);
        if(calibra) {
            float bugs[12]{};
            if(auto ref=find("sim/cockpit2/gauges/actuators/airspeed_bugs"))
                XPLMGetDatavf(ref,bugs,0,12);
            f.p.readCalibra(*this,bugs,s.on_ground);
        } else f.p.read(*this);
        if(s.on_ground) {
            // Actual surfaces, not the speedbrake lever (which can be armed).
            f.p.spoilers=number("sim/flightmodel2/controls/speedbrake_ratio")>=.99;
            float doors[2]{};
            auto ref=find("sim/flightmodel2/engines/thrust_reverser_deploy_ratio");
            int count=ref?XPLMGetDatavf(ref,doors,0,2):0;
            for(int i=0;i<2;++i) {
                using R=Pfd::Reverse;
                if(number("sim/operation/failures/rel_revers"+std::to_string(i))==6) f.p.reversers[i]=R::Failed;
                else if(i<count && doors[i]>.001) f.p.reversers[i]=doors[i]>=.999?R::Deployed:R::Transit;
            }
        }
        if(number("sim/cockpit2/radios/indicators/over_inner_marker")==1) f.p.marker=L"IM";
        else if(number("sim/cockpit2/radios/indicators/over_middle_marker")==1) f.p.marker=L"MM";
        else if(number("sim/cockpit2/radios/indicators/over_outer_marker")==1) f.p.marker=L"OM";
        f.gear=number("sim/cockpit2/controls/gear_handle_down")>0;
        // ToLiss A320: APPhase 5 observed with green APPROACH on PROG, gear up.
        f.fmsApproach=number("AirbusFBW/APPhase",-1)==5;
        f.ls=number("AirbusFBW/ILSonCapt")>0;
        f.dh=number("toliss_airbus/performance/DH");
        f.mda=number("toliss_airbus/performance/MDA");
        if (f.dh>2500) f.dh=0;
        if (f.mda>30000) f.mda=0;
        if (dest.confirmed.size()>=6) {
            f.airport=dest.confirmed.substr(0,4);
            f.runway=dest.confirmed.substr(4);
        }
        auto ap=[&](const char* key){return int(number(std::string("sim/cockpit2/autopilot/")+key));};
        f.fd=(calibra?ap("flight_director_mode"):number("AirbusFBW/FD1Engage"))>0;
        auto mode=[&](const char* key){return int(number(std::string("laminar/A333/PFD/FMAs/")+key,-1));};
        int aps=-1,fds=-1;
        const int phase=calibra?int(number("laminar/A333/data/flight_phase",-1)):-1;
        if(calibra) {
            aps=mode("autopilot_12_status");
            fds=mode("flight_dir_12_status");
            if(aps>=0) f.ap=aps>0;
            if(fds>=0) f.fd=(fds&1)!=0;
            f.ls=number("laminar/A333/status/capt_ls_bars")==1;
            f.fmsApproach=phase==6 || mode("final_app_status")==1;
        }
        f.toliss=!calibra;
        f.flsId=f.toliss && f.ls ? trim(layer("AirbusFBW/FLS1ID")) : "";
        if(calibra) {
            f.pitchOrder=number("sim/cockpit/autopilot/flight_director_pitch",absent);
            f.bankOrder=number("sim/cockpit/autopilot/flight_director_roll",absent);
        }
        int vm=ap("altitude_mode"),lm=ap("heading_mode");

        auto one=merge("AirbusFBW/FMA1","gwb");
        auto two=merge("AirbusFBW/FMA2","wbm");
        auto three=merge("AirbusFBW/FMA3","wa");
        const auto blue=layer("AirbusFBW/FMA3b");
        mergeLayer(three,blue);
        f.athrArmed=blue.find("A/THR")!=std::string::npos;
        // An active GA TRK can precede the first positive vertical speed.
        f.goAround=!s.on_ground && (one.find("GA TRK")!=one.npos ||
            (s.vs_fpm>0 && (vm==10 || (one.find("TOGA")!=one.npos && !f.p.takeoff))));
        if((phase==7 || (calibra && mode("ga_trk_status")==1)) && !s.on_ground) f.goAround=true;
        f.autoland=f.ap && (vm==17 || one.find("LAND")!=one.npos || one.find("FLARE")!=one.npos);
        if(!calibra) setNpaGuidance(f,one,primary);
        else readA330Approach(f,*this,primary,mode("final_app_status")==1);
        if (!trim(one+two+three).empty()) {
            auto width=std::max({one.size(),two.size(),three.size()});
            one.resize(width,' '); two.resize(width,' '); three.resize(width,' ');
            auto armed=merge("AirbusFBW/FMA2","bm");
            f.armed.assign(armed.begin(),armed.end());
        } else {
            // Standard AP modes are only a fallback when no ToLiss text is published.
            auto field=[](std::string text){text.resize(9,' ');return text;};
            std::string vert=vm==4?"V/S":vm==5?"LVL CHG":vm==6?"ALT":vm==8?"G/S":
                vm==9?"VNAV":vm==10?"TOGA":vm==17?"FLARE":vm==19?"FPA":"";
            std::string lat=lm==1?"HDG":lm==2?(f.ls?"LOC":"NAV"):lm==13?"NAV":lm==16?"ROLL OUT":lm==18?"TRK":"";
            std::string athr=ap("autothrottle_on")?(ap("autothrottle_enabled")==1?"SPEED":"A/THR"):"";
            std::string status=number("AirbusFBW/AP2Engage")?(number("AirbusFBW/AP1Engage")?"AP1+2":"AP2"):
                number("AirbusFBW/AP1Engage")?"AP1":f.ap?"AP":"";
            if(calibra) {
                if(aps>=0) status=aps==3?"AP1+2":aps==2?"AP2":aps==1?"AP1":"";
                if(mode("man_toga_status")==1) athr="MAN TOGA";
                else if(mode("man_flex_status")==1) athr="MAN FLX";
                else if(mode("man_mct_status")==1) athr="MAN MCT";
                else if(mode("thr_clb_status")==1) athr="THR CLB";
                if(lm==2 && f.ls && mode("loc_star_status")==0) lat="LOC*";
                if(vm==8 && f.ls && mode("gs_star_status")==0) vert="G/S*";
                if(vm==6 && mode("alt_star_status")==1) vert="ALT*";
                if(mode("ga_trk_status")==1) lat="GA TRK";
                if(mode("final_app_status")==1) {vert="FINAL APP";lat.clear();}
            }
            one=field(athr)+field(f.fd||f.ap?vert:"")+field(f.fd||f.ap?lat:"")+field("")+field(status);
            two=field("")+field(ap("glideslope_status")==1?"G/S":ap("altitude_hold_status")==1?"ALT":"")+
                field(ap("nav_status")==1?(f.ls?"LOC":"NAV"):"")+field("");
            f.armed.assign(two.begin(),two.end());
            bool fd2=calibra?fds>=2:number("AirbusFBW/FD2Engage")>0;
            two+=field(f.fd?(fd2?"1FD2":"1FD-"):fd2?"-FD2":"");
            std::string minima=f.dh>0?"DH "+std::to_string(int(f.dh)):f.mda>0?"MDA "+std::to_string(int(f.mda)):"";
            three=std::string(27,' ')+field(minima)+field((calibra?!ap("autothrottle_enabled"):athr.empty())?"":"A/THR");
        }
        f.fma={std::wstring(one.begin(),one.end()),std::wstring(two.begin(),two.end()),std::wstring(three.begin(),three.end())};
    }
};
}
