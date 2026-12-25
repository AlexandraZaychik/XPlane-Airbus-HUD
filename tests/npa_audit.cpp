// SPDX-License-Identifier: GPL-3.0-only
// Build separately from the plugin. No simulator process or plugin DLL is loaded.
#include "hud.hpp"
#include "npa.hpp"
#include <XPLMDefs.h>
#undef XPLM_API
#define XPLM_API
#include "avionics.hpp"
#include <iostream>
#include <regex>
#include <set>

namespace {
struct Input {
    double number=0;
    std::string text;
    bool isText=false;
};
std::map<std::string,Input> refs;
void line(std::string name,std::string text) { refs["AirbusFBW/"+name]={0,text,true}; }
Input& data(XPLMDataRef r) { return *static_cast<Input*>(r); }
int checks=0,failed=0;
void check(bool ok,const char* what) {
    ++checks;
    if(!ok) ++failed;
    std::cout<<(ok?"PASS ":"FAIL ")<<what<<'\n';
}
}
XPLMDataRef XPLMFindDataRef(const char* key) {
    auto it=refs.find(key);
    return it==refs.end()?nullptr:&it->second;
}
XPLMDataTypeID XPLMGetDataRefTypes(XPLMDataRef r) {
    return data(r).isText?xplmType_Data:xplmType_Double;
}
double XPLMGetDatad(XPLMDataRef r) {return data(r).number;}
int XPLMGetDatai(XPLMDataRef r) {return int(data(r).number);}
float XPLMGetDataf(XPLMDataRef r) {return float(data(r).number);}
int XPLMGetDatavi(XPLMDataRef,int*,int,int) {return 0;}
int XPLMGetDatavf(XPLMDataRef,float*,int,int) {return 0;}
int XPLMGetDatab(XPLMDataRef r,void* dest,int offset,int count) {
    auto& s=data(r).text;
    if(!dest) return int(s.size());
    if(offset>=int(s.size())) return 0;
    return int(s.copy(static_cast<char*>(dest),count,offset));
}

// Diagnostic counts only. Infer candidate ends independently from procedure
// names, including procedures like ZUUU R02L whose final fix is not RW02L.
void coverage(const std::filesystem::path& dir,const port::Runways& db) {
    using namespace port;
    int files=0,matched=0,usable=0,numbered=0,numberedOK=0,total=0;
    std::ofstream csv("coverage.csv");
    csv<<"airport,runway,in_table,explicit_fix,profile_m,usable\n";
    const std::regex runwayId("^[RHVN](0[1-9]|[12][0-9]|3[0-6])([LCR]?)(-?[A-Z])?$");
    for(auto& entry:std::filesystem::directory_iterator(dir)) {
        auto icao=entry.path().stem().string();
        if(entry.path().extension()!=".dat" || icao.size()!=4 || icao[0]!='Z') continue;
        ++files;
        std::ifstream file(entry.path());
        std::set<std::string> ends,explicitFix;
        for(std::string row;std::getline(file,row);) {
            if(!row.starts_with("APPCH:")) continue;
            std::istringstream in(row);
            std::string seq,type,id,via,fix;
            if(!std::getline(in,seq,',') || !std::getline(in,type,',') || !std::getline(in,id,',') ||
               !std::getline(in,via,',') || !std::getline(in,fix,',')) continue;
            std::smatch m;
            if(type.size()!=1 || !trim(via).empty() || !std::regex_match(id,m,runwayId) || type[0]!=id[0]) continue;
            auto end=m[1].str()+m[2].str();
            ends.insert(end);
            if(trim(fix)=="RW"+end || trim(fix)=="RWY"+end) explicitFix.insert(end);
        }
        for(auto& end:ends) {
            ++total;
            file.clear(); file.seekg(0);
            double point=npaTouchdown(file,end);
            auto it=db.index.find(icao+end);
            const bool found=it!=db.index.end();
            const bool ok=found && point>0 && point<db.rows[it->second].length;
            matched+=found; usable+=ok;
            if(end.size()==2) {numbered+=found; numberedOK+=ok;}
            csv<<icao<<','<<end<<','<<found<<','<<explicitFix.count(end)<<','<<point<<','<<ok<<'\n';
        }
    }
    std::cout<<"Z*.dat files="<<files<<" candidate_ends="<<total<<" in_table="<<matched
             <<" usable="<<usable<<" numeric_in_table="<<numbered<<" numeric_usable="<<numberedOK<<'\n';
}

int main(int argc,char** argv) {
    using namespace port;
    if(argc!=3) {
        std::cerr<<"Usage: npa_audit <XP root> <runways.txt>\n";
        return 2;
    }
    Runways db;
    db.load(argv[2]);
    if(!db.index.contains("ZUCK02L")) return 2;
    const auto& r=db.rows.at(db.index.at("ZUCK02L"));
    NpaCache cache{argv[1]};
    Avionics avionics;
    PhaseLogic phases;
    int declutter=0;
    double t=0;
    auto& fd=refs["AirbusFBW/FD1Engage"].number;
    auto& scales=refs["AirbusFBW/NPAScalesCapt"].number;
    auto& valid=refs["AirbusFBW/NPAValid"].number;
    auto& phase=refs["AirbusFBW/APPhase"].number;
    phase=5; fd=1;
    refs["AirbusFBW/ILSonCapt"].number=0;
    refs["AirbusFBW/HDGTRKmode"].number=1;
    refs["sim/cockpit2/autopilot/fpa"].number=-3.4;
    refs["sim/cockpit/radios/gps_fromto"].number=1;
    refs["sim/cockpit/radios/gps_has_glideslope"].number=1;
    refs["sim/cockpit2/radios/indicators/gps_hdef_dots_pilot"].number=-.8;
    refs["sim/cockpit/radios/gps_vdef_dot"].number=.5;
    refs["sim/flightmodel/position/latitude"].number=r.lat-.04;
    refs["sim/flightmodel/position/longitude"].number=r.lon-.012;
    refs["sim/flightmodel/position/elevation"].number=r.alt_m+160;
    refs["toliss_airbus/performance/DH"].number=200;
    line("MCDU1label6w","DEST   UTC DIST");
    line("MCDU1cont6g","ZUCK02L   1212");
    line("MCDU1spa",""); line("MCDU2spw","");
    line("MCDU2label6w",""); line("MCDU2cont6g","");
    line("FMA1g","SPEED    FINAL APP");
    line("FMA2b","");
    auto sample=[&](bool ap=true,double vs=-600.) {
        Frame f; // plugin.cpp starts with a new frame on every draw
        refs["sim/time/total_flight_time_sec"].number=t+=.25;
        f.ap=ap;
        f.s.trk_true=r.hdg; f.s.gs_kt=138; f.s.vs_fpm=vs;
        f.s.radio_alt_ft=525; f.s.ind_alt_ft=1885;
        avionics.poll(t);
        avionics.sample(f);
        phases.apply(f,declutter);
        if(auto runway=db.select(f)) {
            f.geometry=ApproachGeometry{*runway};
            cache.apply(f);
        }
        return f;
    };
    auto f=sample();
    check(f.airport.empty() && !f.geometry,"single DEST observation insufficient");
    f=sample();
    check(f.geometry && f.p.npa && !f.gear && f.ap && f.fd,"fresh FINAL APP, gear up");
    check(std::abs(f.npaTouchdownM-290.797)<.01,"ZUCK 02L from local CIFP via cache");
    check(!std::isfinite(f.p.ldev) && !std::isfinite(f.p.vdev),"FINAL APP alone gives no needles");
    line("MCDU1label6w","");
    check(sample(false).geometry.has_value(),"FD only, DEST retained on page change");
    fd=0;
    check(sample().geometry.has_value(),"AP only");
    line("FMA1g","SPEED");
    f=sample(false);
    std::cout<<"Manual without NPA scales: npa="<<f.p.npa<<" gps="<<f.gps
             <<" finalFpaVisible="<<showFinalFpa(f,{})<<'\n';
    check(!f.geometry,"AP and FD off");
    scales=1;
    f=sample(false);
    check(!f.geometry && showFinalFpa(f,{}) && finalFpa(f)==-3.4,"manual with NPA scales, FCU -3.4");
    fd=1;
    line("FMA2b","         FINAL APP");
    check(!sample().geometry,"armed FINAL APP alone insufficient");
    valid=1;
    f=sample();
    check(f.geometry && f.p.ldev==-.8 && f.p.vdev==.5,"NPA valid with both XP deviations");
    line("FMA1g","SPEED    FINAL APP");
    line("MCDU1spa","GPS PRIMARY LOST"); line("MCDU2spw","GPS PRIMARY");
    f=sample();
    check(!f.geometry && !std::isfinite(f.npaTouchdownM),"loss overrides recovery on other side");
    std::cout<<"During GPS loss: ldev="<<f.p.ldev<<" vdev="<<f.p.vdev<<'\n';
    check(!std::isfinite(f.p.ldev) && !std::isfinite(f.p.vdev),"GPS loss suppresses GPS-derived needles");
    line("MCDU1spa",""); line("MCDU2spw","");
    check(!sample().geometry,"loss remains after scratchpad cleared");
    line("MCDU2spw","GPS PRIMARY");
    check(sample().geometry.has_value(),"observed recovery");
    line("MCDU2spw","");
    declutter=1; check(!sample().geometry,"D1 hides runway");
    declutter=2; f=sample();
    check(!f.geometry && showFinalFpa(f,{}),"D2 hides runway and retains FPA");
    declutter=0; phase=4;
    check(!sample().geometry,"outside APPhase 5");
    phase=5;
    line("FMA1g","MAN TOGA  SRS      GA TRK");
    check(!sample(true,300).geometry,"climbing go-around");
    check(!sample(true,-100).geometry,"GA TRK before positive climb with NPA inputs still valid");
    line("FMA1g","SPEED    FINAL APP");
    line("MCDU1label6w","DEST   UTC DIST");
    line("MCDU2label6w","DEST   UTC DIST"); line("MCDU2cont6g","ZUCK02R");
    check(!sample().geometry,"conflicting destinations");
    check(gpsMessage("GPS PRIMARY  LOST")==GpsPrimary::Lost,"extra space before LOST");
    check(gpsMessage("GPS PRIMARY?")==GpsPrimary::Unknown,"ambiguous message cannot restore primary");
    std::istringstream padded("RWY:RW19 ,+0080,      ,00094, ,ISZ ,1,   ;\n"
        "APPCH:030,R,R19-X, ,RW19,ZB,P,C,EY M, ,302,TF, , , , , ,      ,    ,    ,    ,    , ,00144,     ,     , ,   ,-300,   , , , , , ,B,P,S;\n");
    check(std::abs(npaTouchdown(padded,"19")-290.797)<.01,"space-padded numeric threshold RW19");
    auto altFix=padded.str();
    altFix.replace(altFix.find(",RW19,"),6,",RWY19,");
    std::istringstream alternate(altFix);
    check(std::abs(npaTouchdown(alternate,"19")-290.797)<.01,"alternate RWY19 fix identifier");
    auto wrong=padded.str();
    wrong.replace(wrong.find("RW19 "),5,"RW19L");
    std::istringstream adjacent(wrong);
    check(!std::isfinite(npaTouchdown(adjacent,"19")),"RW19L does not match RW19");
    {
        refs.clear();
        Avionics a330;
        a330.calibra=true;
        auto& finalMode=refs["laminar/A333/PFD/FMAs/final_app_status"].number;
        auto& ls=refs["laminar/A333/status/capt_ls_bars"].number;
        auto& ga=refs["laminar/A333/PFD/FMAs/ga_trk_status"].number;
        refs["laminar/A333/data/flight_phase"].number=6;
        refs["laminar/A333/PFD/FMAs/flight_dir_12_status"].number=1;
        refs["sim/cockpit/radios/gps_fromto"].number=1;
        refs["sim/cockpit/radios/gps_has_glideslope"].number=1;
        refs["sim/cockpit2/radios/indicators/gps_hdef_dots_pilot"].number=.7;
        refs["sim/cockpit/radios/gps_vdef_dot"].number=-.4;
        refs["sim/cockpit2/radios/indicators/fas_id"]={0,"RNV02L",true};
        refs["sim/cockpit2/autopilot/gpss_status"].number=2;
        auto& msg=refs["sim/cockpit2/radios/indicators/fms_cdu1_text_line13"];
        msg.isText=true;
        auto sample330=[&] {
            Frame frame;
            frame.s.on_ground=false;
            a330.poll(t+=.3);
            a330.sample(frame);
            return frame;
        };
        check(!sample330().p.npa,"A330 GPSS alone is not FINAL APP");
        finalMode=1;
        auto app=sample330();
        check(app.gps && app.fd && app.p.npaValid && app.p.ldev==.7 && app.p.vdev==-.4 &&
              app.fasId=="RNV02L","A330 FINAL APP and FAS datarefs");
        msg.text="GPS PRIMARY LOST";
        auto lost330=sample330();
        check(!lost330.gps && !std::isfinite(lost330.p.ldev),"A330 GPS loss");
        msg.text="GPS PRIMARY";
        check(sample330().gps,"A330 GPS recovery");
        ls=1;
        check(!sample330().p.npa,"A330 LS inhibits NPA");
        ls=0; ga=1;
        check(!sample330().p.npa,"A330 GA TRK inhibits NPA");
    }
    auto dir=cache.root/"Custom Data/CIFP";
    if(!std::filesystem::is_directory(dir)) dir=cache.root/"Resources/default data/CIFP";
    coverage(dir,db);
    std::cout<<"checks="<<checks<<" failed="<<failed<<'\n';
    return failed?1:0;
}
