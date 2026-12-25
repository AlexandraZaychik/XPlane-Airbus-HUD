// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <cmath>
#include <cstring>
#include <string>
#include <string_view>
#include <limits>

namespace port {
template<size_t N>
struct RefLiteral {
    char data[N]{};
    constexpr RefLiteral(const char (&s)[N]) {
        for (size_t i=0;i<N;++i) data[i]=s[i];
    }
};
constexpr double absent=std::numeric_limits<double>::quiet_NaN();
template<RefLiteral Name, class Reader>
inline double readNum(Reader& r,double fallback=absent) {
    if constexpr (requires { r.template num<Name>(fallback); }) {
        return r.template num<Name>(fallback);
    } else {
        return r.number(Name.data,fallback);
    }
}
template<RefLiteral Name, class Reader>
inline std::string_view readText(Reader& r,char (&buf)[96]) {
    if constexpr (requires { r.template text<Name>(buf); }) {
        return r.template text<Name>(buf);
    } else {
        auto s=r.layer(Name.data);
        const size_t n=std::min(s.size(),sizeof(buf)-1);
        std::memcpy(buf,s.data(),n);
        buf[n]='\0';
        return std::string_view(buf,n);
    }
}
inline double checked(double x,double lo,double hi) {
    return x>=lo && x<=hi ? x : absent;
}
inline double mhz(double v) {
    if (v>1e8) v/=1e6;
    else if (v>1e5) v/=1000;
    else if (v>1e4) v/=100;
    return checked(v,108,111.95);
}
// Standard GBAS/GLS channels occupy 20000..39999 (SBAS 40000..99999).
// ILS/VOR frequencies use 108..117.95 MHz or 10800..11795 (10 kHz).
inline int glsChannel(double v) {
    if(!std::isfinite(v)) return 0;
    const double r=std::round(v);
    if(std::abs(v-r)>1e-3) return 0;
    const int ch=static_cast<int>(r);
    return (ch>=20000 && ch<=99999) ? ch : 0;
}
struct Pfd {
    double captainGs=absent, captainLoc=absent;
    bool locUnavailable=false, gsUnavailable=false;
    struct Vor {
        int receiver=0;
        std::wstring ident;
        double freq=absent, dmeFreq=absent, distance=absent;
    } vor;
    double ldev=absent,vdev=absent;
    bool npa=false, npaValid=false;
    bool trkFpa=false;
    double selectedFpa=absent;
    double loc=absent, gs=absent, course=absent, slope=absent, freq=absent, dme=absent;
    int channel=0;
    std::wstring ident;
    double speed=absent, altitude=absent, v1=absent, vr=absent, v2=absent;
    double vls=absent, vmax=absent, vfe=absent, vf=absent, vs=absent, gd=absent;
    double captAlt=absent, captIas=absent, iasTrend=absent;
    double vmo=absent;
    double prot=absent, alpha=absent, stall=absent, flap=absent, yaw=absent;
    double drift=absent, fpa=absent, pitch=absent, bank=absent, vertical=absent;
    double fdPitch=absent, fdRoll=absent;
    bool stdBaro=false, fl=false, managed=false, altManaged=false, takeoff=false;
    bool metric=false, altConstraint=false;
    double currentM=absent, targetM=absent;
    bool boxAP=false, boxFD=false, boxThr=false, stallMode=false;
    bool attOK=true, altOK=true, iasOK=true, hdgOK=true;
    int brake=0;
    std::wstring marker;
    bool spoilers=false;
    bool gpwsPullUp=false, stallWarning=false;
    bool windshear=false, windshearAhead=false;
    template<class Reader> void readAlerts(Reader& r,bool a330) {
        gpwsPullUp=readNum<"sim/cockpit2/annunciators/GPWS">(r,absent)==1;
        stallWarning=readNum<"sim/cockpit2/annunciators/stall_warning">(r,absent)==1 ||
                     (a330 && readNum<"laminar/A333/fws/aco_stall">(r,absent)==1);
        const double ws=readNum<"sim/cockpit2/annunciators/windshear_warning_systems">(r,absent);
        windshear=ws==5 || (!std::isfinite(ws) && readNum<"sim/cockpit2/annunciators/windshear_warning">(r,absent)==1) ||
                  (a330 && readNum<"laminar/A333/fws/aco_windshear">(r,absent)==1);
        windshearAhead=ws==3 || ws==4;
    }
    enum class Reverse { Stowed, Transit, Deployed, Failed };
    Reverse reversers[2]{};
    double headingTarget=absent, econMin=absent, econMax=absent, profile=absent;
    bool betaTarget=false;

    template<class Reader> void readCalibra(Reader& r,const float* bugs,bool ground) {
        auto v=[](double x){return checked(x,30,450);};
        speed=v(readNum<"sim/cockpit2/autopilot/airspeed_dial_kts">(r,absent));
        altitude=checked(readNum<"sim/cockpit2/autopilot/altitude_dial_ft">(r,absent),0,50000);
        stdBaro=fl=readNum<"sim/cockpit2/gauges/actuators/barometer_setting_is_std_pilot">(r,absent)==1;
        metric=readNum<"laminar/A333/autopilot/metric_mode">(r,absent)==1;
        trkFpa=readNum<"sim/cockpit2/autopilot/trk_fpa">(r,absent)==1;
        if(trkFpa) selectedFpa=checked(readNum<"sim/cockpit2/autopilot/fpa">(r,absent),-9.9,9.9);
        flap=checked(readNum<"sim/cockpit2/controls/flap_handle_request_ratio">(r,absent),0,1);
        v1=v(bugs[0]); vr=v(bugs[1]); v2=v(bugs[2]); gd=v(bugs[5]);
        takeoff=ground && std::isfinite(v1);
        vmax=v(readNum<"laminar/A333/PFD/airspeed_ind/vmo_mmo">(r,absent));
        vfe=v(readNum<"laminar/A333/PFD/airspeed_ind/next_flap_speed">(r,absent));
        readAlerts(r,true);
        auto type=readNum<"sim/cockpit2/radios/indicators/nav1_type">(r,absent);
        const double rawNav=readNum<"sim/cockpit/radios/nav1_freq_hz">(r,absent);
        const int ch=glsChannel(rawNav);
        const bool ilsType=type>=0 && type<=65535 && (int(type)&(8|16));
        const bool xpGls=ch>0 && (readNum<"sim/cockpit2/radios/indicators/nav_src_ref">(r,absent)==3 ||
                                  readNum<"sim/cockpit/radios/gps_cdi_sensitivity">(r,absent)==13 || ilsType);
        // NAV1 type is a bit mask. IZW reports ILS + glideslope (8 | 32).
        if(!xpGls && !ilsType) return;
        if(xpGls) channel=ch;
        else freq=mhz(rawNav);
        course=checked(readNum<"sim/cockpit2/radios/actuators/nav1_course_deg_mag_pilot">(r,absent),0,360);
        if(readNum<"sim/cockpit2/radios/indicators/nav1_display_horizontal">(r,absent)==1)
            loc=checked(readNum<"sim/cockpit2/radios/indicators/nav1_hdef_dots_pilot">(r,absent),-10,10);
        if(readNum<"sim/cockpit2/radios/indicators/nav1_display_vertical">(r,absent)==1)
            gs=checked(readNum<"sim/cockpit2/radios/indicators/nav1_vdef_dots_pilot">(r,absent),-10,10);
        if(readNum<"sim/cockpit2/radios/indicators/nav1_has_dme">(r,absent)==1)
            dme=checked(readNum<"sim/cockpit2/radios/indicators/nav1_dme_distance_nm">(r,absent),0,399);
        char navBuf[96];
        for(char chId:readText<"sim/cockpit2/radios/indicators/nav1_nav_id">(r,navBuf))
            if((chId>='A'&&chId<='Z')||(chId>='0'&&chId<='9')) ident+=chId;
        if(ident.size()>5) ident.clear();
        if(xpGls && ident.empty()) {
            for(char chId:readText<"sim/cockpit2/radios/indicators/nav11_nav_id">(r,navBuf))
                if((chId>='A'&&chId<='Z')||(chId>='0'&&chId<='9')) ident+=chId;
            if(ident.size()>5) ident.clear();
        }
    }

    template<class Reader> void read(Reader& r) {
        auto v=[](double x){return checked(x,30,450);};
        char navBuf[96];
        // Dots from XP when available. Never equate a missing receiver with a centred beam.
        vor={};
        auto tryVor=[&](int idx,double type,double rawHz,std::string_view navId,double hasDme,double dist) {
            if(!(type>=0 && type<=65535 && (int(type)&4))) return;
            vor.receiver=idx;
            vor.freq=checked(rawHz/100.,108,117.95);
            for(char ch:navId) {
                if(!ch) break;
                if((ch>='A' && ch<='Z') || (ch>='0' && ch<='9')) vor.ident+=ch;
            }
            if(hasDme==1) vor.distance=checked(dist,0,399);
        };
        if(readNum<"sim/cockpit2/EFIS/EFIS_1_selection_pilot">(r,absent)==2) {
            tryVor(1,
                readNum<"sim/cockpit2/radios/indicators/nav1_type">(r,absent),
                readNum<"sim/cockpit/radios/nav1_freq_hz">(r,absent),
                readText<"sim/cockpit2/radios/indicators/nav1_nav_id">(r,navBuf),
                readNum<"sim/cockpit2/radios/indicators/nav1_has_dme">(r,absent),
                readNum<"sim/cockpit2/radios/indicators/nav1_dme_distance_nm">(r,absent));
        }
        if(!vor.receiver && readNum<"sim/cockpit2/EFIS/EFIS_2_selection_pilot">(r,absent)==2) {
            tryVor(2,
                readNum<"sim/cockpit2/radios/indicators/nav2_type">(r,absent),
                readNum<"sim/cockpit/radios/nav2_freq_hz">(r,absent),
                readText<"sim/cockpit2/radios/indicators/nav2_nav_id">(r,navBuf),
                readNum<"sim/cockpit2/radios/indicators/nav2_has_dme">(r,absent),
                readNum<"sim/cockpit2/radios/indicators/nav2_dme_distance_nm">(r,absent));
        }
        const double rawFreq=readNum<"toliss_airbus/pfdoutputs/general/ils_frequency">(r,absent);
        freq=mhz(rawFreq);
        channel=glsChannel(rawFreq);
        const double rawNav=readNum<"sim/cockpit/radios/nav1_freq_hz">(r,absent);
        const double nav=mhz(rawNav);
        if(!std::isfinite(freq) && channel==0) channel=glsChannel(rawNav);
        const bool paired=std::isfinite(freq) && std::abs(freq-nav)<.005;
        {
            const double valid=readNum<"AirbusFBW/LOConCapt">(r,absent);
            locUnavailable=valid==0;
            captainLoc=valid==1?checked(readNum<"AirbusFBW/LOCvalCapt">(r,absent),-5,5):absent;
            if(valid==0) loc=absent;
            else if(paired && readNum<"sim/cockpit2/radios/indicators/nav1_display_horizontal">(r,absent)==1) {
                const double dots=checked(readNum<"sim/cockpit2/radios/indicators/nav1_hdef_dots_pilot">(r,absent),-10,10);
                loc=std::isfinite(dots)?dots:captainLoc;
            } else loc=captainLoc;
        }
        {
            const double valid=readNum<"AirbusFBW/GSonCapt">(r,absent);
            gsUnavailable=valid==0;
            captainGs=valid==1?checked(readNum<"AirbusFBW/GSvalCapt">(r,absent),-5,5):absent;
            if(valid==0) gs=absent;
            else if(paired && readNum<"sim/cockpit2/radios/indicators/nav1_display_vertical">(r,absent)==1) {
                const double dots=checked(readNum<"sim/cockpit2/radios/indicators/nav1_vdef_dots_pilot">(r,absent),-10,10);
                gs=std::isfinite(dots)?dots:captainGs;
            } else gs=captainGs;
        }
        npa=readNum<"AirbusFBW/NPAScalesCapt">(r,absent)>0;
        ldev=vdev=absent;
        npaValid=npa && readNum<"AirbusFBW/NPAValid">(r,absent)==1;
        if(npaValid && readNum<"sim/cockpit/radios/gps_fromto">(r,absent)==1) {
            ldev=checked(readNum<"sim/cockpit2/radios/indicators/gps_hdef_dots_pilot">(r,absent),-10,10);
            if(readNum<"sim/cockpit/radios/gps_has_glideslope">(r,absent)==1)
                vdev=checked(readNum<"sim/cockpit/radios/gps_vdef_dot">(r,absent),-10,10);
        }
        course=checked(readNum<"AirbusFBW/ILSCrs">(r,absent),0,360);
        slope=checked(std::abs(readNum<"toliss_airbus/pfdoutputs/general/ils_slope">(r,absent)),1,8);
        double reference=readNum<"AirbusFBW/HDGTRKmode">(r,absent);
        if(!std::isfinite(reference)) reference=readNum<"sim/cockpit2/autopilot/trk_fpa">(r,absent);
        trkFpa=reference==1;
        selectedFpa=trkFpa?checked(readNum<"sim/cockpit2/autopilot/fpa">(r,absent),-9.9,9.9):absent;
        dme=checked(readNum<"toliss_airbus/pfdoutputs/general/dme_distance">(r,absent),0.001,399);
        if(paired && readNum<"sim/cockpit2/radios/indicators/nav1_has_dme">(r,absent)==1) {
            auto nm=checked(readNum<"sim/cockpit2/radios/indicators/nav1_dme_distance_nm">(r,absent),0,399);
            if(std::isfinite(nm)) dme=nm;
        }
        ident.clear();
        if (readNum<"AirbusFBW/ILS1IDValid">(r,absent)==1) {
            for(char ch:readText<"AirbusFBW/ILS1ID">(r,navBuf))
                if ((ch>='A'&&ch<='Z')||(ch>='0'&&ch<='9')) ident+=ch;
            if(ident.size()>5) ident.clear();
        }
        if(ident.empty() && !std::isfinite(freq) && channel>0 && glsChannel(rawNav)==channel) {
            for(char ch:readText<"sim/cockpit2/radios/indicators/nav1_nav_id">(r,navBuf))
                if((ch>='A'&&ch<='Z')||(ch>='0'&&ch<='9')) ident+=ch;
            if(ident.size()>5) ident.clear();
            if(ident.empty()) {
                for(char ch:readText<"sim/cockpit2/radios/indicators/nav11_nav_id">(r,navBuf))
                    if((ch>='A'&&ch<='Z')||(ch>='0'&&ch<='9')) ident+=ch;
                if(ident.size()>5) ident.clear();
            }
        }
        speed=v(readNum<"toliss_airbus/pfdoutputs/general/ap_speed_value">(r,absent));
        altitude=checked(readNum<"toliss_airbus/pfdoutputs/general/ap_alt_target_value">(r,absent),0,50000);
        v1=v(readNum<"toliss_airbus/performance/V1">(r,absent));
        v2=v(readNum<"toliss_airbus/performance/V2">(r,absent));
        vr=v(readNum<"toliss_airbus/pfdoutputs/general/VR_value">(r,absent));
        vls=v(readNum<"toliss_airbus/pfdoutputs/general/VLS_value">(r,absent));
        vmax=v(readNum<"toliss_airbus/pfdoutputs/general/VMax_value">(r,absent));
        vfe=v(readNum<"toliss_airbus/pfdoutputs/general/VFENext_value">(r,absent));
        vf=v(readNum<"toliss_airbus/pfdoutputs/general/VF_value">(r,absent));
        vs=v(readNum<"toliss_airbus/pfdoutputs/general/VS_value">(r,absent));
        gd=v(readNum<"toliss_airbus/pfdoutputs/general/VGreenDot_value">(r,absent));
        prot=v(readNum<"toliss_airbus/pfdoutputs/general/VAProt_value">(r,absent));
        alpha=v(readNum<"toliss_airbus/pfdoutputs/general/VAlphaMax_value">(r,absent));
        vmo=v(readNum<"AirbusFBW/VMO">(r,absent));
        stall=v(readNum<"toliss_airbus/pfdoutputs/general/VSW_value">(r,absent));
        stallMode=readNum<"AirbusFBW/ShowStallWarnSpeed">(r,absent)==1;
        flap=checked(readNum<"AirbusFBW/FlapLeverRatio">(r,absent),0,1);
        yaw=checked(readNum<"AirbusFBW/YawBar1">(r,absent),-1,1);
        stdBaro=readNum<"AirbusFBW/BaroStdCapt">(r,absent)==1;
        fl=readNum<"AirbusFBW/AltitudeTargetIsFL">(r,absent)==1;
        econMin=v(readNum<"AirbusFBW/EconSpdMinCapt">(r,absent));
        econMax=v(readNum<"AirbusFBW/EconSpdMaxCapt">(r,absent));
        betaTarget=readNum<"AirbusFBW/UseBetaTarget">(r,absent)==1;
        const double phase=readNum<"AirbusFBW/APPhase">(r,absent);
        profile=(phase==4 || phase==5)?checked(readNum<"AirbusFBW/DescentProfileAlt_FMS1">(r,absent),1,50000):absent;
        headingTarget=readNum<"AirbusFBW/HDGdashed">(r,absent)==0
            ?checked(readNum<"sim/cockpit2/autopilot/heading_dial_deg_mag_pilot">(r,absent),0,360):absent;
        managed=readNum<"AirbusFBW/SPDmanaged">(r,absent)==1;
        altManaged=readNum<"AirbusFBW/ALTmanaged">(r,absent)==1;
        metric=readNum<"AirbusFBW/MetricAlt">(r,absent)==1;
        altConstraint=readNum<"AirbusFBW/ALTisCstr">(r,absent)==1;
        captAlt=checked(readNum<"AirbusFBW/ALTCapt">(r,absent),-2000,60000);
        captIas=checked(readNum<"AirbusFBW/IASCapt">(r,absent),0,600);
        iasTrend=checked(readNum<"AirbusFBW/IASTrendCapt">(r,absent),-50,50);
        currentM=metric?checked(readNum<"AirbusFBW/ALTCapt_M">(r,absent),-1000,20000):absent;
        // FCUALT_M belongs to the selected altitude, not an intervening FG constraint.
        targetM=metric && !altConstraint && std::abs(readNum<"toliss_airbus/pfdoutputs/general/ap_altitude_reference">(r,absent)-altitude)<1
            ?checked(readNum<"AirbusFBW/FCUALT_M">(r,absent),0,20000):absent;
        takeoff=readNum<"toliss_airbus/pfdoutputs/general/show_to_speeds">(r,absent)==1;
        boxAP=readNum<"toliss_airbus/pfdoutputs/general/ap_engage_boxed">(r,absent)==1;
        boxFD=readNum<"toliss_airbus/pfdoutputs/general/fd_engage_boxed">(r,absent)==1;
        boxThr=readNum<"toliss_airbus/pfdoutputs/general/athr_engage_boxed">(r,absent)==1;
        attOK=readNum<"AirbusFBW/CaptATTValid">(r,absent)!=0;
        altOK=readNum<"AirbusFBW/CaptALTValid">(r,absent)!=0;
        iasOK=readNum<"AirbusFBW/CaptIASValid">(r,absent)!=0;
        hdgOK=readNum<"AirbusFBW/CaptHDGValid">(r,absent)!=0;
        readAlerts(r,false);
        brake=readNum<"AirbusFBW/AutoBrkMax">(r,absent)>0?3
             :readNum<"AirbusFBW/AutoBrkMed">(r,absent)>0?2
             :readNum<"AirbusFBW/AutoBrkLo">(r,absent)>0?1:0;
        drift=checked(readNum<"toliss_airbus/pfdoutputs/captain/drift_angle">(r,absent),-90,90);
        fpa=checked(readNum<"toliss_airbus/pfdoutputs/captain/flight_path_angle">(r,absent),-90,90);
        pitch=checked(readNum<"toliss_airbus/pfdoutputs/captain/pitch_angle">(r,absent),-90,90);
        bank=checked(readNum<"toliss_airbus/pfdoutputs/captain/roll_angle">(r,absent),-180,180);
        vertical=checked(readNum<"toliss_airbus/pfdoutputs/captain/vertical_speed">(r,absent),-15000,15000);
        fdPitch=checked(readNum<"toliss_airbus/pfdoutputs/general/fd1_pitch_cmd">(r,absent),-30,30);
        fdRoll=checked(readNum<"toliss_airbus/pfdoutputs/general/fd1_roll_cmd">(r,absent),-45,45);
    }
};
}
