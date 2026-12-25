// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "mcdu.hpp"
#include "pfd.hpp"
#include <XPLMDataAccess.h>
#include <XPLMUtilities.h>
#include <XPLMProcessing.h>
#include <array>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string_view>

namespace port {
namespace detail {
inline constexpr size_t kMaxRefSlots = 512;
inline uint16_t allocRefSlot() noexcept {
    static std::atomic<uint16_t> next{0};
    return next.fetch_add(1, std::memory_order_relaxed);
}
template<RefLiteral Name>
inline uint16_t literalSlotId() noexcept {
    static const uint16_t id = allocRefSlot();
    return id;
}
struct McduTable {
    // 2 units * 15 fields * 6 colors = 180 ToLiss MCDU byte-layer datarefs
    // 2 units * 14 lines = 28 Calibra FMS CDU line datarefs
    char tolissNames[2][15][6][36]{};
    uint16_t tolissSlots[2][15][6]{};
    char calibraNames[2][14][64]{};
    uint16_t calibraSlots[2][14]{};
    McduTable() noexcept {
        static constexpr const char* fields[15] = {
            "title","stitle","label6","cont6","label1","cont1",
            "label2","label3","label4","label5","cont2","cont3","cont4","cont5","sp"
        };
        static constexpr char colors[6] = {'w','g','b','a','m','y'};
        for (int u=0; u<2; ++u) {
            for (int f=0; f<15; ++f) {
                for (int c=0; c<6; ++c) {
                    std::snprintf(tolissNames[u][f][c], sizeof(tolissNames[u][f][c]),
                                  "AirbusFBW/MCDU%d%s%c", u+1, fields[f], colors[c]);
                    tolissSlots[u][f][c] = allocRefSlot();
                }
            }
            for (int l=0; l<14; ++l) {
                std::snprintf(calibraNames[u][l], sizeof(calibraNames[u][l]),
                              "sim/cockpit2/radios/indicators/fms_cdu%d_text_line%d", u+1, l);
                calibraSlots[u][l] = allocRefSlot();
            }
        }
    }
};
inline const McduTable& mcduTable() noexcept {
    static const McduTable table{};
    return table;
}
} // namespace detail

struct Avionics {
    struct Slot {
        XPLMDataRef ref = nullptr;
        int type = 0;
        uint16_t gen = 0;
    };
    std::array<Slot, detail::kMaxRefSlots> slots{};
    uint16_t bindGen = 1;
    uint8_t bindPasses = 0;
    bool calibra = false;
    Destination dest;
    GpsPrimary primary = GpsPrimary::Unknown;
    double nextPoll = 0, nextBind = 0, lastTime = -1;

    static constexpr bool isAirbusName(std::string_view name) noexcept {
        return name.starts_with("AirbusFBW/") || name.starts_with("toliss_airbus/");
    }

    Slot& resolveSlot(uint16_t id, const char* name, bool airbusOnly) {
        auto& s = slots[id];
        if (airbusOnly && calibra) {
            s.ref = nullptr;
            s.type = 0;
            s.gen = bindGen;
            return s;
        }
        if (s.gen != bindGen) {
            s.gen = bindGen;
            if (!s.ref) {
                s.ref = XPLMFindDataRef(name);
                s.type = s.ref ? XPLMGetDataRefTypes(s.ref) : 0;
            }
        }
        return s;
    }

    template<RefLiteral Name>
    XPLMDataRef findLit() {
        constexpr bool airbus = isAirbusName(Name.data);
        return resolveSlot(detail::literalSlotId<Name>(), Name.data, airbus).ref;
    }

    template<RefLiteral Name>
    double num(double fallback = 0) {
        constexpr bool airbus = isAirbusName(Name.data);
        const auto& s = resolveSlot(detail::literalSlotId<Name>(), Name.data, airbus);
        if (!s.ref) return fallback;
        const double v = (s.type & xplmType_Int) ? XPLMGetDatai(s.ref)
                       : (s.type & xplmType_Float) ? XPLMGetDataf(s.ref)
                       : (s.type & xplmType_Double) ? XPLMGetDatad(s.ref)
                       : fallback;
        return std::isfinite(v) ? v : fallback;
    }

    std::string_view readSlotBytes(uint16_t id, const char* name, bool airbusOnly, char (&buf)[96]) {
        const auto& s = resolveSlot(id, name, airbusOnly);
        if (!s.ref) return {};
        int n = 0;
        if (s.type & xplmType_Data) {
            std::memset(buf, 0, sizeof(buf));
            n = XPLMGetDatab(s.ref, buf, 0, 95);
            if (n < 0) n = 0;
            if (n > 95) n = 95;
            buf[n] = '\0';
        } else if (s.type & xplmType_IntArray) {
            int values[95]{};
            n = XPLMGetDatavi(s.ref, values, 0, 95);
            if (n < 0) n = 0;
            if (n > 95) n = 95;
            for (int i=0; i<n; ++i) buf[i] = static_cast<char>(values[i]);
            buf[n] = '\0';
        } else {
            return {};
        }
        const size_t len = std::strlen(buf);
        for (size_t i=0; i<len; ++i)
            if (buf[i] < 32 || buf[i] > 126) buf[i] = ' ';
        return std::string_view(buf, len);
    }

    template<RefLiteral Name>
    std::string_view text(char (&buf)[96]) {
        constexpr bool airbus = isAirbusName(Name.data);
        return readSlotBytes(detail::literalSlotId<Name>(), Name.data, airbus, buf);
    }

    static size_t mergeInto(char (&out)[96], size_t curLen, std::string_view layer) noexcept {
        if (layer.empty()) return curLen;
        if (curLen < layer.size()) {
            std::memset(out + curLen, ' ', layer.size() - curLen);
            curLen = layer.size();
        }
        for (size_t i=0; i<layer.size(); ++i) {
            if (layer[i] == ' ') continue;
            out[i] = (out[i] == ' ' || out[i] == layer[i]) ? layer[i] : '?';
        }
        return curLen;
    }

    std::string_view readMcduField(int u, int field, const int* colorIndices, int colorCount, char (&merged)[96]) {
        const auto& tbl = detail::mcduTable();
        size_t len = 0;
        char layerBuf[96];
        for (int i=0; i<colorCount; ++i) {
            const int c = colorIndices[i];
            auto sv = readSlotBytes(tbl.tolissSlots[u][field][c], tbl.tolissNames[u][field][c], true, layerBuf);
            len = mergeInto(merged, len, sv);
        }
        return trimView(std::string_view(merged, len));
    }

    Screen read(int unit) {
        const int u = unit - 1;
        const auto& tbl = detail::mcduTable();
        if (calibra) {
            char lineBuf[96];
            return calibraScreen([&](int i) {
                return std::string(readSlotBytes(tbl.calibraSlots[u][i], tbl.calibraNames[u][i], false, lineBuf));
            });
        }
        static constexpr int kAllColors[6] = {0,1,2,3,4,5}; // w,g,b,a,m,y
        static constexpr int kCont6Colors[2] = {1,0};       // g,w
        char buf[96];
        auto line = [&](int fieldIdx) {
            return std::string(readMcduField(u, fieldIdx, kAllColors, 6, buf));
        };
        Screen s{
            line(0), // title
            line(1), // stitle
            line(2), // label6
            std::string(readMcduField(u, 3, kCont6Colors, 2, buf)), // cont6 (gw)
            line(4), // label1
            line(5), // cont1
            ""
        };
        s.gps = gpsMessage(s.cont1);
        // label2..5 (6..9), cont2..5 (10..13), cont6 all colors (3), sp (14)
        static constexpr int kScanFields[10] = {6,7,8,9,10,11,12,13,3,14};
        for (int fIdx : kScanFields) {
            auto sv = readMcduField(u, fIdx, kAllColors, 6, buf);
            if (sv.empty()) continue;
            s.gps = gpsStatus(GpsPrimary::Unknown, s.gps, gpsMessage(sv));
            for (std::string_view key : {"TMPY","TEMPY","SEC F-PLN","SECONDARY"})
                if (sv.find(key) != sv.npos) s.markers.append(key);
        }
        return s;
    }

    void poll(double now) {
        if (now < nextPoll) return;
        nextPoll = now + .2;
        if (bindPasses < 4 && now >= nextBind) {
            if (bindPasses > 0) ++bindGen;
            ++bindPasses;
            nextBind = now + (bindPasses == 1 ? 2.0 : 8.0);
        }
        double t = num<"sim/time/total_flight_time_sec">();
        if (t < lastTime) { dest = {}; primary = GpsPrimary::Unknown; }
        lastTime = t;
        auto left = read(1), right = read(2);
        primary = gpsStatus(primary, left.gps, right.gps);
        dest.observe(left, right);
    }

    void sample(Frame& f) {
        auto& s = f.s;
        s.lat = num<"sim/flightmodel/position/latitude">();
        s.lon = num<"sim/flightmodel/position/longitude">();
        s.alt_ft = num<"sim/flightmodel/position/elevation">() / .3048;
        f.simTime = num<"sim/time/total_flight_time_sec">();
        f.iasRateKtsSec = num<"sim/cockpit2/gauges/indicators/airspeed_acceleration_kts_sec_pilot">(absent);
        if (calibra) {
            float bugs[12]{};
            if (auto ref = findLit<"sim/cockpit2/gauges/actuators/airspeed_bugs">())
                XPLMGetDatavf(ref, bugs, 0, 12);
            f.p.readCalibra(*this, bugs, s.on_ground);
        } else {
            f.p.read(*this);
        }
        if (s.on_ground) {
            // Actual surfaces, not the speedbrake lever (which can be armed).
            f.p.spoilers = num<"sim/flightmodel2/controls/speedbrake_ratio">() >= .99;
            float doors[2]{};
            auto ref = findLit<"sim/flightmodel2/engines/thrust_reverser_deploy_ratio">();
            int count = ref ? XPLMGetDatavf(ref, doors, 0, 2) : 0;
            const double fail[2] = {
                num<"sim/operation/failures/rel_revers0">(),
                num<"sim/operation/failures/rel_revers1">()
            };
            for (int i=0; i<2; ++i) {
                using R = Pfd::Reverse;
                if (fail[i] == 6) f.p.reversers[i] = R::Failed;
                else if (i < count && doors[i] > .001f) f.p.reversers[i] = doors[i] >= .999f ? R::Deployed : R::Transit;
            }
        }
        if (num<"sim/cockpit2/radios/indicators/over_inner_marker">() == 1) f.p.marker = L"IM";
        else if (num<"sim/cockpit2/radios/indicators/over_middle_marker">() == 1) f.p.marker = L"MM";
        else if (num<"sim/cockpit2/radios/indicators/over_outer_marker">() == 1) f.p.marker = L"OM";
        f.gear = num<"sim/cockpit2/controls/gear_handle_down">() > 0;
        // ToLiss A320: APPhase 5 observed with green APPROACH on PROG, gear up.
        f.fmsApproach = num<"AirbusFBW/APPhase">(-1) == 5;
        f.ls = num<"AirbusFBW/ILSonCapt">() > 0;
        f.dh = num<"toliss_airbus/performance/DH">();
        f.mda = num<"toliss_airbus/performance/MDA">();
        if (f.dh > 2500) f.dh = 0;
        if (f.mda > 30000) f.mda = 0;
        if (dest.confirmed.size() >= 6) {
            f.airport = dest.confirmed.substr(0, 4);
            f.runway = dest.confirmed.substr(4);
        }
        f.fd = (calibra ? int(num<"sim/cockpit2/autopilot/flight_director_mode">())
                        : num<"AirbusFBW/FD1Engage">()) > 0;
        int aps = -1, fds = -1;
        const int phase = calibra ? int(num<"laminar/A333/data/flight_phase">(-1)) : -1;
        int finalAppMode = -1;
        if (calibra) {
            aps = int(num<"laminar/A333/PFD/FMAs/autopilot_12_status">(-1));
            fds = int(num<"laminar/A333/PFD/FMAs/flight_dir_12_status">(-1));
            finalAppMode = int(num<"laminar/A333/PFD/FMAs/final_app_status">(-1));
            if (aps >= 0) f.ap = aps > 0;
            if (fds >= 0) f.fd = (fds & 1) != 0;
            f.ls = num<"laminar/A333/status/capt_ls_bars">() == 1;
            f.fmsApproach = phase == 6 || finalAppMode == 1;
        }
        f.toliss = !calibra;
        char layerBuf[96];
        if (f.toliss && f.ls)
            f.flsId = std::string(trimView(text<"AirbusFBW/FLS1ID">(layerBuf)));
        else
            f.flsId.clear();
        if (calibra) {
            f.pitchOrder = num<"sim/cockpit/autopilot/flight_director_pitch">(absent);
            f.bankOrder = num<"sim/cockpit/autopilot/flight_director_roll">(absent);
        }
        const int vm = int(num<"sim/cockpit2/autopilot/altitude_mode">());
        const int lm = int(num<"sim/cockpit2/autopilot/heading_mode">());

        char oneBuf[96], twoBuf[96], armedBuf[96], threeBuf[96], blueBuf[96];
        size_t oneLen = 0, twoLen = 0, armedLen = 0, threeLen = 0;
        if (!calibra) {
            oneLen = mergeInto(oneBuf, oneLen, text<"AirbusFBW/FMA1g">(layerBuf));
            oneLen = mergeInto(oneBuf, oneLen, text<"AirbusFBW/FMA1w">(layerBuf));
            oneLen = mergeInto(oneBuf, oneLen, text<"AirbusFBW/FMA1b">(layerBuf));

            twoLen = mergeInto(twoBuf, twoLen, text<"AirbusFBW/FMA2w">(layerBuf));
            auto fma2b = text<"AirbusFBW/FMA2b">(layerBuf);
            twoLen = mergeInto(twoBuf, twoLen, fma2b);
            armedLen = mergeInto(armedBuf, armedLen, fma2b);
            auto fma2m = text<"AirbusFBW/FMA2m">(layerBuf);
            twoLen = mergeInto(twoBuf, twoLen, fma2m);
            armedLen = mergeInto(armedBuf, armedLen, fma2m);

            threeLen = mergeInto(threeBuf, threeLen, text<"AirbusFBW/FMA3w">(layerBuf));
            threeLen = mergeInto(threeBuf, threeLen, text<"AirbusFBW/FMA3a">(layerBuf));
        }
        const auto blue = !calibra ? text<"AirbusFBW/FMA3b">(blueBuf) : std::string_view{};
        threeLen = mergeInto(threeBuf, threeLen, blue);
        f.athrArmed = blue.find("A/THR") != std::string_view::npos;

        std::string one(oneBuf, oneLen), two(twoBuf, twoLen), three(threeBuf, threeLen);
        // An active GA TRK can precede the first positive vertical speed.
        f.goAround = !s.on_ground && (one.find("GA TRK") != one.npos ||
            (s.vs_fpm > 0 && (vm == 10 || (one.find("TOGA") != one.npos && !f.p.takeoff))));
        if ((phase == 7 || (calibra && int(num<"laminar/A333/PFD/FMAs/ga_trk_status">(-1)) == 1)) && !s.on_ground)
            f.goAround = true;
        f.autoland = f.ap && (vm == 17 || one.find("LAND") != one.npos || one.find("FLARE") != one.npos);
        if (!calibra) setNpaGuidance(f, one, primary);
        else readA330Approach(f, *this, primary, finalAppMode == 1);

        const bool hasPublishedFma = !trimView(one).empty() || !trimView(two).empty() || !trimView(three).empty();
        if (hasPublishedFma) {
            auto width = std::max({one.size(), two.size(), three.size()});
            one.resize(width, ' '); two.resize(width, ' '); three.resize(width, ' ');
            f.armed.assign(armedBuf, armedBuf + armedLen);
        } else {
            // Standard AP modes are only a fallback when no ToLiss text is published.
            auto field = [](std::string text){ text.resize(9, ' '); return text; };
            std::string vert = vm==4?"V/S":vm==5?"LVL CHG":vm==6?"ALT":vm==8?"G/S":
                vm==9?"VNAV":vm==10?"TOGA":vm==17?"FLARE":vm==19?"FPA":"";
            std::string lat = lm==1?"HDG":lm==2?(f.ls?"LOC":"NAV"):lm==13?"NAV":lm==16?"ROLL OUT":lm==18?"TRK":"";
            const int athrOn = int(num<"sim/cockpit2/autopilot/autothrottle_on">());
            const int athrEn = int(num<"sim/cockpit2/autopilot/autothrottle_enabled">());
            std::string athr = athrOn ? (athrEn == 1 ? "SPEED" : "A/THR") : "";
            const bool ap1On = num<"AirbusFBW/AP1Engage">() != 0;
            const bool ap2On = num<"AirbusFBW/AP2Engage">() != 0;
            std::string status = ap2On ? (ap1On ? "AP1+2" : "AP2") : ap1On ? "AP1" : f.ap ? "AP" : "";
            if (calibra) {
                if (aps >= 0) status = aps==3?"AP1+2":aps==2?"AP2":aps==1?"AP1":"";
                if (int(num<"laminar/A333/PFD/FMAs/man_toga_status">(-1)) == 1) athr = "MAN TOGA";
                else if (int(num<"laminar/A333/PFD/FMAs/man_flex_status">(-1)) == 1) athr = "MAN FLX";
                else if (int(num<"laminar/A333/PFD/FMAs/man_mct_status">(-1)) == 1) athr = "MAN MCT";
                else if (int(num<"laminar/A333/PFD/FMAs/thr_clb_status">(-1)) == 1) athr = "THR CLB";
                if (lm == 2 && f.ls && int(num<"laminar/A333/PFD/FMAs/loc_star_status">(-1)) == 0) lat = "LOC*";
                if (vm == 8 && f.ls && int(num<"laminar/A333/PFD/FMAs/gs_star_status">(-1)) == 0) vert = "G/S*";
                if (vm == 6 && int(num<"laminar/A333/PFD/FMAs/alt_star_status">(-1)) == 1) vert = "ALT*";
                if (int(num<"laminar/A333/PFD/FMAs/ga_trk_status">(-1)) == 1) lat = "GA TRK";
                if (finalAppMode == 1) { vert = "FINAL APP"; lat.clear(); }
            }
            one = field(athr) + field(f.fd||f.ap?vert:"") + field(f.fd||f.ap?lat:"") + field("") + field(status);
            const int gsStat = int(num<"sim/cockpit2/autopilot/glideslope_status">());
            const int altHoldStat = int(num<"sim/cockpit2/autopilot/altitude_hold_status">());
            const int navStat = int(num<"sim/cockpit2/autopilot/nav_status">());
            two = field("") + field(gsStat==1?"G/S":altHoldStat==1?"ALT":"") +
                  field(navStat==1?(f.ls?"LOC":"NAV"):"") + field("");
            f.armed.assign(two.begin(), two.end());
            bool fd2 = calibra ? fds >= 2 : num<"AirbusFBW/FD2Engage">() > 0;
            two += field(f.fd ? (fd2 ? "1FD2" : "1FD-") : fd2 ? "-FD2" : "");
            std::string minima = f.dh > 0 ? "DH " + std::to_string(int(f.dh)) : f.mda > 0 ? "MDA " + std::to_string(int(f.mda)) : "";
            three = std::string(27, ' ') + field(minima) + field((calibra ? !athrEn : athr.empty()) ? "" : "A/THR");
        }
        f.fma = {std::wstring(one.begin(), one.end()), std::wstring(two.begin(), two.end()), std::wstring(three.begin(), three.end())};
    }
};
}
