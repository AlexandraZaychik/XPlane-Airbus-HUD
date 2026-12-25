// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <cctype>
#include <optional>
#include <string>
#include <string_view>

namespace port {
inline std::string_view trimView(std::string_view s) {
    auto start=s.find_first_not_of(' ');
    return start==s.npos?std::string_view{}:s.substr(start,s.find_last_not_of(' ')-start+1);
}
inline std::string trim(std::string s) {
    auto v=trimView(s);
    return std::string(v);
}
inline void mergeLayer(std::string& out,std::string_view layer) {
    if (out.size()<layer.size()) out.resize(layer.size(),' ');
    for (size_t i=0;i<layer.size();++i) {
        if (layer[i]==' ') continue;
        out[i]=(out[i]==' '||out[i]==layer[i])?layer[i]:'?';
    }
}
enum class GpsPrimary { Unknown, Available, Lost };
inline GpsPrimary gpsMessage(std::string_view line) {
    if(line.find("GPS")==line.npos) return GpsPrimary::Unknown;
    char msg[128];
    size_t len=0;
    for(char ch:line) {
        if(ch==' ' && (len==0 || msg[len-1]==' ')) continue;
        if(len<sizeof(msg)) msg[len++]=ch;
    }
    if(len>0 && msg[len-1]==' ') --len;
    std::string_view sv(msg,len);
    if(sv.find("GPS PRIMARY LOST")!=sv.npos) return GpsPrimary::Lost;
    // Never clear a latched loss on partial, conflicting or unrelated text.
    return sv=="GPS PRIMARY" ? GpsPrimary::Available : GpsPrimary::Unknown;
}
struct Screen {
    std::string title,subtitle,label6,cont6,label1,cont1,markers;
    GpsPrimary gps=GpsPrimary::Unknown;
};
// An acknowledged loss may disappear from the scratchpad. Wait for an
// explicit recovery. Positive indications otherwise apply only while visible.
inline GpsPrimary gpsStatus(GpsPrimary previous,GpsPrimary a,GpsPrimary b) {
    if(a==GpsPrimary::Lost || b==GpsPrimary::Lost) return GpsPrimary::Lost;
    if(a==GpsPrimary::Available || b==GpsPrimary::Available) return GpsPrimary::Available;
    return previous==GpsPrimary::Lost ? previous : GpsPrimary::Unknown;
}
template<class ReadLine> Screen calibraScreen(ReadLine read) {
    auto line=[&](int i){return trim(read(i));};
    Screen s{line(0),"",line(11),line(12),line(1),line(2),""};
    if(s.title.starts_with("FROM")) s.subtitle=s.title;
    for(int i=1;i<=13;++i) {
        auto text=line(i);
        if(s.gps!=GpsPrimary::Lost) s.gps=gpsStatus(GpsPrimary::Unknown,s.gps,gpsMessage(text));
        for(auto flag:{"TMPY","TEMPY","SEC F-PLN","SECONDARY"})
            if(text.find(flag)!=text.npos) s.markers+=flag;
    }
    return s;
}
struct Destination {
    std::string confirmed, pending;
    int consecutive=0;
    void observe(const Screen& a,const Screen& b) {
        auto parseEndpoint=[](std::string_view text,std::string& idOut,std::string& rwyOut)->bool {
            if(text.size()<4) return false;
            for(size_t i=0;i<4;++i)
                if(text[i]<'A' || text[i]>'Z') return false;
            size_t pos=4, digitsStart=4;
            while(pos<text.size() && pos-digitsStart<2 && text[pos]>='0' && text[pos]<='9') ++pos;
            if(pos>digitsStart && pos<text.size() && (text[pos]=='L' || text[pos]=='C' || text[pos]=='R')) ++pos;
            const size_t nameEnd=pos;
            if(pos<text.size() && text[pos]!=' ') return false;
            idOut.assign(text.substr(0,4));
            rwyOut.assign(text.substr(4,nameEnd-4));
            return true;
        };
        std::optional<std::string> candidate;
        bool conflict=false;
        std::string init;
        for (auto* screen:{&a,&b}) {
            const auto& s=*screen;
            const bool badFlags=
                s.title.find("TMPY")!=s.title.npos || s.subtitle.find("TMPY")!=s.subtitle.npos || s.markers.find("TMPY")!=s.markers.npos ||
                s.title.find("TEMPY")!=s.title.npos || s.subtitle.find("TEMPY")!=s.subtitle.npos || s.markers.find("TEMPY")!=s.markers.npos ||
                s.title.find("SEC")!=s.title.npos || s.subtitle.find("SEC")!=s.subtitle.npos || s.markers.find("SEC")!=s.markers.npos ||
                s.title.find('?')!=s.title.npos || s.subtitle.find('?')!=s.subtitle.npos || s.markers.find('?')!=s.markers.npos;
            if (badFlags) continue;
            if (s.title=="INIT" && s.label1.find("FROM/TO")!=s.label1.npos) {
                auto pos=s.cont1.rfind('/');
                if (pos!=s.cont1.npos && pos+5<=s.cont1.size()) init=s.cont1.substr(pos+1,4);
            }
            if (!s.label6.starts_with("DEST") ||
                (!s.subtitle.starts_with("FROM") && s.label6.find("DIST")==s.label6.npos)) continue;
            std::string id, name, value;
            if (parseEndpoint(s.cont6,id,name)) {
                if (!name.empty() && id!="PPOS" && id!="NONE") {
                    int n=(name[0]-'0');
                    if (name.size()>=2 && std::isdigit(static_cast<unsigned char>(name[1])))
                        n=n*10+(name[1]-'0');
                    else
                        name="0"+name;
                    if (n>=1 && n<=36) value=id+name;
                }
            }
            if (candidate && *candidate!=value) conflict=true;
            candidate=value;
        }
        if (!init.empty() && !confirmed.starts_with(init)) confirmed.clear();
        if (conflict || (candidate && !init.empty() && !candidate->starts_with(init))) {
            *this={}; return;
        }
        if (!candidate) { pending.clear(); consecutive=0; return; }
        if (*candidate!=confirmed) confirmed.clear();
        if (pending!=*candidate) { pending=*candidate; consecutive=0; }
        if (++consecutive>=2) { confirmed=pending; consecutive=2; }
    }
};
}
