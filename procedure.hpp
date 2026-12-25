// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "npa.hpp"
#include <map>
#include <regex>

namespace port {
struct NdTitle {
    std::string modes, runway, variant;
    bool operator==(const NdTitle&) const = default;
    bool matches(const std::string& type,const std::string& id) const {
        if(type.size()!=1 || modes.find(type)==std::string::npos) return false;
        auto base=type+runway;
        if(variant.empty()) return id==base;
        return id==base+"-"+variant || (runway.size()==3 && id==base+variant);
    }
};

inline std::optional<NdTitle> parseNd(std::string text) {
    std::erase_if(text,[](char c){return c==' ' || c=='\r' || c=='\n';});
    // Only correct O in the two mandatory numeric positions. Never repair
    // the approach type, parallel runway or procedure suffix by guessing.
    static const std::regex format("^(ILS|GLS|RNP|RNV|RNAV|VOR|VOR/DME|NDB|LOC)([O0-9]{2})([LCR]?)(?:-([A-Z]))?$");
    static const std::regex glsCompact("^GLS([O0-9]{2})([LCR])([A-Z])$");
    std::smatch m;
    std::string type,number,side,variant;
    if(std::regex_match(text,m,format)) {
        type=m[1].str(); number=m[2].str(); side=m[3].str(); variant=m[4].str();
    } else if(std::regex_match(text,m,glsCompact)) {
        type="GLS"; number=m[1].str(); side=m[2].str(); variant=m[3].str();
    } else return {};
    std::replace(number.begin(),number.end(),'O','0');
    if(number=="00" || number>"36") return {};
    const auto modes=type=="ILS"?"I":type=="GLS"?"J":type=="LOC"?"L":type=="VOR"?"VD":
        type=="VOR/DME"?"D":type=="NDB"?"NQ":type=="RNP"?"RH":"R";
    return NdTitle{modes,number+side,variant};
}

struct FinalLeg {
    Vec2 origin; // lat/lon of downstream fix or RF centre
    double course,length,downstream;
    double radius=0;
    int turn=0; // clockwise positive
    double magnetic=absent;
    struct Error { double left,remaining; };
    std::optional<Error> project(const SimState& s) const {
        auto q=enu(origin.x,origin.y,s.lat,origin.y+wrap180(s.lon-origin.y));
        double tangent=course, left,remaining;
        if(turn) {
            double bearing=deg(std::atan2(q.x,q.y));
            tangent=bearing+turn*90.;
            remaining=radius*rad(pymod(turn*(course-bearing),360.));
            left=turn*(std::hypot(q.x,q.y)-radius);
        } else {
            if(std::isfinite(magnetic) &&
               !(std::abs(wrap180(course-magnetic-s.hdg_true+s.hdg_mag))<=3)) return {};
            auto h=rad(course);
            remaining=-(q.x*std::sin(h)+q.y*std::cos(h));
            left=q.y*std::sin(h)-q.x*std::cos(h);
        }
        if(!(remaining>0 && remaining<=length+.001 && std::abs(left)<=1852 &&
             std::abs(wrap180(s.trk_true-tangent))<=30)) return {};
        return Error{left,remaining+downstream};
    }
};

struct NdProfile {
    std::string id,fix;
    double fpa=absent, touchdown=absent;
    double anchorLat=absent,anchorLon=absent,trueCourse=absent;
    bool endpoint=false;
    // Keep the actual MAP distinct from the threshold used by the FLS symbol.
    double mapLat=absent,mapLon=absent,mapFt=absent,legM=absent;
    std::string glsIdent;
    int glsChannel=0;
    double glsCourse=absent;

    std::vector<FinalLeg> legs; // MAP backwards, contiguous published descent only
    void applyDeviation(Frame& f) const {
        if(!f.gps || !f.fmsApproach || f.goAround || f.s.on_ground ||
           !std::isfinite(f.s.lat) || !std::isfinite(f.s.lon)) return;
        if(f.ls) {
            if(!f.toliss || !f.flsAnchor || legs.empty() || !flsVertical(landingMode(f))) return;
            auto e=legs.front().project(f.s);
            if(!e || e->remaining<100) return;
            // Simulator estimates, not calibrated MMR sensitivities. Positive right/down.
            if(landingMode(f)==LandingMode::Floc && !f.p.locUnavailable && !std::isfinite(f.p.loc))
                f.p.loc=deg(std::atan2(e->left,e->remaining))/.8;
            if(!f.p.gsUnavailable && !std::isfinite(f.p.gs) && f.p.altOK && std::isfinite(f.s.ind_alt_ft))
                f.p.gs=(deg(std::atan2((f.s.ind_alt_ft-mapFt)*.3048,e->remaining))+fpa)/.4;
            return;
        }
        if(!f.p.npaValid) return;
        std::optional<FinalLeg::Error> best;
        for(const auto& leg:legs) {
            auto e=leg.project(f.s);
            if(e && (!best || std::abs(e->left)<std::abs(best->left))) best=e;
        }
        if(!best) return;
        auto [left,remaining]=*best;
        // CSN 24508: two dots each side. Screen positive is right/down.
        auto dots=[](double value) {
            // ENU roundoff at exactly two dots must not open the symbol.
            return std::abs(std::abs(value)-2.)<1e-9?std::copysign(2.,value):value;
        };
        f.p.ldev=dots(left/185.2);
        if(f.p.altOK && std::isfinite(f.s.ind_alt_ft)) {
            const double targetFt=mapFt+remaining*std::tan(rad(-fpa))/.3048;
            f.p.vdev=dots((f.s.ind_alt_ft-targetFt)/100.);
        }
    }
};

// XP runway records use D[D]DMMSSss. A named MAP such as UU500 must
// independently agree with the actual threshold before using its altitude.
inline double ndCoordinate(const std::string& raw,bool latitude) {
    const int digits=latitude?2:3;
    if(raw.size()!=digits+7 || raw.find_first_not_of("0123456789",1)!=std::string::npos) return absent;
    int sign=raw[0]==(latitude?'N':'E')?1:raw[0]==(latitude?'S':'W')?-1:0;
    auto d=cifpNumber(raw.substr(1,digits)),m=cifpNumber(raw.substr(1+digits,2)),s=cifpNumber(raw.substr(3+digits));
    if(!sign || !d || !m || !s || *m>=60 || *s>=6000) return absent;
    double angle=*d+*m/60.+*s/360000.;
    return angle<=(latitude?90:180)?sign*angle:absent;
}

// One earth_fix scan per lookup, including all RF centres.
struct AirportFixes {
    std::map<std::pair<std::string,std::string>,OptVec2> fixes;
    AirportFixes(const std::filesystem::path& nav,const std::string& airport) {
        std::ifstream input(nav/"earth_fix.dat");
        for(std::string row;std::getline(input,row);) {
            if(row.find(airport)==row.npos) continue;
            std::istringstream values(row);
            double lat,lon;
            std::string name,icao,area;
            if(!(values>>lat>>lon>>name>>icao>>area) || icao!=airport ||
               !(std::abs(lat)<=90 && std::abs(lon)<=180)) continue;
            auto [it,unique]=fixes.emplace(std::make_pair(name,area),Vec2{lat,lon});
            if(!unique) it->second.reset();
        }
    }
    OptVec2 operator()(const std::string& name,const std::string& area) const {
        auto it=fixes.find({name,area});
        return it==fixes.end()?OptVec2{}:it->second;
    }
};
inline bool ndAtThreshold(const std::filesystem::path& nav,const std::string& airport,
                          const std::string& fix,const std::string& region,double lat,double lon) {
    auto point=AirportFixes(nav,airport)(fix,region);
    if(!point) return false;
    auto delta=enu(lat,lon,point->x,lon+wrap180(point->y-lon));
    return std::hypot(delta.x,delta.y)<=75;
}

// XP NavXP1200 row 15: GBAS/GLS reference path (channel, slope*1000+trueCourse, ident, airport, region, runway, GLS).
inline void glsLookup(const std::filesystem::path& nav,const std::string& airport,
                      const std::string& runway,const std::string& ident,const std::string& region,NdProfile& out) {
    if(ident.empty() || ident.size()>5) return;
    std::ifstream input(nav/"earth_nav.dat");
    for(std::string row;std::getline(input,row);) {
        if(!row.starts_with("15 ") || row.find(airport)==row.npos) continue;
        std::istringstream values(row);
        int type=0,range=0;
        double lat=0,lon=0,elev=0,rawVal=0;
        std::string chText,id,ap,reg,rw,tag;
        if(!(values>>type>>lat>>lon>>elev>>chText>>range>>rawVal>>id>>ap>>reg>>rw>>tag)) continue;
        if(type!=15 || tag!="GLS" || ap!=airport || rw!=runway || id!=ident) continue;
        if(!region.empty() && reg!=region) continue;
        auto ch=cifpNumber(chText);
        if(!ch || *ch<=0 || *ch>99999 || !std::isfinite(rawVal) || rawVal<0) continue;
        out.glsIdent=id;
        out.glsChannel=*ch;
        const double crs=std::fmod(rawVal,1000.);
        if(rawVal>=100000. && crs>=0. && crs<=360.) {
            out.glsCourse=crs==360.?0.:crs;
            if(!std::isfinite(out.fpa)) {
                const double gs=std::floor(rawVal/1000.)/100.;
                if(gs>=1. && gs<=8.) out.fpa=-gs;
            }
        }
        return;
    }
}

inline NdProfile ndLookup(const std::filesystem::path& root,const std::string& airport,const NdTitle& title) {
    if(root.empty() || airport.size()!=4 || airport.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZ")!=airport.npos) return {};
    auto nav=navigationDirectory(root);
    std::ifstream input(nav/"CIFP"/(airport+".dat"));
    std::optional<int> elevation;
    double lat=absent,lon=absent;
    using Row=std::array<std::string,32>;
    Row map{},previous{};
    std::vector<Row> finalRows;
    std::string id;
    const auto rw="RW"+title.runway;
    for(std::string row;std::getline(input,row);) {
        if(row.starts_with("RWY:") && trim(row.substr(0,row.find(',')))=="RWY:"+rw) {
            auto fields=cifpFields(row);
            if(elevation || !(elevation=cifpNumber(fields[3]))) return {};
            // Different nav cycles use either ';N...' or ',N...' here.
            auto start=fields[7].find_first_of("NS");
            if(start!=std::string::npos) {
                lat=ndCoordinate(fields[7].substr(start),true);
                lon=ndCoordinate(fields[8],false);
            } else {
                lat=ndCoordinate(fields[8],true);
                lon=ndCoordinate(fields[9],false);
            }
        } else if(row.starts_with("APPCH:")) {
            auto fields=cifpFields(row);
            if(!fields[3].empty() || !title.matches(fields[1],fields[2])) continue;
            if(!id.empty() && id!=fields[2]) return {}; // e.g. R and H both plausible
            id=fields[2];
            if(map[0].empty()) finalRows.push_back(fields);
            // The fourth character marks the MAP. Do not treat the missed
            // approach's FA leg referencing the same runway as another final.
            if(fields[8].size()!=4 || fields[8][3]!='M' || fields[8][2]=='M') {
                if(map[0].empty()) previous=fields;
                continue;
            }
            if(!map[0].empty()) return {};
            map=fields;
        }
    }
    if(!elevation || id.empty() || map[0].empty()) return {};
    NdProfile p{id,map[4]};
    auto angle=cifpNumber(map[28]);
    if(angle && *angle <= -100 && *angle >= -800) p.fpa=*angle/100.;
    if(id[0]=='J') {
        glsLookup(nav,airport,title.runway,map[13],map[14],p);
        return p;
    }
    if(!std::isfinite(p.fpa)) return p;
    if(id[0]=='I' || id[0]=='L') return p; // never synthesize raw ILS touchdown
    auto altitude=cifpNumber(map[23]);
    if(!altitude || !map[22].empty()) return p;
    double height=double(*altitude)-*elevation;
    const bool runwayFix=map[4]==rw || map[4]=="RWY"+title.runway;
    const AirportFixes lookup(nav,airport);
    auto end=runwayFix?OptVec2{Vec2{lat,lon}}:lookup(map[4],map[5]);
    if(!end) return p;
    auto toThreshold=enu(end->x,end->y,lat,end->y+wrap180(lon-end->y));
    const bool atThreshold=runwayFix || std::hypot(toThreshold.x,toThreshold.y)<=75;
    if(atThreshold && height>=20 && height<=100)
        p.touchdown=height*.3048/std::tan(rad(-p.fpa));
    // Infer a straight final only. A MAP alone is not an FLS anchor.
    if(!std::isfinite(lat) || !std::isfinite(lon) || (map[11]!="TF" && map[11]!="CF")) return p;
    auto from=lookup(previous[4],previous[5]);
    if(!from) return p;
    auto leg=enu(end->x,end->y,from->x,end->y+wrap180(from->y-end->y));
    double length=std::hypot(leg.x,leg.y);
    if(!(length>=100 && length<60000)) return p;
    if(atThreshold) {
        if(!std::isfinite(p.touchdown)) return p;
        p.anchorLat=lat; p.anchorLon=lon;
    } else {
        // Conservative implementation checks, not FCOM limits. Require
        // continuous descent and a plausible crossing height at the runway.
        double along=-(leg.x*toThreshold.x+leg.y*toThreshold.y)/length;
        double lateral=(leg.x*toThreshold.y-leg.y*toThreshold.x)/length;
        double crossing=height-along*std::tan(rad(-p.fpa))/.3048;
        if(previous[28]!=map[28] || !(along>75 && along<10000 &&
           std::abs(lateral)<150 && crossing>=20 && crossing<=100)) return p;
        p.endpoint=true;
        p.anchorLat=end->x; p.anchorLon=end->y;
    }
    p.mapLat=end->x; p.mapLon=end->y;
    p.mapFt=*altitude; p.legM=length;
    p.trueCourse=pymod(deg(std::atan2(-leg.x,-leg.y)),360.);
    double downstream=0;
    for(size_t i=finalRows.size()-1;i>0;--i) {
        const auto& row=finalRows[i]; const auto& prev=finalRows[i-1];
        if(row[28]!=map[28]) break;
        if(i+1<finalRows.size()) from=lookup(prev[4],prev[5]);
        if(!from) break;
        auto delta=enu(end->x,end->y,from->x,end->y+wrap180(from->y-end->y));
        FinalLeg segment{*end,pymod(deg(std::atan2(-delta.x,-delta.y)),360.),
                         std::hypot(delta.x,delta.y),downstream};
        if(row[11]=="CF") {
            auto course=cifpNumber(row[20]);
            if(!course || *course<0 || *course>3600) break;
            segment.magnetic=*course/10.;
        } else if(row[11]=="RF") {
            auto centre=lookup(row[30],row[31]);
            auto radius=cifpNumber(row[17]);
            if(!centre || !radius || *radius<=0 || (row[9]!="L" && row[9]!="R")) break;
            auto radial=[&](Vec2 x) {return enu(centre->x,centre->y,x.x,centre->y+wrap180(x.y-centre->y));};
            auto a=radial(*from),b=radial(*end);
            segment.origin=*centre;
            segment.radius=*radius*1.852;
            if(std::abs(std::hypot(a.x,a.y)-segment.radius)>40 ||
               std::abs(std::hypot(b.x,b.y)-segment.radius)>40) break;
            segment.turn=row[9]=="R"?1:-1;
            segment.course=deg(std::atan2(b.x,b.y));
            segment.length=segment.radius*rad(pymod(segment.turn*(segment.course-deg(std::atan2(a.x,a.y))),360.));
        } else if(row[11]!="TF") break;
        if(!(segment.length>=100 && segment.length<60000)) break;
        p.legs.push_back(segment);
        downstream+=segment.length;
        if(prev[8].size()==4 && prev[8][3]=='F') break;
        end=from;
    }
    return p;
}

struct NdResult {
    std::string destination;
    double time=-1;
    bool observed=false;
    NdProfile profile;
    bool fresh(const Frame& f) const {
        if(time<0 || f.time<time || f.time-time>3 || f.goAround || profile.id.empty()) return false;
        return true;
    }
    bool usable(const Frame& f) const {
        if(!fresh(f)) return false;
        if(profile.id[0]=='I' || profile.id[0]=='L' || profile.id[0]=='J') return f.ls;
        // LS alone does not prove that a non-ILS procedure uses FLS.
        return !f.ls || (f.fmsApproach && flsIndicated(f));
    }
    void supplyDestination(Frame& f) const {
        if(!f.airport.empty() || !f.runway.empty() || destination.size()<6 || !usable(f)) return;
        f.airport=destination.substr(0,4);
        f.runway=destination.substr(4);
    }
    void apply(Frame& f) const {
        if(destination.empty()) return;
        if(fresh(f) && (destination==f.airport+f.runway || (f.airport.empty() && f.runway.empty()))) {
            f.ndIls=profile.id.starts_with("I");
            f.ndGls=profile.id.starts_with("J");
        }
        if(destination!=f.airport+f.runway) return;
        f.ndObserved=observed;
        if(!usable(f)) return;
        f.procedure=profile.id;
        f.procedureFpa=profile.fpa;
        if(profile.id.starts_with("J")) {
            f.glsIdent.assign(profile.glsIdent.begin(),profile.glsIdent.end());
            f.glsChannel=profile.glsChannel;
            f.glsCourse=profile.glsCourse;
        } else {
            f.glsIdent.clear();
            f.glsChannel=0;
            f.glsCourse=absent;
        }
        f.flsAnchor.reset();
        if(f.ls && flsIndicated(f) && std::isfinite(profile.trueCourse)) {
            auto pos=enu(f.s.lat,f.s.lon,profile.anchorLat,f.s.lon+wrap180(profile.anchorLon-f.s.lon));
            if(std::isfinite(pos.x) && std::isfinite(pos.y))
                f.flsAnchor=FlsAnchor{pos,profile.trueCourse,profile.endpoint};
        }
        selectCaptainVertical(f);
        profile.applyDeviation(f);
        if(!f.ls) {
            if(f.fmsApproach) f.p.npa=true;
            if(f.geometry && f.gps && profile.touchdown>0 && profile.touchdown<f.geometry->runway.length)
                f.npaTouchdownM=profile.touchdown;
        }
    }
};

struct NdResolver {
    std::filesystem::path root;
    NdResult result;
    std::optional<NdTitle> pending;
    bool lookedUp=false;
    std::vector<std::string> candidates;
    NdResult update(const std::vector<std::string>& nearby,double time,const std::string& text) {
        if(candidates!=nearby || time<result.time || time-result.time>3) {
            candidates=nearby;
            result={};
            pending.reset();
            lookedUp=false;
        }
        result.time=time;
        if(!text.empty()) result.observed=true;
        auto title=parseNd(text);
        if(!title || title!=pending) {
            result.destination.clear();
            result.profile={};
            pending=title;
            lookedUp=false;
        } else if(!lookedUp) {
            // An ND title has no ICAO. Require a unique local procedure.
            for(const auto& key:candidates) {
                if(key.size()<6 || key.substr(4)!=title->runway || key==result.destination) continue;
                auto match=ndLookup(root,key.substr(0,4),*title);
                if(match.id.empty()) continue;
                if(!result.destination.empty()) {
                    result.destination.clear();
                    result.profile={};
                    break;
                }
                result.destination=key;
                result.profile=std::move(match);
            }
            lookedUp=true;
        }
        return result;
    }
};

// XP exposes the final approach segment directly on aircraft using its FMS.
// Resolve on the render worker, never read CIFP files in an XPLM callback.
struct FasReader {
    std::filesystem::path root;
    NdResolver resolver{root};
    std::string previous;
    double next=0;
    NdResult update(const Frame& f,const Runways& db) {
        if(f.fasId.empty()) {
            if(!previous.empty()) { resolver=NdResolver{root}; previous.clear(); }
            return {};
        }
        if(previous==f.fasId && f.time<next && f.time>=resolver.result.time) return resolver.result;
        previous=f.fasId;
        next=f.time+.25;
        static const std::regex format("^(RNV|RNAV|RNP)([0-9]{2}[LCR]?)-?([A-Z]?)$");
        std::smatch m;
        if(!std::regex_match(previous,m,format)) { resolver=NdResolver{root}; return {}; }
        std::string title=m[1].str()+m[2].str();
        if(m[3].length()) title+="-"+m[3].str();
        std::vector<std::string> keys;
        const auto runway=m[2].str();
        for(const auto& r:db.rows)
            if(r.name==runway && Runways::inRange(f.s,r)) keys.push_back(r.icao+r.name);
        return resolver.update(keys,f.time,title);
    }
};
}
