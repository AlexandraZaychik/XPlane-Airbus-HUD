// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "guidance.hpp"
#include <charconv>
#include <filesystem>

namespace port {
inline std::filesystem::path navigationDirectory(const std::filesystem::path& root) {
    std::error_code error;
    auto path=root/"Custom Data";
    return std::filesystem::is_directory(path/"CIFP",error) ? path : root/"Resources/default data";
}

inline std::optional<int> cifpNumber(const std::string& field) {
    int n=0;
    const char* end=field.data()+field.size();
    auto result=std::from_chars(field.data(),end,n);
    if(result.ec!=std::errc{} || result.ptr!=end) return {};
    return n;
}

inline std::array<std::string,32> cifpFields(const std::string& line) {
    std::istringstream in(line);
    std::array<std::string,32> fields;
    for(auto& field:fields) {
        if(!std::getline(in,field,',')) break;
        field=trim(field);
    }
    return fields;
}
// XP CIFP runway fix altitude minus threshold elevation gives crossing
// height. This estimates a fixed point on the pavement, not a flight-path
// prediction. DEST alone cannot disambiguate conflicting final profiles.
inline double npaTouchdown(std::istream& file,const std::string& runway) {
    std::optional<int> elevation,altitude,angle;
    const auto fix="RW"+runway;
    std::string line;
    while(std::getline(file,line)) {
        // Numeric runway identifiers in XP can be padded ("RWY:RW19 ,").
        // Compare the entire trimmed field so RW19L cannot match RW19.
        bool threshold=line.starts_with("RWY:") && trim(line.substr(0,line.find(',')))=="RWY:"+fix;
        if(!threshold && !line.starts_with("APPCH:")) continue;
        auto fields=cifpFields(line);
        if(threshold) {
            auto value=cifpNumber(fields[3]);
            if(!value || (elevation && elevation!=value)) return absent;
            elevation=value;
        } else if((fields[4]==fix || fields[4]=="RWY"+runway) && fields[3].empty() &&
                  (fields[1]=="R" || fields[1]=="H" || fields[1]=="V" || fields[1]=="N")) {
            auto alt=cifpNumber(fields[23]),vpa=cifpNumber(fields[28]);
            if(!fields[22].empty() || !alt || !vpa || *vpa > -100 || *vpa < -800 ||
               (altitude && (altitude!=alt || angle!=vpa))) return absent;
            altitude=alt;
            angle=vpa;
        }
    }
    if(!elevation || !altitude || !angle) return absent;
    const double height=double(*altitude)-*elevation;
    if(height<20 || height>100) return absent;
    const double degrees=-angle.value()/100.;
    return height*.3048/std::tan(rad(degrees));
}

struct NpaCache {
    std::filesystem::path root;
    std::string destination;
    double distance=absent;
    void apply(Frame& f) {
        if(f.ndObserved || !f.geometry || f.ls || !f.p.npa || !f.gps || root.empty()) return;
        if(destination!=f.airport+f.runway) {
            destination=f.airport+f.runway;
            auto path=navigationDirectory(root)/"CIFP";
            std::ifstream file(path/(f.airport+".dat"));
            distance=npaTouchdown(file,f.runway);
        }
        if(distance>0 && distance<f.geometry->runway.length) f.npaTouchdownM=distance;
    }
};
}
