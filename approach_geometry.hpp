// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "guidance.hpp"

namespace port {
// Reconstruct the two ends from runways.py's spherical midpoint table.
// Convert them and the transmitter through the same XP local tangent plane.
template<class World>
ApproachGeometry projectApproach(const SimState& s,const Runway& r,
                                 std::optional<Localizer> loc,World world) {
    auto unit=[](Vec3 v){ return (1./std::sqrt(dot(v,v)))*v; };
    auto origin=world(s.lat,s.lon,0.);
    auto up=unit(world(s.lat,s.lon,100.)-origin);
    auto east=unit(cross(world(s.lat+.001,s.lon,0.)-origin,up));
    auto north=cross(up,east);
    auto local=[&](double lat,double lon){
        auto v=world(lat,wrap180(lon),r.alt_m)-origin;
        return Vec2{dot(v,east),dot(v,north)};
    };
    const double half=deg(.5*r.length/6371000.);
    double dy=half*std::cos(rad(r.hdg)),dx=half*std::sin(rad(r.hdg))/std::cos(rad(r.lat));
    auto nearEnd=local(r.lat-dy,r.lon-dx),farEnd=local(r.lat+dy,r.lon+dx);
    auto delta=farEnd-nearEnd;
    ApproachGeometry out{r,.5*(nearEnd+farEnd),{}};
    out.runway.hdg=pymod(deg(std::atan2(delta.x,delta.y)),360.);
    out.runway.length=std::hypot(delta.x,delta.y);
    if(loc) {
        auto station=local(loc->lat,loc->lon);
        auto d=station-out.centre;
        if(std::hypot(d.x,d.y)<10000) out.station=station;
    }
    return out;
}

// Signed lateral distance of the beam from the eye, in metres, positive right.
inline double axisRight(Vec2 station,Vec3 eye,double course) {
    return (station.x-eye.x)*std::cos(rad(course))-(station.y-eye.y)*std::sin(rad(course));
}

// Render-only correction. Advance the cross-track estimate with ground
// velocity, never filter range to threshold. Rotate all geometry together
// about the aircraft datum so the eye offset and the other HUD cues stay live.
struct ApproachStabilizer {
    std::string airport,end;
    double last=-1,heading=0,right=0,course=0;
    double update(Frame& f,const Runway* visible) {
        if(!visible || f.s.on_ground) { last=-1; return 0; }
        auto& geo=*f.geometry;
        auto& r=geo.runway;
        const auto& s=f.s;
        const double dt=f.simTime-last;
        const double lateral=axisRight(geo.centre,{},r.hdg);
        const double yaw=wrap180(s.hdg_true-heading);
        const double predicted=right-dt*s.gs_kt*(1852./3600.)*std::sin(rad(s.trk_true-r.hdg));
        const double error=lateral-predicted;
        const bool reset=last<0 || dt<0 || dt>.25 || airport!=r.icao || end!=r.name ||
            std::abs(wrap180(r.hdg-course))>.1 || std::abs(yaw)>2 || std::abs(error)>3;
        last=f.simTime;
        airport=r.icao; end=r.name; course=r.hdg;
        if(reset) { heading=s.hdg_true; right=lateral; return 0; }
        // Shorten the time constant for sustained turns and lateral corrections.
        auto gain=[&](double delta,double scale) {
            return -std::expm1(-dt*(1+std::pow(delta/scale,2))/.16);
        };
        heading=wrap180(heading+gain(yaw,.18)*yaw);
        right=predicted+gain(error,.5)*error;
        const double turn=wrap180(s.hdg_true-heading);
        const double a=rad(turn), c=std::cos(a), sn=std::sin(a);
        const Vec2 shift=(right-lateral)*Vec2{std::cos(rad(course)),-std::sin(rad(course))};
        auto adjust=[&](Vec2 p) {
            p=p+shift;
            return Vec2{c*p.x+sn*p.y,c*p.y-sn*p.x};
        };
        geo.centre=adjust(geo.centre);
        if(geo.station) geo.station=adjust(*geo.station);
        if(f.flsAnchor) f.flsAnchor->position=adjust(f.flsAnchor->position);
        r.hdg=pymod(course+turn,360.);
        return turn;
    }
};

// Distance along the LOC to the plane through the approach threshold,
// perpendicular to the runway. The caller limits course mismatch to 15 deg.
inline double locThresholdDistance(double thresholdAlong,double beamOffset,double courseMinusRunway) {
    const double delta=rad(courseMinusRunway);
    return (thresholdAlong+beamOffset*std::sin(delta))/std::cos(delta);
}
}
