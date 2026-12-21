#pragma once
#include "guidance.hpp"
#include <array>

namespace port {
// Birdie canvas, fixed in aircraft angular coordinates. No camera zoom or head
// rotation is baked into the worker's image. Runway geometry retains eye position.
enum class A330Pane { Original, V2, V3 };
struct Collimator {
    static constexpr int width=1280,height=1024;
    static constexpr double cx=640,cy=329.143,focal=36.5714*180/kPi;
    std::array<Vec2,16> pane{};
    double matrix[3][3]{};
    double eye[3]{};

    void prepare(Frame& f,int scale=1) const {
        f.paneCanvas.assign(pane.begin(),pane.end());
        f.width=width*scale; f.height=height*scale;
        f.ox=0; f.oy=(height*.5-cy)*scale;
        f.s.cam_vfov=deg(2*std::atan(.5*height/focal));
        f.s.cam_yaw=f.s.cam_pitch=f.s.cam_roll=0;
        f.s.cam_eye_x=eye[0]; f.s.cam_eye_y=eye[1]; f.s.cam_eye_z=-eye[2];
    }

    // Return normalized device coordinates for an aircraft-fixed direction.
    // Homogeneous w=0 discards translation, keeping distant symbols at infinity.
    bool project(double u,double v,Vec2& out,double* inverseDepth=nullptr) const {
        auto dot=[&](int i) {
            return matrix[i][0]*(u-cx)+matrix[i][1]*(cy-v)-matrix[i][2]*focal;
        };
        const double w=dot(2);
        if (!(w>1e-4)) return false;
        if (inverseDepth) *inverseDepth=1./w;
        out={dot(0)/w,dot(1)/w};
        return true;
    }

    bool update(const float* a,const float* p,bool calibra=false,bool lr330=false,A330Pane version=A330Pane::Original) {
        for (int i=0;i<16;++i) if (!std::isfinite(a[i]) || !std::isfinite(p[i])) return false;
        if (p[0]<=0 || p[5]<=0 || p[11]>-.9 || std::abs(a[15]-1)>.001) return false;
        for (int col=0;col<3;++col) {
            eye[col]=0;
            for (int k=0;k<3;++k) eye[col]-=a[4*col+k]*a[12+k];
            for (int row=0;row<3;++row) {
                double sum=0;
                for (int k=0;k<3;++k) sum+=p[4*k+(row==2?3:row)]*a[4*col+k];
                matrix[row][col]=sum;
            }
        }
        // The pane is near the eye. Intersect the rays from this frame's eye
        // through its rim with the angular canvas, independent of head rotation.
        // Shared FBW combiner opening in deployed OBJ metres. The top rail reaches
        // y=.709 and the right bracket x=-.3903. Allow for rim depth and
        // parallax at the captain eye. Keep the glass corners convex for GL_TRIANGLE_FAN.
        static constexpr double aperture[][2]={
            {-.619,.565}, {-.616,.560}, {-.594,.544}, {-.586,.541},
            {-.423,.541}, {-.416,.544}, {-.399,.560}, {-.396,.565},
            {-.396,.687}, {-.399,.691}, {-.416,.704}, {-.423,.706},
            {-.585,.706}, {-.593,.703}, {-.616,.686}, {-.619,.681},
        };
        static_assert(std::size(aperture)==std::tuple_size_v<decltype(pane)>);
        // OBJ attachment minus reference CG, feet. A330 mesh offsets are metres.
        const double dx=calibra?.04:0, dy=calibra?4.34:4.4, dz=lr330?(19.45-97.0):calibra?-69.834:-33.25;
        const bool revisedPane=version!=A330Pane::Original;
        const bool v3=version==A330Pane::V3;
        for (size_t i=0;i<pane.size();++i) {
            const double x=aperture[i][0]-(v3?.037:0); double y=aperture[i][1];
            // Keep upper clearance below the rigid rail. Only the pane extends down.
            if (revisedPane && i<8) y=.7164002+(y-.7164002)*1.15;
            // Mid-plane of the 5.5 mm combiner, tilted four degrees.
            const double z=-3.8695-.06993*(y-.7164)+(v3?.073:revisedPane?.046:0);
            if (revisedPane) y+=v3?.069:.055;
            const double distance=eye[2]-(z+dz*.3048);
            if (!(distance>.01)) return false;
            pane[i]={cx+focal*(x+dx*.3048-eye[0])/distance,
                     cy-focal*(y+dy*.3048-eye[1])/distance};
        }
        return true;
    }
};
}
