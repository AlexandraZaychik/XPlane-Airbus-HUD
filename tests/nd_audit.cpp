// SPDX-License-Identifier: GPL-3.0-only
#include "hud.hpp"
#include "nd.hpp"
#include <iostream>

// Local XP AIRAC 2612 r2 checks. Optional input is a sequence of raw
// CAPT/FO GL_RGBA pairs from a legacy recording. Only CAPT is recognized.
int main(int argc,char** argv) {
    using namespace port;
    if(argc<2) return 2;
    int failed=0,count=0;
    auto test=[&](bool ok,const char* name) {
        std::cout<<(ok?"PASS ":"FAIL ")<<name<<'\n';
        ++count;
        if(!ok) ++failed;
    };
    auto root=std::filesystem::path(argv[1]);
    {
        FasReader reader{root};
        Runways db;
        Runway r{};
        r.icao="ZUUU"; r.name="02L"; r.lat=30.578526; r.lon=103.94700455; r.hdg=21.84;
        db.rows.push_back(r);
        Frame f;
        f.s.lat=r.lat; f.s.lon=r.lon; f.s.trk_true=r.hdg; f.fasId="RNV02L";
        test(reader.update(f,db).destination.empty(),"A330 requires confirmation");
        f.time=.3;
        auto result=reader.update(f,db);
        test(result.destination=="ZUUU02L" && result.profile.fpa==-3,"A330 FAS resolves ZUUU");
        f.fasId="IFNW";
        test(reader.update(f,db).destination.empty(),"A330 rejects ILS ident for RNAV");
        f.fasId="RNV08Y"; r.icao="ZGDY"; r.name="08"; db.rows={r};
        reader.update(f,db); f.time+=.3;
        test(reader.update(f,db).profile.fpa==-2.8,"A330 procedure suffix");
    }
    auto lookup=[&](const char* airport,const char* name) {
        auto title=parseNd(name);
        return title?ndLookup(root,airport,*title):NdProfile{};
    };
    test(readNd({}).empty(),"empty strip");
    test(!parseNd("ILS37L-X") && !parseNd("ILS02L-?") && !parseNd("LS02L-X"),"reject invalid runway or ambiguous name");
    for(auto variant:{"X","Y","Z"}) {
        auto title=std::string("ILS02L-")+variant;
        auto p=lookup("ZUUU",title.c_str());
        test(p.id==std::string("I02L")+variant && p.fix=="RW02L" && p.fpa==-3 && !std::isfinite(p.touchdown),title.c_str());
    }
    test(lookup("ZUUU","ILS02L").id.empty() && lookup("ZUUU","ILS02L-B").id.empty(),"never guess suffix");
    test(parseNd("GLS28L") && parseNd("GLS07C-Z") && parseNd("GLS07CZ") &&
         parseNd("GLSO7C-Y") && parseNd("GLS01-Z") &&
         !parseNd("GLS07C-?") && !parseNd("GLS37L"),"GLS ND title parsing");
    {
        auto g1=lookup("EDDF","GLS07C-Y");
        test(g1.id=="J07CY" && g1.fpa==-3.2 && g1.glsIdent=="G07M" && g1.glsChannel==29379 &&
             std::abs(g1.glsCourse-69.642)<.01 && !std::isfinite(g1.touchdown),"EDDF GLS07C-Y row 15 lookup");
        auto g2=lookup("EDDF","GLS07CZ");
        test(g2.id=="J07CZ" && g2.fpa==-3.0 && g2.glsIdent=="G07P" && g2.glsChannel==31023 &&
             std::abs(g2.glsCourse-69.642)<.01,"EDDF GLS07CZ compact title lookup");
        auto g3=lookup("KSFO","GLS28L");
        test(g3.id=="J28L" && g3.fpa==-2.85 && g3.glsIdent=="G28B" && g3.glsChannel==21037,"KSFO GLS28L lookup");
        auto g4=lookup("RJTT","GLS34L");
        test(g4.id=="J34L" && g4.fpa==-3.0 && g4.glsIdent=="A34A" && g4.glsChannel==22718,"RJTT GLS34L non-G ident");
        auto g5=lookup("ENLK","GLS20");
        test(g5.id=="J20" && g5.fpa==-3.9 && g5.glsIdent=="G20P" && g5.glsChannel==2945,"ENLK GLS20 SCAT-I channel");
        Frame gf{};
        gf.toliss=gf.fmsApproach=true; gf.time=2; gf.airport="EDDF"; gf.runway="07C";
        NdResult res{"EDDF07C",2,true,g2};
        gf.ls=false; gf.p.slope=3.5; gf.flsId="EDDF07C";
        res.apply(gf);
        test(gf.ndGls && !gf.ndIls && gf.procedure.empty() && gf.glsChannel==0 && !gf.p.npa,
             "GLS LS off keeps ndGls only, no NPA");
        gf.ls=true;
        res.apply(gf);
        test(gf.ndGls && gf.procedure=="J07CZ" && gf.glsIdent==L"G07P" && gf.glsChannel==31023 &&
             std::abs(gf.glsCourse-69.642)<.01 && landingMode(gf)==LandingMode::Radio &&
             !flsIndicated(gf) && glsIndicated(gf) && finalFpa(gf)==-3.0,
             "GLS LS on overrides stale FLS1ID and ILS slope");
        Frame supply{}; supply.time=2; supply.ls=false;
        res.supplyDestination(supply);
        test(supply.airport.empty(),"GLS destination rejected with LS off");
        supply.ls=true;
        res.supplyDestination(supply);
        test(supply.airport+supply.runway=="EDDF07C","GLS destination supplied with LS on");
        gf.time=6; gf.ndGls=false; gf.procedure.clear(); gf.glsChannel=0; gf.glsIdent.clear(); gf.glsCourse=absent;
        res.apply(gf);
        test(!gf.ndGls && gf.procedure.empty() && gf.glsChannel==0,"stale GLS rejected");
    }
    auto a=lookup("ZGDY","RNP08-Y"),b=lookup("ZGDY","RNV08-Z");
    test(a.id=="R08-Y" && b.id=="R08-Z" && a.fpa==-2.8 && b.fpa==-3.2 &&
        a.touchdown>b.touchdown && b.touchdown>0,"same runway, two distinct angles and touchdown points");
    auto p=lookup("ZUUU","RNP02L");
    std::cout<<p.id<<" fix="<<p.fix<<" FPA="<<p.fpa<<" touchdown="<<p.touchdown<<" m\n";
    test(p.id=="R02L" && p.fix=="UU500" && p.fpa==-3 && std::abs(p.touchdown-290.797)<.01,"ZUUU named MAP verified via earth_fix");
    test(!ndAtThreshold(navigationDirectory(root),"ZUUU","UU500","ZU",31.,104.),"reject distant fix");
    test(std::abs(lookup("ZUCK","RNAV02L").touchdown-290.797)<.01,"ZUCK explicit runway fix");
    test(std::abs(lookup("ZBAA","RNP19-X").touchdown-290.797)<.01,"ZBAA padded runway name");
    auto vor=lookup("ZUUU","VOR02L");
    test(vor.id=="D02L" && vor.fpa==-3 && !std::isfinite(vor.touchdown),"VOR MAP off runway gives no touchdown");
    test(!p.endpoint && p.trueCourse>20 && p.trueCourse<24,"ZUUU R02L threshold and TF course");
    test(vor.endpoint && vor.trueCourse>16 && vor.trueCourse<20,"ZUUU D02L offset final with vertical continuity");
    {
        Frame sample;
        sample.airport="ZUUU"; sample.runway="02L";
        sample.gps=sample.fmsApproach=sample.p.npaValid=true;
        sample.s.trk_true=p.trueCourse;
        const double h=birdie::rad(p.trueCourse);
        auto position=[&](double along,double left,double high) {
            const double north=-along*std::cos(h)+left*std::sin(h);
            const double east=-along*std::sin(h)-left*std::cos(h);
            auto pos=birdie::offset_latlon(p.mapLat,p.mapLon,east,north);
            sample.s.lat=pos.x; sample.s.lon=pos.y;
            sample.s.ind_alt_ft=1667+along*std::tan(birdie::rad(3.))/.3048+high;
            sample.p.ldev=.4; sample.p.vdev=-.3;
            NdResult{"ZUUU02L",0,true,p}.apply(sample);
        };
        position(1000,0,0);
        test(std::abs(sample.p.ldev)<.03 && std::abs(sample.p.vdev)<.03,"TF on profile");
        const double baseline=sample.p.vdev;
        sample.s.alt_ft+=500; sample.s.radio_alt_ft+=100;
        p.applyDeviation(sample);
        test(sample.p.vdev==baseline,"VDEV independent of geometric and radio height");
        sample.s.ind_alt_ft+=100;
        p.applyDeviation(sample);
        test(std::abs(sample.p.vdev-baseline-1)<1e-8,"captain indicated altitude +100 ft shifts VDEV one dot");
        for(double sign:{-1.,1.}) {
            position(1000,sign*370.4,sign*200);
            test(sample.p.ldev==2*sign && sample.p.vdev==2*sign,"TF 0.2 NM / 200 ft signed full scale");
        }
        position(1000,450,-250);
        test(sample.p.ldev>2 && sample.p.vdev<-2,"TF retain off-scale values");
        auto fallback=[&]{return sample.p.ldev==.4 && sample.p.vdev==-.3;};
        position(-100,0,0); test(fallback(),"past MAP preserves GPS dots");
        position(p.legM+500,0,0); test(!fallback() && p.legs.size()==2,"preceding TF extends profile");
        sample.s.trk_true+=180; position(1000,0,0); test(fallback(),"outbound track rejected");
        sample.s.trk_true=p.trueCourse; sample.p.altOK=false;
        position(1000,0,0);
        test(std::abs(sample.p.ldev)<1e-7 && sample.p.vdev==-.3,"invalid altitude preserves vertical input");
        sample.p.altOK=true; sample.p.npaValid=false;
        position(1000,0,0); test(fallback(),"invalid NPA blocks geometric guidance");
        sample.p.npaValid=true; sample.gps=false;
        position(1000,0,0); test(fallback(),"no GPS blocks geometric guidance");
    }
    auto arc=lookup("BIAR","RNP01-Y");
    test(arc.legs.size()==3 && arc.legs[1].turn==-1,"BIAR R01-Y TF RF TF to FAF");
    if(arc.legs.size()==3 && arc.legs[1].turn==-1) {
        const auto& leg=arc.legs[1];
        double a=birdie::rad(leg.course)+leg.length/(2*leg.radius);
        Frame t;
        t.gps=t.fmsApproach=t.p.npaValid=true;
        auto pos=birdie::offset_latlon(leg.origin.x,leg.origin.y,
                 (leg.radius-185.2)*std::sin(a),(leg.radius-185.2)*std::cos(a));
        t.s.lat=pos.x; t.s.lon=pos.y; t.s.trk_true=birdie::deg(a)-90;
        t.s.ind_alt_ft=57+(arc.legs[0].length+leg.length/2)*std::tan(birdie::rad(3.12))/.3048;
        arc.applyDeviation(t);
        test(std::abs(t.p.ldev-1)<1e-6 && std::abs(t.p.vdev)<1e-6,"left RF inside points right, descent follows arc");
        test(std::abs(leg.length/1852.-2.5)<.1,"RF length matches published distance");
    }
    test(vor.legs.size()==2,"D02L continuous CF legs");
    if(vor.legs.size()==2) {
        const auto& leg=vor.legs[1];
        double h=birdie::rad(leg.course);
        auto pos=birdie::offset_latlon(leg.origin.x,leg.origin.y,-1000*std::sin(h),-1000*std::cos(h));
        Frame t;
        t.s.lat=pos.x; t.s.lon=pos.y; t.s.trk_true=t.s.hdg_true=leg.course; t.s.hdg_mag=20;
        auto e=leg.project(t.s);
        test(e && std::abs(e->remaining-vor.legM-1000)<.01,"CF cumulative distance");
        t.s.hdg_mag+=10;
        test(!leg.project(t.s),"CF inconsistent magnetic course rejected");
    }
    {
        Frame t;
        t.ls=t.gps=t.fmsApproach=t.toliss=true;
        t.airport="ZUUU"; t.runway="02L"; t.armed=L"F-G/S F-LOC";
        auto h=birdie::rad(p.trueCourse);
        auto pos=birdie::offset_latlon(p.mapLat,p.mapLon,-1000*std::sin(h),-1000*std::cos(h));
        t.s.lat=pos.x; t.s.lon=pos.y; t.s.trk_true=p.trueCourse;
        t.s.ind_alt_ft=p.mapFt+1000*std::tan(birdie::rad(3.))/.3048;
        NdResult result{"ZUUU02L",0,true,p};
        t.p.loc=t.p.gs=2;
        result.apply(t);
        test(std::abs(t.p.gs)<1e-6 && std::abs(t.p.loc)<1e-6,"FLS on beam ignores tuned ILS");
        t.s.ind_alt_ft+=100; t.s.alt_ft-=1000;
        result.apply(t);
        test(t.p.gs>0,"FLS follows captain baro above beam");
        t.p.captainGs=-.4; t.p.captainLoc=.7;
        result.apply(t);
        test(t.p.gs==-.4 && t.p.loc==.7,"FLS captain signals take precedence");
        t.p.captainGs=t.p.captainLoc=absent;
        t.p.locUnavailable=t.p.gsUnavailable=true;
        result.apply(t);
        test(!std::isfinite(t.p.gs) && !std::isfinite(t.p.loc),"FLS cannot override explicit loss");
        t.p.locUnavailable=t.p.gsUnavailable=false; t.p.altOK=false;
        result.apply(t);
        test(!std::isfinite(t.p.gs) && std::isfinite(t.p.loc),"baro loss suppresses vertical only");
    }
    Frame fls;
    fls.ls=fls.fmsApproach=true; fls.fma[0]=L"F-G/S    F-LOC";
    fls.airport="ZUUU"; fls.runway="02L"; fls.s.lat=p.anchorLat; fls.s.lon=p.anchorLon;
    NdResult{"ZUUU02L",0,true,vor}.apply(fls);
    test(fls.flsAnchor && fls.flsAnchor->endpoint &&
         std::abs(std::hypot(fls.flsAnchor->position.x,fls.flsAnchor->position.y)-2200)<40,
         "D02L EP about 2.2 km before runway");
    NdResult{"ZUUU02L",0,true,p}.apply(fls);
    test(fls.flsAnchor && !fls.flsAnchor->endpoint && fls.flsAnchor->position.y==0,"switch to threshold anchor");
    NdResolver resolver{root};
    auto update=[&](double t,const char* title) {
        return resolver.update({"ZGDY08"},t,title);
    };
    test(update(1,"RNP08-Y").profile.id.empty(),"one sample insufficient");
    auto old=update(2,"RNP08-Y");
    Frame f;
    f.airport="ZGDY"; f.runway="08"; f.gps=f.fmsApproach=true; f.time=2;
    f.geometry=ApproachGeometry{}; f.geometry->runway.length=2500;
    auto fresh=f;
    old.apply(f);
    test(f.p.npa && f.procedure=="R08-Y" && finalFpa(f)==-2.8 && f.npaTouchdownM==a.touchdown,"exact procedure applied to HUD");
    f=fresh; f.ls=true; f.p.slope=3.5;
    old.apply(f);
    test(f.procedure.empty(),"LS alone does not convert RNP into FLS");
    f.fma[0]=L"F-G/S    F-LOC";
    old.apply(f);
    test(f.procedure=="R08-Y" && landingMode(f)==LandingMode::Floc && finalFpa(f)==-2.8,
         "FLS uses exact RNP suffix and CIFP angle despite tuned ILS");
    auto alternate=old;
    alternate.profile=b;
    alternate.apply(f);
    test(f.procedure=="R08-Z" && finalFpa(f)==-3.2,"same runway different FLS procedure");
    f.procedure="L08";
    test(landingMode(f)==LandingMode::LocFls,"LOC keeps single lateral diamond with FLS");
    f.procedure="I08";
    test(landingMode(f)==LandingMode::Radio && finalFpa(f)==-3.5,"ILS overrides stale FLS mode");
    f=fresh; f.gps=false; old.apply(f);
    test(!std::isfinite(f.npaTouchdownM) && !f.gps,"OCR does not assert GPS PRIMARY");
    f=fresh; f.time=5.1; old.apply(f);
    test(f.procedure.empty() && !std::isfinite(f.npaTouchdownM),"stale result expires");
    f=fresh; f.runway="26"; old.apply(f);
    test(f.procedure.empty() && !std::isfinite(f.npaTouchdownM),"new destination ignores stale result");
    test(update(3,"RNP08-?").profile.id.empty(),"invalid title clears exact profile");
    test(update(4,"RNP08-Z").profile.id.empty() && update(5,"RNP08-Z").profile.id=="R08-Z","captain's title repeated");
    test(update(6,"RNP08-Y").profile.id.empty(),"immediate invalidation on change");
    test(update(7,"RNP26-Z").profile.id.empty() && update(8,"RNP26-Z").profile.id.empty(),"other runway rejected");
    test(update(9,"").observed && update(10,"").profile.id.empty(),"loss clears exact profile");
    NdResolver conflict{root};
    for(int i=1;i<=2;i++) conflict.update({"ZUCK02L","ZUUU02L"},i,"RNP02L");
    test(conflict.result.destination.empty() && conflict.result.profile.id.empty(),"ambiguous airports rejected");
    Frame empty{};
    empty.time=2;
    old.supplyDestination(empty);
    test(empty.airport+empty.runway=="ZGDY08","missing destination supplied");
    empty.airport="ZUUU"; empty.runway="02L";
    old.supplyDestination(empty);
    test(empty.airport+empty.runway=="ZUUU02L","MCDU wins over OCR");
    empty={}; empty.time=6;
    old.supplyDestination(empty);
    test(empty.airport.empty(),"expired OCR cannot supply a runway");
    empty.time=2; empty.ls=true;
    old.supplyDestination(empty);
    test(empty.airport.empty(),"ILS rejects non-precision fallback");
    auto ilsOff=old;
    ilsOff.profile.id="I08";
    f=fresh; f.ls=false; ilsOff.apply(f);
    test(f.ndIls && f.procedure.empty() && !std::isfinite(f.procedureFpa),"LS off retains identity only");
    f=fresh; f.time=6; ilsOff.apply(f);
    test(!f.ndIls,"expired ILS cannot trigger LS");
    if(argc>2) {
        std::ifstream data(argv[2],std::ios::binary);
        int n=0;
        NdStrip capt;
        NdResult result;
        while(data.read(reinterpret_cast<char*>(capt.rgba.data()),capt.rgba.size()) &&
              data.ignore(capt.rgba.size()).gcount()==capt.rgba.size()) {
            auto title=readNd(capt);
            result=resolver.update({"ZUUU02L"},++n,title);
            std::cout<<"ND "<<n<<" CAPT="<<title<<" CIFP="<<result.profile.id<<'\n';
            test(parseNd(title).has_value(),"live captain's title recognized");
        }
        f=fresh; f.time=n; f.airport="ZUUU"; f.runway="02L"; f.ls=true;
        result.apply(f);
        test(n>=2 && f.procedure=="I02LX" && finalFpa(f)==-3 && !std::isfinite(f.npaTouchdownM),"live pixels to ZUUU I02LX");
        f.p.slope=3.1;
        test(finalFpa(f)==-3.1,"valid ILS slope still takes precedence");
    }
    std::cout<<"checks="<<count<<" failed="<<failed<<'\n';
    return failed?1:0;
}
