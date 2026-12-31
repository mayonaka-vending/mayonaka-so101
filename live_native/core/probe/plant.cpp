#include "plant.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <set>

namespace so {
namespace {
void require(bool ok,const char* msg) {
    if(!ok) throw std::runtime_error(msg);
}
int index(const mjModel* m,int type,const char* name) {
    int i=mj_name2id(m,type,name);
    require(i>=0,"missing probe model element");
    return i;
}
double median(std::vector<double> x) {
    std::sort(x.begin(),x.end());
    return .5*(x[(x.size()-1)/2]+x[x.size()/2]);
}
double sign(double v) { return (v>0)-(v<0); }
void put16(uint8_t* data,int value) {
    data[0]=static_cast<uint8_t>(value);
    data[1]=static_cast<uint8_t>(value>>8);
}
} // namespace

ProbeProfile ProbeProfile::parse(std::string name) {
    static const std::map<std::string,ProbeProfile> profiles{
        {"stock",{}},{"integral",{true,false,false,0}},{"assist",{false,true,false,0}},
        {"motor",{true,true,false,0}},{"support",{false,false,false,4000}},
        {"combined",{true,true,false,4000}},{"firm",{true,true,false,8000}},
        {"soft",{true,true,false,2000}},{"loaded",{true,true,true,4000}},
        {"loadedmotor",{true,true,true,0}},{"loadedstock",{false,false,true,0}},
        {"loadedsoft",{true,true,true,2000}},{"loadedfirm",{true,true,true,8000}}};
    return profiles.at(name);
}

void ProbePlant::seat(World& w,const Json& poses) {
    auto* m=w.model.get();
    require(poses.is_array() && (poses.size()==8 || poses.size()==16),"missing non-contact reference poses");
    std::unique_ptr<mjData,decltype(&mj_deleteData)> t(mj_makeData(m),mj_deleteData);
    require(bool(t),"cannot allocate pose workspace");
    std::array<std::vector<double>,2> torque;
    for(const auto& row:poses) {
        const Vec counts=row.get<Vec>();
        for(int i=0;i<6;++i) {
            require(std::isfinite(counts[i]),"invalid reference position");
            t->qpos[w.ids[i]]=(counts[i]-w.zero[i])*w.batch.quantum-w.batch.cal[i];
            t->qpos[qb[i]]=0.;
        }
        mj_forward(m,t.get());
        for(int i=1;i<=2;++i) {
            double tau=-t->qfrc_bias[w.velocity[i]+1];
            if(i==1) tau+=w.assist_torque(t->qpos[w.ids[1]]);
            torque[i-1].push_back(tau);
        }
    }
    V2 offset{},lo{},hi{},med{};
    std::array<int,2> positive{};
    for(int i=0;i<2;++i) {
        const auto& v=torque[i];
        med[i]=median(v);
        lo[i]=*std::min_element(v.begin(),v.end());
        hi[i]=*std::max_element(v.begin(),v.end());
        positive[i]=std::count_if(v.begin(),v.end(),[](double x){return x>0;});
        const int play=m->actuator_trnid[2*(i+1)]+1;
        // theta = encoder - (effective zero + reference play) + dynamic play.
        const double ref=sign(med[i])*m->jnt_range[2*play+1];
        w.batch.cal[i+1]+=ref;
        offset[i]=degrees(ref);
    }
    reference={{"n",poses.size()},{"positive",positive},{"offset_deg",offset},
               {"moment_range_Nm",Json::array({lo,hi})},{"median_Nm",med}};
}

void ProbePlant::setup(World& w,const Json& c) {
    auto* m=w.model.get(); auto* d=w.data.get();
    qb=c.at("qb").get<decltype(qb)>();
    for(int i=0;i<6;++i) {
        const int j=m->actuator_trnid[2*i];
        require(j>=0 && j+1<m->njnt && m->jnt_type[j]==mjJNT_HINGE && m->jnt_type[j+1]==mjJNT_HINGE
            && m->jnt_dofadr[j+1]==w.velocity[i]+1 && m->jnt_bodyid[j]==m->jnt_bodyid[j+1]
            && m->jnt_qposadr[j]==w.ids[i] && m->jnt_qposadr[j+1]==qb[i],"invalid backlash pair");
        for(int a=0;a<3;++a) require(m->jnt_axis[j*3+a]==m->jnt_axis[j*3+3+a]
            && m->jnt_pos[j*3+a]==m->jnt_pos[j*3+3+a],"hinges are not coaxial");
        if(profile.zero_i) w.batch.ig[i]=w.batch.integral[i]=0.;
    }
    for(const auto& row:c.at("bands")) {
        const double x=row.at(0), y=row.at(1);
        require(std::isfinite(x) && std::isfinite(y) && (w.bands.empty() || x>w.bands.back()[0]),
                "malformed shoulder support table");
        w.bands.push_back({x,y});
    }
    require(!w.bands.empty(),"empty support table");
    mat=index(m,mjOBJ_GEOM,"mat");
    desk=index(m,mjOBJ_GEOM,"desk");
    plate=mj_name2id(m,mjOBJ_GEOM,"plate");
    hand.resize(m->ngeom);
    for(auto s:{"pad","jaw","collar_pad","collar_jaw","shell_pad","shell_jaw"}) {
        int g=mj_name2id(m,mjOBJ_GEOM,s);
        if(g>=0) hand[g]=true;
    }
    require(hand[index(m,mjOBJ_GEOM,"pad")] && hand[index(m,mjOBJ_GEOM,"jaw")],"missing finger pair");
    const int solver=c.at("solver");
    require(solver==20000 || solver==3000,"unknown solver setting");
    m->geom_solref[mjNREF*mat]=-double(solver);
    m->geom_solref[mjNREF*mat+1]=-std::nearbyint(2*std::sqrt(double(solver)));
    int j=mj_name2id(m,mjOBJ_JOINT,"compression");
    require((j>=0)==(profile.stiffness!=0),"wrong support topology");
    if(j>=0) {
        const int body=index(m,mjOBJ_BODY,"probe_support");
        const double thickness=2*m->geom_size[3*mat+2];
        const double mass=m->body_mass[body];
        require(m->jnt_type[j]==mjJNT_SLIDE && m->jnt_axis[3*j+2]==1. && m->jnt_limited[j]
             && m->jnt_bodyid[j]==body && m->geom_bodyid[mat]==body && m->body_gravcomp[body]==1.
             && std::abs(mass-.03)<1e-12 && std::abs(thickness-.0032)<1e-12,"invalid patch");
        slide=m->jnt_qposadr[j];
        const int v=m->jnt_dofadr[j];
        require(m->dof_armature[v]==0 && m->dof_frictionloss[v]==0,"unexpected slide resistance");
        m->jnt_stiffness[j]=profile.stiffness;
        m->dof_damping[v]=2*std::sqrt(mass*profile.stiffness);
        m->jnt_range[2*j]=-.75*thickness;
        m->jnt_range[2*j+1]=0.;
    }
    if(profile.loaded) seat(w,c.at("holds"));
    // The J6 encoder correction was absent from the earlier reference holds.
    w.batch.cal[5]+=radians(c.at("initial_jaw_deg"));
    for(int i=0;i<6;++i) {
        d->qpos[w.ids[i]]=w.batch.req[i]-w.batch.cal[i];
        d->qpos[qb[i]]=0.;
    }
    std::fill_n(d->qvel,m->nv,0.);
    mj_forward(m,d);
    if(c.at("layout")!="history") {
        trace.exceptions(std::ios::badbit|std::ios::failbit);
        trace.open(w.output/"motion.csv");
        trace<<std::setprecision(17)<<"t,part";
        for(int j=1;j<=6;++j) trace<<",ref"<<j<<",sent"<<j<<",pos"<<j<<",load"<<j;
        trace<<",mat_N,desk_N,plate_N,depth_mm,compression_mm\n";
    }
}

void ProbePlant::settled(const World& w) {
    auto* d=w.data.get(); auto* m=w.model.get();
    start.assign(d->qpos,d->qpos+m->nq);
    require(std::abs(d->geom_xpos[3*mat+2]+m->geom_size[3*mat+2]-.0008)<1e-9 &&
            std::abs(d->geom_xpos[3*desk+2]+.0024)<1e-9 &&
            (slide<0 || std::abs(start[slide])<1e-8),"support is loaded or datum moved before probing");
}

double ProbePlant::shoulder_angle(const World& w) const {
    auto* d=w.data.get();
    return d->qpos[w.ids[1]]+(profile.assist?d->qpos[qb[1]]:0.);
}

void ProbePlant::observe(const World& w) {
    auto* d=w.data.get(); auto* m=w.model.get();
    ++observations;
    travel=slide<0?0.:-1000.*d->qpos[slide];
    peak=std::max(peak,travel); rebound=std::max(rebound,-travel);
    peak_band=std::max(peak_band,std::abs(d->qfrc_applied[w.velocity[1]]));
    for(int j=0;j<6;++j) {
        peak_play[j]=std::max(peak_play[j],std::abs(degrees(d->qpos[qb[j]])));
        const double cap=m->actuator_forcerange[j*2+1];
        min_caps[j]=std::min(min_caps[j],cap);
        cap_excess=std::max(cap_excess,std::abs(d->actuator_force[j])-cap);
    }
    normal=desk_n=plate_n=depth=0.;
    for(int i=0;i<d->ncon;++i) {
        const auto& c=d->contact[i];
        if(c.efc_address<0) continue;
        const int a=c.geom[0], b=c.geom[1];
        require(a>=0 && a<m->ngeom && b>=0 && b<m->ngeom,"non-geometry contact");
        if(!hand[a] && !hand[b]) continue;
        const int other=hand[a]?b:a;
        double* force=other==mat?&normal:other==desk?&desk_n:other==plate?&plate_n:nullptr;
        if(!force) continue;
        double f[6]{};
        mj_contactForce(m,d,i,f);
        require(std::isfinite(f[0]),"invalid contact force");
        *force+=std::max(0.,f[0]);
        depth=std::max(depth,-1000.*c.dist);
    }
    mat_peak=std::max(mat_peak,normal); desk_peak=std::max(desk_peak,desk_n);
    plate_peak=std::max(plate_peak,plate_n); depth_peak=std::max(depth_peak,depth);
    require(cap_excess<1e-8 && travel+depth<3.2,"cap or support thickness exceeded");
}

void ProbePlant::log_tick(const World& w,const Arm& arm) {
    if(!trace.is_open()) return;
    trace<<py_round(w.poll_time,3)<<','<<arm.part;
    for(int i=0;i<6;++i)
        trace<<','<<py_round(arm.ref[i])<<','<<arm.sent[i]<<','<<arm.at[i]<<','<<arm.samples[i].load;
    trace<<','<<normal<<','<<desk_n<<','<<plate_n<<','<<depth<<','<<travel<<'\n';
}

uint64_t ProbePlant::replay(World& w,const Json& window,int lead_ms,const fs::path& out) {
    require(!trace.is_open() && (lead_ms==0 || lead_ms==5 || lead_ms==10),"bad replay mode");
    const auto& cmd=window.at("commands");
    require(cmd.is_array() && cmd.size()>1,"command sequence missing");
    auto goal=[&](const Json& row) {
        Vec g;
        require(row.size()==7,"invalid goal row");
        for(int i=0;i<6;++i) {
            const auto x=row.at(i+1).get<double>();
            require(row.at(i+1).is_number_integer() && x>=so101_profile[i].low && x<=so101_profile[i].high,
                    "recorded goal outside limits");
            g[i]=x;
        }
        return g;
    };
    const Vec first=window.at("initial").get<Vec>();
    const auto& row0=cmd.at(0);
    double previous=row0.at(0);
    const double lead=lead_ms/1000.;
    auto* m=w.model.get(); auto* d=w.data.get();
    mj_resetData(m,d);
    std::copy(start.begin(),start.end(),d->qpos);
    w.goal=w.setpoint=w.filtered=goal(row0);
    w.initialized=true;
    w.steps=0; w.time=w.remainder=0;
    if(slide>=0) d->qpos[slide]=0.;
    for(int i=0;i<6;++i) {
        const double initial=(first[i]-w.zero[i])*w.batch.quantum;
        require(std::isfinite(initial) && first[i]>=0 && first[i]<=4095,"invalid initial position");
        d->qpos[w.ids[i]]=initial-w.batch.cal[i];
        d->qpos[qb[i]]=0.;
        w.batch.integral[i]=w.batch.force[i]=0.;
        w.batch.req[i]=(w.goal[i]-w.zero[i])*w.batch.quantum;
        put16(&w.mem[i][46],i<5?SO101_FASTCAP:SO101_SPEED);
        put16(&w.mem[i][48],so101_profile[i].limit);
    }
    mj_forward(m,d);
    std::ofstream file;
    file.exceptions(std::ios::badbit|std::ios::failbit);
    file.open(out);
    file<<std::setprecision(17)<<"t,elapsed,mat_N,spring_mm";
    for(const char* prefix:{"sent","pos","reg"}) for(int j=1;j<=6;++j) file<<','<<prefix<<j;
    file<<'\n';
    struct Reset { World& w; ~Reset(){ w.enabled.fill(false); } } reset{w};
    w.enabled.fill(true);
    for(size_t n=1;n<cmd.size();++n) {
        const auto& row=cmd[n];
        const double t=row.at(0);
        const double dt=t-previous;
        require(std::isfinite(dt) && dt>lead && dt<1.,"invalid replay timestamp");
        // Preserve both calls and the fractional carry in World::sleep, even at zero lead.
        w.sleep(dt-lead);
        w.goal=goal(row);
        w.sleep(lead);
        previous=t;
        file<<t<<','<<w.steps*w.batch.dt<<','<<normal<<','<<travel;
        for(double x:w.goal) file<<','<<x;
        for(int i=0;i<6;++i) {
            const double angle=d->qpos[w.ids[i]]+w.batch.cal[i];
            file<<','<<std::nearbyint(angle/w.batch.quantum+w.zero[i]);
        }
        // Diagnostic convention only. The packet bus still uses its existing polarity.
        for(double x:w.batch.force) {
            const double scaled=x*1000./w.batch.stall;
            require(std::isfinite(scaled) && std::abs(scaled)<std::numeric_limits<int>::max(),
                    "invalid simulated load register");
            file<<','<<-static_cast<int>(scaled);
        }
        file<<'\n';
    }
    require(std::abs(w.steps*w.batch.dt-(previous-row0.at(0).get<double>()))<=.005001,"replay clock drift");
    file.close();
    return w.steps;
}

Json ProbePlant::report(const World& w) {
    if(trace.is_open()) trace.close();
    const auto* m=w.model.get();
    Vec cal{},ig{};
    for(int i=0;i<6;++i) { cal[i]=degrees(w.batch.cal[i]); ig[i]=w.batch.ig[i]; }
    return {{"reference",reference},{"cal_deg",cal},{"I",ig},{"k_N_m",profile.stiffness},
        {"assist",profile.assist},{"peak_compression_mm",peak},{"rebound_mm",rebound},{"final_mm",travel},
        {"mat_N",mat_peak},{"desk_N",desk_peak},{"plate_N",plate_peak},{"depth_mm",depth_peak},
        {"band_peak_Nm",peak_band},{"min_caps",min_caps},{"cap_excess_Nm",cap_excess},
        {"peak_play_deg",peak_play},{"observations",observations},
        {"damping_Ns_m",slide<0?0.:m->dof_damping[m->jnt_dofadr[index(m,mjOBJ_JOINT,"compression")]]}};
}
} // namespace so
