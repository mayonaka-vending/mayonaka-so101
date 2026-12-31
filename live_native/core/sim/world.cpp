#include "world.hpp"
#include "probe/plant.hpp"
#include "contact/abi.h"
#include <numpy/random/bitgen.h>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>

extern "C" double random_standard_normal(bitgen_t*);

namespace so {
using std::clamp;
using std::abs;
using std::min;
using std::max;

namespace {
void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
int get16(const uint8_t* p) { return p[0] | (p[1]<<8); }
void set16(uint8_t* p, int n) {
    check(n>=0 && n<65536,"virtual register outside uint16 range");
    p[0]=static_cast<uint8_t>(n); p[1]=static_cast<uint8_t>(n>>8);
}
void checksum(Packet& p) {
    unsigned sum=0;
    for(size_t k=2;k+1<p.size();++k) sum+=p[k];
    p.back()=static_cast<uint8_t>(~sum);
}
double band(double x, const std::vector<V2>& v) {
    const auto hi=std::upper_bound(v.begin(),v.end(),x,[](double a,const V2& b){return a<b[0];});
    if(hi==v.begin()) return v.front()[1];
    if(hi==v.end()) return v.back()[1];
    const V2& lo=hi[-1];
    return lo[1]+(((*hi)[1]-lo[1])/((*hi)[0]-lo[0]))*(x-lo[0]);
}
std::string name(const mjModel* m,int type,int id) {
    const char* s=mj_id2name(m,type,id);
    return s?s:"";
}
}
Random::Random(const Json& seed) {
    auto s=seed.get<std::array<uint64_t,4>>();
    state=(Word(s[0])<<64)|s[1]; inc=(Word(s[2])<<64)|s[3];
}
uint64_t Random::next() {
    constexpr Word multiplier=(Word(2549297995355413924ULL)<<64)|4865540595714422341ULL;
    state=state*multiplier+inc;
    const uint64_t x=uint64_t(state>>64)^uint64_t(state);
    const unsigned rot=unsigned(state>>122);
    return (x>>rot)|(x<<((64-rot)&63));
}
double Random::uniform() { return double(next()>>11)*0x1.0p-53; }
double Random::normal(double scale) {
    auto u64=[](void* self) {return static_cast<Random*>(self)->next();};
    auto dbl=[](void* self) {return static_cast<Random*>(self)->uniform();};
    bitgen_t gen{this,u64,nullptr,dbl,u64};
    return scale*random_standard_normal(&gen);
}

World::World(const fs::path& path,const fs::path& out,const Json& c,ProbePlant* study)
    :probe(study),model(mj_loadModel((path/"model.mjb").c_str(),nullptr),mj_deleteModel),
     data(model?mj_makeData(model.get()):nullptr,mj_deleteData),rng(c.at("rng")) {
    check(model && data && mj_version()==mjVERSION_HEADER,"unexpected MuJoCo model or runtime");
    auto* m=model.get(); auto* d=data.get();
    check(m->nu==6 && m->nout==6 && m->opt.timestep==.001,"unexpected actuator model or timestep");
    const auto flag=c.at("state_spec").get<unsigned>();
    const auto state=c.at("state").get<std::vector<double>>();
    check(flag==mjSTATE_INTEGRATION && state.size()==size_t(mj_stateSize(m,flag)),"bad initial state");
    mj_setState(m,d,state.data(),flag);
    mj_forward(m,d);
    const auto qa=c.at("qa").get<std::array<int,6>>();
    for(int i=0;i<6;++i) {
        check(qa[i]>=0 && qa[i]<m->nq && m->actuator_trnid[i*2]>=0 && m->actuator_trnid[i*2]<m->njnt,"bad joint indices");
        ids[i]=qa[i]; velocity[i]=m->jnt_dofadr[m->actuator_trnid[i*2]];
    }
    ids[6]=c.at("tcp").get<int>(); ids[7]=5;
    check(ids[6]>=0 && ids[6]<m->nsite,"bad site");
    auto init=[&](const char* key,double* dst) {
        auto a=c.at(key).get<Vec>();
        std::copy(a.begin(),a.end(),dst);
    };
    init("req",batch.req); init("cal",batch.cal); init("ig",batch.ig);
    init("p",batch.p); init("step",batch.step); init("slope",batch.slope); init("integral",batch.integral);
    batch.quantum=c.at("quantum"); batch.dt=c.at("dt"); batch.stall=c.at("stall"); batch.zmin=1e6;
    check(batch.dt==.001 && batch.quantum>0 && batch.stall>0 && c.at("n")==0,"wrong plant limits");
    mem=c.at("mem").get<decltype(mem)>(); zero=c.at("zero").get<Vec>();
    goal=c.at("goal").get<Vec>(); lag=c.at("lag").get<Vec>();
    friction=c.at("base_friction").get<Vec>(); generalized.resize(m->nv);
    washer=c.contains("geometry"); fault=c.at("fault"); at_time=c.at("at");
    if(c.contains("timing")) {
        const auto& delays=c.at("timing");
        write_delay=delays.at("write_s"); state_delay=delays.at("state_s"); read_delay=delays.at("short_s");
    }
    check(write_delay>0 && read_delay>0 && state_delay>0,"invalid communication timing");
    if(washer) {
        bands=c.at("bands").get<std::vector<V2>>();
        check(!bands.empty() && std::is_sorted(bands.begin(),bands.end()),"invalid band lookup");
        for(int g=0;g<m->ngeom;g++) {
            std::string n=name(m,mjOBJ_GEOM,g);
            if(n.rfind("GC_",0)==0) n="GC";
            names.push_back(n);
            const auto body=name(m,mjOBJ_BODY,m->geom_bodyid[g]);
            bool target=(n.size()==2 && n[0]=='G') || n=="plate" || n=="L1" || n=="L2"
                        || n=="post" || n=="mat" || n=="desk" || n=="table";
            tags.push_back(target ? 1 : body=="base" || body=="world" ? -1 : 0);
        }
    }
    if(probe) {
        check(!washer && fault.empty(),"study requires an isolated offline probe scene");
        output=out;
        probe->setup(*this,c);
    }
    sleep(4.);
    if(probe) probe->settled(*this);
    time=0.;
    m->opt.disableflags=c.at("disableflags");
    running=true;
    std::ofstream reset(out/"reset.json");
    reset.exceptions(std::ios::failbit|std::ios::badbit);
    reset<<Json{{"qpos",std::vector<double>(d->qpos,d->qpos+m->nq)},
                {"qvel",std::vector<double>(d->qvel,d->qvel+m->nv)},
                {"force",std::vector<double>(batch.force,batch.force+6)},{"left",remainder}};
    events.exceptions(std::ios::failbit|std::ios::badbit);
    events.open(out/"events.bin",std::ios::binary);
    output=out;
}
double World::assist_torque(double angle) const { return -band(degrees(angle),bands); }
void World::enable_heating(const sim::MotorHeat& model) {
    check(!heat && !ticks && !reads && !writes,"set heat once before the first bus transaction");
    heat_trace.exceptions(std::ios::badbit|std::ios::failbit);
    heat_trace.open(output/"thermal.csv");
    heat_trace<<"t,integrated_s,part";
    for(int id=1;id<=6;++id) heat_trace<<",temp_c"<<id;
    for(int id=1;id<=6;++id) heat_trace<<",dose_s"<<id;
    heat_trace<<"\n"<<std::setprecision(14);
    heat_start_step=steps;
    heat=model;
}
void World::set_test_mass(double grams) {
    check(!washer && !probe && sort_limits && running && ids[6]>=0,
          "a bench load requires the isolated, unassisted sort fixture");
    check(std::isfinite(grams) && grams>=0. && grams<=50.,"invalid simulated bench mass");
    // The fixed-temperature control also needs its exchange timestamps
    // relative to the start of the experiment, after the fixture settles.
    if(!test_mass_g && !heat) heat_start_step=steps;
    test_mass_g=grams;
}
void World::advance() {
    mjModel* m=model.get(); mjData* d=data.get();
    if((washer || probe || sort_limits) && running) {
        for(int j=0;j<6;++j) {
            const int val=get16(&mem[j][48]);
            const double cap=(val?val:1000)/1000.*batch.stall;
            m->actuator_forcerange[2*j]=-cap; m->actuator_forcerange[2*j+1]=cap;
        }
    }
    if((washer || probe) && running) {
        const double angle=probe?probe->shoulder_angle(*this):d->qpos[ids[1]];
        d->qfrc_applied[velocity[1]]=assist_torque(angle);
        if(probe && probe->profile.assist)
            d->qfrc_applied[velocity[1]+1]=d->qfrc_applied[velocity[1]];
    }
    if(test_mass_g) {
        // Prescribed vertical weight at the tool site. No added inertia,
        // slip, gripper contact or hardware current is implied.
        const mjtNum force[3]={0.,0.,-.00981*(*test_mass_g)};
        mju_zero(d->qfrc_applied,m->nv);
        mj_applyFT(m,d,force,nullptr,d->site_xpos+3*ids[6],m->site_bodyid[ids[6]],d->qfrc_applied);
    }
    // Same load-dependent friction as real.friction_update before every 5 ms batch.
    constraint.resize(d->nefc);
    for(int k=0;k<d->nefc;++k)
        constraint[k]=(d->efc_type[k]==1 || d->efc_type[k]==2) ? 0. : d->efc_force[k];
    if(d->nefc) mj_mulJacTVec(m,d,generalized.data(),constraint.data());
    else std::fill(generalized.begin(),generalized.end(),0.);
    for(int j=0;j<6;j++) {
        const int a=velocity[j];
        double need=d->qfrc_bias[a]-generalized[a];
        if(test_mass_g || (probe && probe->profile.assist)) need-=d->qfrc_applied[a];
        m->dof_frictionloss[a]=friction[j]+.37*abs(need);
    }
    check(plant_advance(m,d,&batch,ids.data())==0,"servo integration failed");
    if(heat) {
        Vec effort{};
        for(int j=0;j<6;++j) effort[j]=batch.force[j]*1000./batch.stall;
        heat->advance(5*batch.dt,effort,enabled);
    }
    ++advances; steps+=5;
    mj_forward(m,d);
    for(const auto& warning:d->warning) check(warning.number==0,"MuJoCo warning");
    check(std::all_of(d->qpos,d->qpos+m->nq,[](double x){return std::isfinite(x);}) &&
          abs(d->time-steps*batch.dt)<=1e-7,"invalid virtual time or state");
    if(washer && running) observe_contacts();
    if(probe && running) probe->observe(*this);
    if(test_mass_g && site_observer) {
        const auto* r=d->site_xmat+9*ids[6];
        site_observer((steps-heat_start_step)*batch.dt,goal,tip_m(),{r[0],r[3],r[6]});
    }
}

void World::observe_contacts() {
    auto* m=model.get(); auto* d=data.get();
    labels.resize(d->ncon); forces.resize(d->ncon);
    const int n=collect(m,d,tags.data(),m->ngeom,labels.data(),forces.data(),d->ncon);
    check(n>=0,"contact readout failed");
    for(int i=0;i<n;i++) {
        const auto& tag=names[labels[i]];
        if(tag[0]=='G' && !phase.empty() && tag[1]==phase.back()) continue;
        auto& peak=hits[phase+">"+tag];
        peak=max(peak,py_round(forces[i],1));
    }
}

void World::sleep(double dt) {
    check(std::isfinite(dt) && dt>=0. && dt<=4.,"invalid sleep");
    time+=dt; remainder+=dt;
    while(remainder>=.005) {
        remainder-=.005;
        for(int j=0;j<6;++j) {
            const double a=data->qpos[ids[j]]+batch.cal[j];
            const int speed=get16(&mem[j][46]);
            const double cap=(speed?speed:120)*.005;
            if(initialized) filtered[j]+=(goal[j]-filtered[j])*min(.005/max(lag[j],.005),1.);
            else filtered[j]=goal[j];
            if(initialized && enabled[j]) setpoint[j]+=clamp(filtered[j]-setpoint[j],-cap,cap);
            else setpoint[j]=a/batch.quantum+zero[j];
            batch.req[j]=enabled[j]?(setpoint[j]-zero[j])*batch.quantum:a;
        }
        if(running && fault=="blocked" && time>at_time)
            batch.req[1]=data->qpos[ids[1]]+batch.cal[1];
        initialized=true;
        advance();
    }
    if(running && fault=="ctrl-c" && time>at_time && !interrupted) {
        interrupted=true;
        throw Interrupt{};
    }
}

Packet World::exchange(const Packet& p,int id,int size) {
    const bool write=p[4]==3;
    sleep(write?write_delay:size==37?state_delay:read_delay);
    auto& r=mem[id-1];
    const int addr=p[5];
    if(write) {
        std::copy(p.begin()+6,p.end()-1,r.begin()+addr);
        if(addr==40) enabled[id-1]=p[6]!=0;
        if(addr==42) goal[id-1]=get16(p.data()+6);
        Packet ack{255,255,static_cast<uint8_t>(id),2,0,0};
        checksum(ack);
        return ack;
    }
    if(rng.uniform()<.003) return {};
    const int j=id-1;
    const double angle=data->qpos[ids[j]]+batch.cal[j];
    const double count=std::nearbyint(angle/batch.quantum+zero[j]);
    const double effort=batch.force[j]*1000/batch.stall;
    check(count>=0. && count<=65535. && std::isfinite(effort),"invalid encoder or actuator state");
    const int c=static_cast<int>(count);
    const int load=static_cast<int>(clamp(effort,-1000.,1000.));
    set16(&r[56],c);
    set16(&r[60],min(abs(load),1000)|(load<0?1024:0));
    r[62]=fault=="low voltage" && time>at_time?100:119;
    r[63]=heat?heat->sensor(j):34;
    Packet ans{255,255,static_cast<uint8_t>(id),static_cast<uint8_t>(p[6]+2),0};
    ans.insert(ans.end(),r.begin()+addr,r.begin()+addr+p[6]);
    ans.push_back(0);
    if(addr==40 && p[6]==31) {
        if(id==1) ++read_index;
        if(id==4 && (fault=="spike" || fault=="pair") &&
           (read_index==231 || read_index==(fault=="spike"?1055:232))) ans[28]=150;
        if(id==2 && time>at_time) {
            if(fault=="no reply" && dropped<5) { ++dropped; return {}; }
            if(fault=="hot") ans[28]=55;
            if(fault=="overcurrent") set16(&ans[34],240);
            if(fault=="alarm") ans[30]=1;
            if(fault=="torque loss") ans[5]=0;
        }
    }
    checksum(ans);
    if(fault=="bad frame" && id==4 && read_index==231 && ans.size()==37 && dropped==0) {
        ++dropped; ans.back()^=1;
    }
    return ans;
}
Packet World::talk(const Packet& p,int id,int size) {
    check(id>=1 && id<=6 && (p.size()==8 || p.size()==9) && p[0]==255 && p[1]==255 &&
          p[2]==id && p[3]==p.size()-4 && (p[4]==2 || p[4]==3),"bad bus packet");
    unsigned sum=0;
    for(size_t k=2;k<p.size();++k) sum+=p[k];
    check((sum&255)==255,"outgoing checksum");
    if(p[4]==2) {
        check(p.size()==8 && int(p[5])+p[6]<=71 && size==p[6]+6,"invalid read");
        ++reads;
    } else {
        check(size==6 && ((p.size()==8 && p[5]==40) ||
              (p.size()==9 && (p[5]==42 || p[5]==46 || p[5]==48))),"invalid write");
        ++writes;
    }
    put('P');put(time);put(id);put(size);put(uint32_t(p.size()));
    events.write(reinterpret_cast<const char*>(p.data()),p.size());
    auto ans=exchange(p,id,size);
    if(size==37 && p[4]==2 && p[5]==40) diagnostics.observe(id,ans);
    put('R');put(time);put(uint32_t(ans.size()));
    if(!ans.empty()) events.write(reinterpret_cast<const char*>(ans.data()),ans.size());
    return ans;
}

void World::before(const Arm& a,bool watch) {
    phase=a.part;
    ++ticks; watches+=watch;
    put('T'); put(uint8_t(watch)); put(time);
    put(uint32_t(a.part.size())); events.write(a.part.data(),a.part.size());
    put(a.most); put(uint8_t(a.live)); unsigned mask=0;
    for(int j:a.moving) {check(j>=0 && j<6,"moving axis"); mask|=1U<<j;}
    put(mask);
    put_vec(a.ref.data()); put_vec(a.sent.data()); put_vec(a.trim.data()); put_vec(a.trail.data());
}
void World::after(const Arm& a,bool) {
    if(probe) probe->log_tick(*this,a);
    put('D'); put_vec(a.at.data()); put_vec(a.sent.data()); put_vec(a.trim.data()); put_vec(a.lag.data());
    put(a.strike_count);
    for(int i=0;i<a.strike_count;i++) put(a.strikes[i]);
    put_vec(data->qpos,model->nq); put_vec(data->qvel,model->nv);
}
void World::measured(const Arm& a,double total_ma,double min_volts,int max_temp) {
    if(probe) poll_time=time-a.t0;
    if(heat) {
        // Cumulative input squared at poll boundaries includes all 5 ms
        // integration steps, even during communication delays and retries.
        heat_trace<<time-a.t0<<","<<(steps-heat_start_step)*batch.dt<<","<<std::quoted(phase);
        for(double x:heat->temperature()) heat_trace<<","<<x;
        for(double x:heat->dose()) heat_trace<<","<<x;
        heat_trace<<"\n";
    }
    ++logged;
    diagnostics.measure(a,time-a.t0,total_ma,min_volts,max_temp);
    put('M'); put(total_ma); put(min_volts); put(max_temp);
    for(auto& v:a.samples) {
        put(v.motor_id);put(v.status);put(v.alarm);put(v.on);put(v.position);put(v.load);
        put(v.voltage_tenths);put(v.temperature_c);put(v.current_half_ma);
    }
}
Json World::finish(bool confirmed) {
    events.close();
    if(heat) heat_trace.close();
    auto status=diagnostics.save(output,confirmed && std::none_of(enabled.begin(),enabled.end(),[](bool b){return b;}));
    Json tallies=Json::object();
    for(auto& [key,f]:hits) if(f>.3) tallies[key]=f;
    Json result={{"off",std::none_of(enabled.begin(),enabled.end(),[](bool b){return b;})},
            {"stats",{{"reads",reads},{"writes",writes},{"ticks",ticks},{"checks",watches}}},
            {"trace",{{"attempts",status.replies},{"matched",status.matched},{"partial",status.partial},
                      {"unmatched",status.unmatched},{"unlinked",status.unlinked},{"truncated",status.truncated}}},
            {"positions",model->nq},{"velocities",model->nv},{"logged",logged},{"time",time},
            {"contact_peaks",tallies},{"steps",steps},{"advances",advances}};
    if(heat) result["thermal"]={
        {"input",heat->drive()==sim::MotorHeat::Drive::current?"estimated_current":"estimated_load"},
        {"input_multiplier",heat->multiplier()},{"start_c",heat->initial()},
        {"peak_c",heat->peak()},{"end_c",heat->temperature()},
        {"integrated_normalized_input_squared_s",heat->dose()}};
    return result;
}
V2 World::tip() const {
    const auto* p=data->site_xpos+3*ids[6];
    return {p[0]*1000,p[1]*1000};
}
std::pair<V3,M3> World::pose(const std::string& body) const {
    const int id=mj_name2id(model.get(),mjOBJ_BODY,body.c_str());
    check(id>=0,"missing object");
    auto* p=data->xpos+3*id; auto* r=data->xmat+9*id;
    return {{p[0],p[1],p[2]}, M3{{ {r[0],r[1],r[2]}, {r[3],r[4],r[5]}, {r[6],r[7],r[8]} }}};
}
std::pair<V2,M3> World::object() const {
    auto [p,r]=pose("TC");
    return {{p[0]*1000,p[1]*1000},r};
}
}
