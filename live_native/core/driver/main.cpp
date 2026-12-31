#include "sim/world.hpp"
#include "control/metrics.hpp"
#ifdef WITH_STILL
#include "control/high.hpp"
#endif
#ifdef WITH_WASHER
#include "washer/sensor.hpp"
#endif
#include <iostream>

namespace so {
static Json swings(const std::vector<SwingReport>& reports) {
    auto out=Json::array();
    for(const auto& r:reports) {
        Json row={{"asked",r.asked},{"real",r.real},{"over",r.over},{"trails",r.trails},
                  {"mA",r.mA},{"volts",r.volts},{"effort",r.effort},{"off",r.off}};
        row["seconds"]=r.seconds?Json(*r.seconds):Json(nullptr);
        row["tick_ms"]=r.tick_ms?Json(*r.tick_ms):Json(nullptr);
        if(!r.stopped.empty()) row["stopped"]=r.stopped;
        out.push_back(std::move(row));
    }
    return out;
}

static Json run(const fs::path& scene, const fs::path& out,bool reset_only) {
    std::ifstream stream(scene/"scene.json");
    Json cfg=Json::parse(stream);
    World sim(scene,out,cfg);
    if(reset_only) return sim.finish();
    const auto task=cfg.at("kind").get<std::string>();
    if(task!="wave") sim.record();
    Result result;
    Json metrics=Json::object();
    if(task=="wave") {
        Servos pre(sim);
        for(int id=1;id<=6;id++) pre.state(id);
        pre.ready();
        sim.record();
        result=wave(sim,link_only());
        auto h=result.holds;
        for(auto& pair:h) for(auto& x:pair) x=py_round(x,2);
        metrics["holds"]=h;
    } else if(task=="pick") {
        PickReport p;
        result=pick(sim,cfg.at("shown").get<Vec>(),p);
        if(p.target) metrics["target"]=*p.target;
        if(p.above_mm) metrics["above_mm"]=*p.above_mm;
        if(p.at_block_mm) metrics["at_block_mm"]=*p.at_block_mm;
        if(p.checked) metrics["still_holding"]=result.still_holding;
        if(p.gripped) metrics["grip"]=result.grip<0?Json(nullptr):Json(result.grip);
#ifdef WITH_STILL
    } else if(task=="speed") {
        SpeedReport s;
        result=speed(sim,s);
        metrics["joints"]=Json::object();
        for(size_t j=0;j<s.joints.size();++j)
            if(s.started[j]) metrics["joints"][so101_profile[j].name]=swings(s.joints[j]);
        metrics["together"]=swings(s.together);
    } else if(task=="still") {
        StillReport s;
        result=still(sim,s);
        metrics["planned_miss_mm"]=s.planned_miss_mm;
        if(s.started) metrics["rounds"]=Json::array();
        for(const auto& r:s.rounds)
            metrics["rounds"].push_back({{"seconds",r.seconds},{"by_motors_mm",r.by_motors_mm}});
#endif
#ifdef WITH_WASHER
    } else if(task=="washer" || task=="small") {
        Sensor sensor(sim,cfg);
        Things things;
        for(auto& [name,x]:cfg.at("things").items()) things.emplace_back(name,x.get<Vec>());
        Link link(4);
        link.b=cfg.at("link_base").get<Base>();
        link.R=cfg.at("link_rotation").get<M3>();
        link.t=cfg.at("link_translation").get<V3>();
        link.e=cfg.at("link_e").get<Vec>();
        link.update_limits();
        const auto res=run_washer(sim,things,link,sensor);
        result=res;
        std::string held;
        for(auto key:{"tries","grips","touch"}) metrics[key]=Json::object();
        for(auto& [key,record]:res.attempts) {
            if(record.held) held+=key;
            metrics["tries"][key]=record.tries;
            metrics["grips"][key]=record.grip?Json(*record.grip):Json(nullptr);
            metrics["touch"][key]=nullptr;
            for(auto& xy:record.touch_mm)
                metrics["touch"][key].push_back(xy?Json(*xy):Json(nullptr));
        }
        metrics["held"]=held;
        metrics["worker_delays"]=res.worker_delays;
        metrics["end"]["C"]=sensor.end();
#endif
    } else throw std::invalid_argument("unknown or unsupported offline task");
    Json out_data=sim.finish(result.off);
    out_data["why"]=result.why;
    out_data["confirmed_off"]=result.off;
    out_data["metrics"]=metrics;
    return out_data;
}
}
int main(int argc,char** argv) {
    try {
        if(argc<3 || argc>4 || (argc==4 && std::string(argv[3])!="--reset-only"))
            throw std::invalid_argument("Usage: so101_sim SCENE_DIR NEW_OUTPUT_DIR [--reset-only]");
        const so::fs::path scene(argv[1]),out(argv[2]);
        if(!so::fs::is_regular_file(scene/"model.mjb") || !so::fs::is_regular_file(scene/"scene.json"))
            throw std::invalid_argument("Expected an exported simulator fixture");
        if(!so::fs::create_directory(out)) throw std::invalid_argument("Need a new output directory");
        const auto report=so::run(scene,out,argc==4);
        std::ofstream file(out/"result.json");
        file.exceptions(std::ios::badbit|std::ios::failbit);
        file<<report.dump(2)<<'\n';
        file.close();
        std::cout<<report.value("why","initialized")<<" "<<report.at("stats")<<'\n';
        if(!report.at("off").get<bool>() || !report.value("confirmed_off",true)) return 2;
        return 0;
    } catch(const std::exception& e) {
        std::cerr<<"Offline simulation failed: "<<e.what()<<'\n';
        return 1;
    } catch(...) {
        std::cerr<<"Offline simulation interrupted\n";
        return 1;
    }
}
