#include "trace.hpp"
#include "plan/round.hpp"
#include <charconv>
#include <chrono>
#include <fstream>
#include <string>
#include <zlib.h>

namespace so {
namespace {
class Archive {
    gzFile file=nullptr;
public:
    Archive(const Archive&)=delete;
    Archive& operator=(const Archive&)=delete;
    explicit Archive(const std::filesystem::path& path):file(gzopen(path.c_str(),"wb1")) {
        if(!file) throw std::runtime_error("cannot open telemetry archive");
    }
    ~Archive() { if (file) gzclose(file); }
    void append(const std::string& text) {
        if(gzwrite(file,text.data(),static_cast<unsigned>(text.size()))!=static_cast<int>(text.size()))
            throw std::runtime_error("incomplete telemetry write");
    }
    void close() {
        const int status=gzclose(file);
        file=nullptr;
        if(status!=Z_OK) throw std::runtime_error("incomplete telemetry archive");
    }
};

std::string decimal(double x) {
    char data[128];
    const auto r=std::to_chars(data,data+sizeof data,x,std::chars_format::fixed);
    if(r.ec!=std::errc{}) throw std::runtime_error("invalid telemetry number");
    std::string s(data,r.ptr);
    if(s.find('.')==std::string::npos) s+=".0";
    return s;
}
constexpr const char* labels[]={"ok","length_field","empty","size","header","id","checksum","argument"};
}

Trace::Trace(size_t capacity) : limit(capacity) {
    if(capacity>UINT32_MAX/Packet::capacity) throw std::length_error("diagnostic capacity");
    // Reserve once. Only received bytes are written to the raw store.
    raw.reserve(capacity * Packet::capacity);
    records.reserve(capacity);
    rows.reserve(420000/6);
}
void Trace::observe(int id,const Packet& b) noexcept {
    if(!enabled || truncated) return;
    if(records.size()==limit || b.size()>Packet::capacity || id<1 || id>6) {
        truncated=true;
        return;
    }
    const auto t=std::chrono::steady_clock::now().time_since_epoch();
    Reply record{};
    record.ns=static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(t).count());
    record.id=static_cast<uint8_t>(id);
    record.count=static_cast<uint16_t>(b.size());
    record.offset=static_cast<uint32_t>(raw.size());
    raw.insert(raw.end(),b.begin(),b.end());
    records.push_back(record);
}
void Trace::measure(const Arm& arm,double time,double ma,double volts,int temp) noexcept {
    if(!enabled) return;
    Row r{};
    if(rows.size()==rows.capacity() || arm.part.size()>=r.phase.size()) {
        truncated=true;
        return;
    }
    std::copy(arm.part.begin(),arm.part.end(),r.phase.begin());
    r.ref=arm.ref; r.sent=arm.sent; r.samples=arm.samples;
    r.time=time; r.total_ma=ma; r.min_volts=volts; r.max_temp=temp;
    rows.push_back(r);
}
Trace::Status Trace::save(const std::filesystem::path& out,bool all_off) const {
    if(!all_off) throw std::runtime_error("export requires confirmed simulated power off");
    Status result{};
    if(!enabled) return result;
    result.replies=records.size();
    result.truncated=truncated;
    std::ofstream csv(out/"motion.csv");
    csv.exceptions(std::ios::badbit|std::ios::failbit);
    csv<<"t,part";
    for(int j=1;j<=6;j++) csv<<",ref"<<j<<",sent"<<j<<",pos"<<j<<",load"<<j;
    csv<<",mA,volts,temp\r\n";
    for(const auto& r:rows) {
        csv<<decimal(py_round(r.time,3))<<','<<r.phase.data();
        for(int j=0;j<6;j++)
            csv<<','<<decimal(py_round(r.ref[j],1))<<','<<static_cast<int>(r.sent[j])
               <<','<<r.samples[j].position<<','<<r.samples[j].load;
        csv<<','<<decimal(r.total_ma)<<','<<decimal(r.min_volts)<<','<<r.max_temp<<"\r\n";
    }
    csv.close();
    const auto dest=out/"servo_logs";
    std::filesystem::create_directory(dest);
    Archive archive(dest/"run.csv.gz.tmp");
    archive.append("poll,csv_line,t,part,row_check,rx_ns,motor_id,attempt,accepted,packet_check,status,alarm,on,pos,load,volts,temp,mA,raw_hex\r\n");
    size_t matched=0,poll=0;
    for(size_t begin=0;begin<records.size();) {
        std::array<so101_sample,6> current{};
        unsigned used=0,attempts=0;
        size_t end=begin;
        do {
            const auto& b=records[end];
            if(end>begin && b.id!=used+1) break;
            ++end; ++attempts;
            const auto code=so101_decode(b.id,b.count?raw.data()+b.offset:nullptr,b.count,&current[used]);
            if(code==SO101_OK || code==SO101_LENGTH_FIELD) { ++used; attempts=0; }
        } while(records[begin].id==1 && attempts<5 && used<6 && end<records.size());
        std::string prefix=std::to_string(++poll)+",";
        auto matches=[&](const Row& r) {
            for(int j=0;j<6;j++)
                if(current[j].position!=r.samples[j].position || current[j].load!=r.samples[j].load)
                    return false;
            so101_summary s{};
            return so101_summarize(current.data(),6,&s) && s.total_half_ma/2.==r.total_ma &&
                   s.min_voltage_tenths/10.==r.min_volts && s.max_temperature_c==r.max_temp;
        };
        if(used!=6) {
            prefix+=",,,partial,";
            ++result.partial;
        } else if(matched>=rows.size() || !matches(rows[matched])) {
            prefix+=",,,unmatched,";
            ++result.unmatched;
        } else {
            const auto& r=rows[matched];
            prefix+=std::to_string(matched+2)+","+decimal(py_round(r.time,3))+","+r.phase.data()+",matched,";
            ++matched;
        }
        attempts=0;
        for(size_t k=begin;k<end;k++) {
            const auto& b=records[k];
            so101_sample s{};
            const auto code=so101_decode(b.id,b.count?raw.data()+b.offset:nullptr,b.count,&s);
            const bool valid=code==SO101_OK || code==SO101_LENGTH_FIELD;
            std::string line=prefix+std::to_string(b.ns-records.front().ns)+","+std::to_string(b.id)+
                ","+std::to_string(++attempts)+","+(valid?"1":"0")+","+labels[code]+",";
            if(valid) {
                attempts=0;
                line+=std::to_string(s.status)+","+std::to_string(s.alarm)+","+std::to_string(s.on)+","+
                    std::to_string(s.position)+","+std::to_string(s.load)+","+decimal(s.voltage_tenths/10.)+
                    ","+std::to_string(s.temperature_c)+","+decimal(s.current_half_ma/2.)+",";
            } else line+=",,,,,,,,";
            constexpr char hex[]="0123456789abcdef";
            for(int n=0;n<b.count;n++) {
                line+=hex[raw[b.offset+n]>>4];
                line+=hex[raw[b.offset+n]&15];
            }
            archive.append(line+"\r\n");
        }
        begin=end;
    }
    result.matched=matched;
    result.unlinked=rows.size()-matched;
    archive.close();
    std::filesystem::rename(dest/"run.csv.gz.tmp",dest/"run.csv.gz");
    return result;
}
}
