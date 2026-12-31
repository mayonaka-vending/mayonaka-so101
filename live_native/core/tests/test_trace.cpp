#include "feedback/trace.hpp"
#include <cassert>
#include <cstring>
#include <cstdlib>
#include <zlib.h>

struct Temp {
    char name[96]="test-log-XXXXXX";
    Temp() { if(!mkdtemp(name)) throw std::runtime_error("test directory"); }
    ~Temp() { std::error_code ec; std::filesystem::remove_all(name,ec); }
};
static so::Packet reply(uint8_t id) {
    so::Packet p(37,0);
    p[0]=p[1]=255; p[2]=id; p[3]=33; p.back()=255-33-id;
    return p;
}
int main() {
    using namespace so;
    Temp out;
    Trace recorder(8);
    recorder.observe(2,reply(2)); // preflight is outside capture
    recorder.start();
    recorder.observe(1,Packet(Packet::capacity,0xab));
    for(unsigned i=1;i<=6;i++) recorder.observe(i,reply(i));
    recorder.observe(1,Packet{});
    recorder.observe(1,reply(1)); // logging limit
    try {recorder.save(out.name,false);assert(false);} catch(const std::runtime_error&) {}
    auto status=recorder.save(out.name,true);
    assert(status.replies==8 && status.truncated && status.partial==1);
    assert(!status.matched && status.unmatched==1 && !status.unlinked);
    auto file=std::filesystem::path(out.name)/"servo_logs/run.csv.gz";
    auto archive=gzopen(file.c_str(),"rb");
    assert(archive);
    char row[1024];
    assert(gzgets(archive,row,sizeof row));
    assert(gzgets(archive,row,sizeof row));
    assert(std::strstr(row,",unmatched,0,1,1,0,size,"));
    const char* hex=std::strrchr(row,',')+1;
    assert(std::strlen(hex)==Packet::capacity*2+2);
    for(size_t i=0;i<Packet::capacity;i++) assert(hex[2*i]=='a' && hex[2*i+1]=='b');
    for(unsigned j=0;j<7;j++) assert(gzgets(archive,row,sizeof row));
    assert(std::strstr(row,",partial,") && std::strstr(row,",empty,"));
    assert(!gzgets(archive,row,sizeof row) && gzeof(archive));
    assert(gzclose(archive)==Z_OK);
}
