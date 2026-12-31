#include "packet.hpp"
#include <cassert>
#include <cstdlib>
#include <new>

static bool record;
static int allocations;
void* operator new(std::size_t n) {
    if(record) ++allocations;
    auto* p=std::malloc(n ? n : 1);
    if(!p) throw std::bad_alloc();
    return p;
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p,std::size_t) noexcept { std::free(p); }
int main() {
    record=true;
    std::uint8_t bytes[37]={255,255,1};
    so::Packet p(bytes,bytes+37);
    so::Packet data{255,255,1,33,0};
    data.insert(data.end(),p.begin()+5,p.end()-1);
    data.push_back(7);
    assert(data.size()==37 && data.back()==7 && data[2]==1);
    while(p.size()<333) p.push_back(0);
    record=false;
    assert(allocations==0);
    try { p.push_back(0); assert(false); } catch(const std::length_error&) {}
    try { (void)data[37]; assert(false); } catch(const std::out_of_range&) {}
    try { (void)so::Packet{}.back(); assert(false); } catch(const std::out_of_range&) {}
    try { so::Packet too_big(334,0); assert(false); } catch(const std::length_error&) {}
}
