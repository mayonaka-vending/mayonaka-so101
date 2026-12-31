#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <initializer_list>
#include <stdexcept>

namespace so {
// The largest supported read is 71 data bytes with 6 framing bytes.
// Leave room for one whole trailing 256-byte chunk in diagnostics.
class Packet {
public:
    static constexpr std::size_t capacity = 77+256;
private:
    std::array<std::uint8_t, capacity> bytes_{};
    std::size_t used_=0;
public:
    Packet()=default;
    Packet(std::size_t count, std::uint8_t value) {
        if (count>bytes_.size()) throw std::length_error("overlong packet");
        std::fill_n(bytes_.begin(),count,value);
        used_=count;
    }
    Packet(const std::uint8_t* first,const std::uint8_t* last) {
        if(first!=last) insert(end(),first,last);
    }
    Packet(std::initializer_list<std::uint8_t> bytes):Packet(bytes.begin(),bytes.end()) {}
    std::size_t size() const noexcept { return used_; }
    bool empty() const noexcept { return used_==0; }
    const std::uint8_t* data() const noexcept { return bytes_.data(); }
    const std::uint8_t* begin() const noexcept { return data(); }
    const std::uint8_t* end() const noexcept { return data()+used_; }
    std::uint8_t* begin() noexcept { return bytes_.data(); }
    std::uint8_t* end() noexcept { return begin()+used_; }
    std::uint8_t& operator[](std::size_t index) {
        if(index>=used_) throw std::out_of_range("packet byte");
        return bytes_[index];
    }
    std::uint8_t operator[](std::size_t index) const {
        if(index>=used_) throw std::out_of_range("packet byte");
        return bytes_[index];
    }
    std::uint8_t at(std::size_t index) const { return (*this)[index]; }
    std::uint8_t& at(std::size_t index) { return (*this)[index]; }
    std::uint8_t& back() { return (*this)[used_-1]; }
    std::uint8_t back() const { return (*this)[used_-1]; }
    void push_back(std::uint8_t value) {
        if(used_==bytes_.size()) throw std::length_error("overlong packet");
        bytes_[used_++]=value;
    }
    void insert(const std::uint8_t* where, const std::uint8_t* first,const std::uint8_t* last) {
        if(where!=end()) throw std::logic_error("packet supports appends only");
        if(first==last) return;
        const auto n=last-first;
        if(n<0 || static_cast<std::size_t>(n)>bytes_.size()-used_)
            throw std::length_error("invalid packet size");
        std::copy(first,last,end());
        used_+=static_cast<std::size_t>(n);
    }
};
}
