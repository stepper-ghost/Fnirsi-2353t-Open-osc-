#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace fnirsi::link {
constexpr size_t Header = 24, Payload = 1024, Packet = Header + Payload;
constexpr uint32_t Magic = 0x31505346; // FSP1, little endian
enum class Op : uint8_t { Info=1, Read=2, Write=3, Companion=4 };
enum class Status : uint8_t { Ok=0, Invalid=1, Bounds=2, Unsupported=3, NotReady=4 };
struct Message {
    uint8_t op=0, status=0;
    uint32_t seq=0, address=0;
    uint16_t length=0;
};
inline uint32_t get32(const uint8_t* p) {
    return uint32_t(p[0]) | uint32_t(p[1])<<8 | uint32_t(p[2])<<16 | uint32_t(p[3])<<24;
}
inline void put32(uint8_t* p,uint32_t v) { for(unsigned i=0;i<4;i++) p[i]=uint8_t(v>>(8*i)); }
inline uint32_t crc32_update(uint32_t state, const uint8_t *data, size_t bytes) {
    for (size_t i = 0; i < bytes; ++i) {
        state ^= data[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            state = (state >> 1) ^ (0xedb88320u & (0u - (state & 1u)));
    }
    return state;
}
inline uint32_t crc32(const uint8_t *data, size_t bytes) { return ~crc32_update(UINT32_MAX, data, bytes); }
// Fixed length transactions. CRC covers bytes 0..19 and all payload/padding.
inline uint32_t packet_crc(const uint8_t *packet) {
    return ~crc32_update(crc32_update(UINT32_MAX, packet, 20), packet + Header, Payload);
}
inline bool encode(uint8_t* p,const Message& m,const uint8_t* data=nullptr,size_t bytes=0) {
    if(m.length>Payload || bytes>m.length || (bytes && !data)) return false;
    std::memset(p,0,Packet); put32(p,Magic);
    p[4]=1; p[5]=m.op; p[6]=m.status;
    put32(p+8,m.seq); put32(p+12,m.address);
    p[16]=uint8_t(m.length); p[17]=uint8_t(m.length>>8);
    if(bytes) std::memcpy(p+Header,data,bytes);
    put32(p+20,packet_crc(p)); return true;
}
inline bool decode(const uint8_t* p,size_t n,Message& m) {
    if(n!=Packet || get32(p)!=Magic || p[4]!=1 || p[7] || p[18] || p[19] || get32(p+20)!=packet_crc(p)) return false;
    m.op=p[5]; m.status=p[6]; m.seq=get32(p+8); m.address=get32(p+12);
    m.length=uint16_t(p[16]) | uint16_t(p[17])<<8;
    return m.length<=Payload;
}
inline bool in_bounds(uint32_t address,uint32_t size,uint32_t capacity) {
    return address<=capacity && size<=capacity-address;
}
inline bool idle(const uint8_t *packet, size_t bytes) {
    if (bytes != Packet) return false;
    for (size_t i = 0; i < bytes; ++i)
        if (packet[i]) return false;
    return true;
}
// Caller owns zero-initialized memory; no direct access outside this interface.
inline bool handle_memory(const uint8_t* request, const Message &q, uint8_t* response,
                          uint8_t* store, uint32_t capacity) {
    Message r=q; r.op|=0x80; r.status=uint8_t(Status::Ok); r.length=0;
    const auto fail=[&](Status s){r.status=uint8_t(s); return encode(response,r);};
    if(q.op==uint8_t(Op::Info)) {
        if(q.length || q.address) return fail(Status::Invalid);
        uint8_t data[4]; put32(data,store?capacity:0); r.length=4;
        return encode(response,r,data,4);
    }
    if(q.op!=uint8_t(Op::Read) && q.op!=uint8_t(Op::Write)) return fail(Status::Unsupported);
    if(!store) return fail(Status::NotReady);
    if(!q.length || !in_bounds(q.address,q.length,capacity)) return fail(Status::Bounds);
    if(q.op==uint8_t(Op::Write)) {
        std::memcpy(store+q.address,request+Header,q.length);
        return encode(response,r);
    }
    r.length=q.length; return encode(response,r,store+q.address,q.length);
}
inline bool handle(const uint8_t* request,size_t n,uint8_t* response,uint8_t* store,uint32_t capacity) {
    Message q{};
    return decode(request, n, q) && !q.status && !(q.op & 0x80) &&
           handle_memory(request, q, response, store, capacity);
}
}
