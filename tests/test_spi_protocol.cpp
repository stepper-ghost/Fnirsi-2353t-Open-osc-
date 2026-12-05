#include "../coprocessor/protocol.hpp"
#include <cassert>
#include <cstdio>
using namespace fnirsi::link;
int main() {
    uint8_t q[Packet],r[Packet],memory[2048]{},data[Payload]{};
    for(size_t i=0;i<Payload;i++) data[i]=uint8_t(i);
    Message m{},out{}; m.op=uint8_t(Op::Info); m.seq=42;
    assert(encode(q,m)); assert(handle(q,Packet,r,memory,sizeof memory));
    assert(decode(r,Packet,out) && out.seq==42 && out.op==0x81 && get32(r+Header)==sizeof memory);
    m.op=uint8_t(Op::Write); m.address=1024; m.length=1024;
    assert(encode(q,m,data,sizeof data)); assert(handle(q,Packet,r,memory,sizeof memory));
    assert(decode(r,Packet,out) && out.status==0 && out.length==0);
    m.op=uint8_t(Op::Read); assert(encode(q,m)); assert(handle(q,Packet,r,memory,sizeof memory));
    assert(decode(r,Packet,out) && out.length==1024 && !std::memcmp(data,r+Header,1024));
    m.address=1025; assert(encode(q,m)); assert(handle(q,Packet,r,memory,sizeof memory));
    assert(decode(r,Packet,out) && out.status==uint8_t(Status::Bounds));
    m.address=0xffffffffu; assert(encode(q,m)); assert(handle(q,Packet,r,memory,sizeof memory));
    assert(decode(r,Packet,out) && out.status==uint8_t(Status::Bounds));
    q[100]^=1; assert(!handle(q,Packet,r,memory,sizeof memory));
    assert(!decode(q,Packet-1,out));
    assert(crc32(reinterpret_cast<const uint8_t*>("123456789"),9)==0xcbf43926u);
    std::puts("SPI protocol tests passed");
}
