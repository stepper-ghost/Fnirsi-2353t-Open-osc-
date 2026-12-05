#include "../coprocessor/companion.hpp"
#include <cassert>
#include <cstdio>
using namespace fnirsi::link;

void testCompanionFrames() {
    namespace osc = openosc::companion;
    uint8_t bytes[Packet]{};
    Message message{uint8_t(Op::Companion), 0, 0x1234, 0, 0};
    const osc::Frame hello{0x34, osc::Command::Hello, 4, {'O', 'S', 'C', '1'}};
    assert(idle(bytes, sizeof bytes));
    assert(!idle(bytes, sizeof bytes - 1));
    assert(encode_companion(bytes, message, hello));
    assert(!idle(bytes, sizeof bytes));
    Message outer{};
    osc::Frame inner{};
    assert(decode(bytes, sizeof bytes, outer) && outer.seq == message.seq && outer.op == message.op);
    assert(decode_companion(bytes + Header, outer.length, inner));
    assert(inner.sequence == hello.sequence && inner.command == hello.command && inner.size == hello.size);
    assert(!std::memcmp(inner.data, hello.data, hello.size));
    assert(!decode_companion(bytes + Header, outer.length - 1, inner));
    assert(!decode_companion(bytes + Header, outer.length + 1, inner));
    bytes[Header + 1] = 0;
    assert(!decode_companion(bytes + Header, outer.length, inner));
}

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
    testCompanionFrames();
    std::puts("SPI protocol tests passed");
}
