#pragma once
#include <cstddef>
#include <cstdint>
namespace cloud {
struct Id {
    uint8_t bytes[16]{};
    bool valid() const { return (bytes[6] >> 4) == 4 && (bytes[8] & 0xc0) == 0x80; }
};
enum class Event { Invalid, Welcome, Challenge, Demand };
struct Input { Id device{}; uint32_t challenge{}; bool demand{}; uint8_t fps{}; };
Event parse(const char* data, size_t size, Input& out);
void uuidText(const Id& id,char (&out)[37]);
void jpegHeader(uint8_t* out,const Id& device,uint32_t seq,uint32_t challenge);
}
