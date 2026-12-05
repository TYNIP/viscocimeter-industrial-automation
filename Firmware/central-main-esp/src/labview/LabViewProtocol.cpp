#include "LabViewProtocol.h"
#include <charconv>
#include <cmath>
#include <cstring>

namespace labview {
namespace {
struct Fields {
    const char* next;
    const char* end;
    template<class T> bool get(T& value, bool last = false) {
        const char* begin = next;
        if (begin < end && *begin == '+') ++begin;
        if (begin == end || (*begin == '-' && begin != next)) return false;
        const auto result = std::from_chars(begin, end, value);
        if (result.ec != std::errc{} || !std::isfinite(value)) return false;
        if (last) return result.ptr == end;
        if (result.ptr == end || *result.ptr != ',') return false;
        next = result.ptr + 1;
        return true;
    }
    bool flag(int& value) { return get(value) && (value == 0 || value == 1); }
};

// All numeric conversion uses the ASCII decimal point independently of host locale.
struct Writer {
    char* start;
    char* next;
    char* end;
    bool put(int value) {
        if (!comma()) return false;
        const auto r = std::to_chars(next, end, value);
        next = r.ptr;
        return r.ec == std::errc{};
    }
    bool put(double value) {
        if (!comma() || std::isinf(value)) return false;
        if (std::isnan(value)) {
            if (end-next < 3) return false;
            std::memcpy(next,"NaN",3);
            next += 3;
            return true;
        }
        const auto r = std::to_chars(next, end, value, std::chars_format::fixed, 6);
        next = r.ptr;
        return r.ec == std::errc{};
    }
    bool comma() {
        if (next == end) return false;
        if (next != start) *next++ = ',';
        return true;
    }
};
}

visc::PidParameters Input::regulation() const {
    const bool configured=target[0] || target[1] || target[2] || kp || ki || kd;
    return {{float(target[0]),float(target[1]),float(target[2])}, {float(kp),float(ki),float(kd)},
            configured ? motor[0] | (motor[1]<<1) | (motor[2]<<2) : 0};
}

const char* regulationRejection(const Input& in) {
    const double values[]={in.target[0],in.target[1],in.target[2],in.kp,in.ki,in.kd};
    bool hasSettings=false;
    for (double value : values) {
        if (!std::isfinite(value) || value<0 || value>std::numeric_limits<float>::max() ||
            (value>0 && static_cast<float>(value)==0)) return "PID_RANGE";
        if (value>0) hasSettings=true;
    }
    // PID belongs exclusively to MODE=0.
    if (in.mode==1 || !hasSettings || !(in.motor[0] || in.motor[1] || in.motor[2])) return nullptr;
    if (in.state!=0 || in.fan || in.pump || in.right || in.left || in.up || in.down)
        return "PID_CONFLICT";
    for (unsigned i=0; i<3; ++i) if (in.motor[i] && in.target[i]==0) return "PID_TARGET_REQUIRED";
    return in.regulation().valid() ? nullptr : "PID_RANGE";
}

bool parse(const char* data, std::size_t size, Input& result) {
    if (!data || !size || size > inputCapacity) return false;
    Fields f{data,data+size};
    Input v{};
    if (!f.flag(v.mode) || !f.get(v.spindle) || v.spindle<0 || v.spindle>2 ||
        !f.get(v.state) || v.state<0 || v.state>3) return false;
    for (int& motor : v.motor) if (!f.flag(motor)) return false;
    if (!f.flag(v.fan) || !f.flag(v.pump) || !f.flag(v.right) || !f.flag(v.left) ||
        !f.flag(v.up) || !f.flag(v.down) || !f.flag(v.manual) || !f.flag(v.automatic)) return false;
    for (int& cycle : v.cycle) if (!f.flag(cycle)) return false;
    for (double& target : v.target) if (!f.get(target)) return false;
    if (!f.get(v.kp) || !f.get(v.ki) || !f.get(v.kd,true)) return false;
    if ((v.right && v.left) || (v.up && v.down)) return false;
    result = v;
    return true;
}

std::size_t format(const Output& v, char* buffer, std::size_t size) {
    if (!buffer || size<2) return 0;
    Writer w{buffer,buffer,buffer+size-2}; // LF and a diagnostic NUL
    if (!w.put(v.viscosity) || !w.put(v.temperature)) return 0;
    for (double rpm : v.rpm) if (!w.put(rpm)) return 0;
    for (double error : v.error) if (!w.put(error)) return 0;
    for (int motor : v.motor) if (!w.put(motor)) return 0;
    if (!w.put(v.fan) || !w.put(v.pump) || !w.put(v.spindle)) return 0;
    for (int count : v.storage) if (!w.put(count)) return 0;
    for (int color : v.rgb) if (!w.put(color)) return 0;
    *w.next++ = '\n';
    *w.next = '\0';
    return static_cast<std::size_t>(w.next-buffer);
}

void Framer::clear() { used=0; dropping=false; }

Rx Framer::feed(char byte, Input& result) {
    if (byte == '\n') {
        if (used && bytes[used-1]=='\r') --used;
        const bool valid = !dropping && parse(bytes,used,result);
        clear();
        return valid ? Rx::Frame : Rx::Invalid;
    }
    if (!dropping) {
        if (used==sizeof(bytes) || (byte<' ' && byte!='\r') || byte>'~') dropping=true;
        else bytes[used++]=byte;
    }
    return Rx::None;
}
}
