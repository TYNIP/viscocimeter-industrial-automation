#pragma once
#include "../config/ViscRotation.h"
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace visc {
constexpr uint32_t heartbeatMs=250, leaseMs=1500, publishMs=500, staleMs=2000, ackMs=2000, stopMs=6000;
constexpr unsigned maxLine=126;
constexpr unsigned protocolVersion=2;
enum State { Off, Air, Liquid, Measure, Motors };
enum Calibration { Sample=1, K=2, M=4, Dac=8, LiquidHeld=16, Rotation=32 };
struct Command {
    int state=Off, mask=0, spindle=3, ud=0, inc=0;
    bool stop() const { return state==Off && mask==0 && spindle==3 && !ud && !inc; }
};
struct Evidence {
    int state=Off, mask=0, known=0, spindle=3, flags=0;
    int k=0, m=0; // Local calibration evidence in mV.
    double rpm[3]{}, viscosity=0;
    unsigned valid=0;
    uint32_t acquiredMs=0; // Local clock when the filtered ADC acquisition completed.
    uint32_t acquisition=0; // Advances only for a new filtered viscosity conversion.
};
inline bool active(const Command& c) { return c.state>=Air && c.state<=Measure && c.spindle>=0 && c.spindle<3 && c.mask==(1<<c.spindle); }
inline bool canApply(const Command& c,const Evidence& e) {
    if (c.stop()) return true;
    if (e.known!=7) return false;
    const bool held = (e.flags==K || e.flags==(K|LiquidHeld)) &&
                      (e.state==Motors || (e.state==Liquid && !e.mask));
    const bool same = e.spindle==c.spindle;
    if (c.state==Motors) return held ? same : (e.state==Off || e.state==Motors);
    if (c.spindle<0 || c.spindle>2) return false;
    if (c.state==Liquid && c.mask==0)
        return same && e.mask==(1<<c.spindle) && ((e.state==Air && e.flags==(Sample|Rotation)) ||
               (e.state==Liquid && e.flags==(Sample|K|Rotation)));
    if (!active(c)) return false;
    if (c.state==Air) return e.state==Off || (e.state==Motors && !held);
    return held && same && (c.state==Liquid ? e.flags==K : e.flags==(K|LiquidHeld));
}
inline const char* classification(bool valid,double value,double threshold) {
    return !valid || (!std::isfinite(value) || value<0) ? "INVALID" : value<threshold ? "LOW" : "HIGH";
}
// Split a complete bounded transport line in place. Empty and trailing fields are invalid.
struct Fields {
    char line[maxLine+1]{};
    const char* name=nullptr;
    const char* item[10]{};
    unsigned count=0;
    bool parse(const char* input,bool csv=false) {
        count=0; name=nullptr;
        const auto len=strnlen(input,sizeof(line));
        if (!len || len>=sizeof(line)) return false;
        memcpy(line,input,len+1);
        char* p=line;
        if (!csv) {
            p=strchr(line,'=');
            if (!p || p==line) return false;
            *p++=0; name=line;
        }
        for (;;) {
            if (!*p || count==10) return false;
            item[count++]=p;
            char* next=strchr(p,',');
            if (!next) return true;
            if (next==p) return false;
            *next=0; p=next+1;
        }
    }
    bool is(const char* s,unsigned n) const { return name && !strcmp(name,s) && n==count; }
    bool number(unsigned i,uint32_t& out) const {
        if (i>=count) return false;
        const char* end=item[i]+strlen(item[i]);
        auto r=std::from_chars(item[i],end,out);
        return r.ec==std::errc{} && r.ptr==end;
    }
    int small(unsigned i,unsigned max) const {
        uint32_t v; return number(i,v) && v<=max ? int(v) : -1;
    }
    bool decimal(unsigned i,double& value) const {
        if (i>=count) return false;
        const char* s=item[i]; if (*s=='-') ++s;
        if (*s<'0'||*s>'9') return false;
        while (*s>='0' && *s<='9') ++s;
        if (*s=='.') { ++s; if (*s<'0'||*s>'9') return false; while (*s>='0' && *s<='9') ++s; }
        if (*s) return false;
        value=strtod(item[i],nullptr);
        return std::isfinite(value);
    }
};
// Optional ADC diagnostics are ASCII tokens and signed ESP-IDF error numbers.
inline bool adcStage(const char* stage) {
    if (!stage || *stage<'A' || *stage>'Z') return false;
    const auto n=strnlen(stage,13);
    if (n>12) return false;
    for (size_t i=1;i<n;++i)
        if ((stage[i]<'A' || stage[i]>'Z') && (stage[i]<'0' || stage[i]>'9') && stage[i]!='_') return false;
    return true;
}
inline bool adcError(const Fields& f,int& error) {
    if (!f.is("ERR",5) || strcmp(f.item[2],"ACQUISITION") || !adcStage(f.item[3])) return false;
    const char* end=f.item[4]+strlen(f.item[4]);
    const auto r=std::from_chars(f.item[4],end,error);
    return r.ec==std::errc{} && r.ptr==end && error!=0;
}
inline bool payload(const Fields& f,unsigned i,Command& cmd) {
    if (f.count!=i+7) return false;
    const int a=f.small(i+1,1), b=f.small(i+2,1), c=f.small(i+3,1);
    cmd={f.small(i,4),0,f.small(i+4,3),f.small(i+5,1),f.small(i+6,1)};
    if (a<0 || b<0 || c<0 || cmd.state<0 || cmd.spindle<0 || cmd.ud<0 || cmd.inc<0) return false;
    cmd.mask=a+2*b+4*c;
    return cmd.state==Off ? cmd.stop() : cmd.state==Motors || cmd.spindle<3;
}
inline bool command(const Fields& f,Command& cmd) {
    return f.is("CMD",9) && payload(f,2,cmd);
}
inline bool evidence(const Fields& f,unsigned at,Evidence& e) {
    e.state=f.small(at,4); e.mask=f.small(at+1,7); e.known=f.small(at+2,7);
    e.spindle=f.small(at+3,3); e.flags=f.small(at+4,63);
    return e.state>=0 && e.mask>=0 && e.known>=0 && !(e.mask & ~e.known) &&
           e.spindle>=0 && e.flags>=0;
}
}
