#include "CloudProtocol.h"
#include "cJSON.h"
#include <cmath>
#include <cstring>

namespace cloud {
namespace {
int digit(char c){ return c>='0' && c<='9'?c-'0':c>='a' && c<='f'?c-'a'+10:-1; }
bool uuid(const cJSON* p,Id& id) {
    if(!cJSON_IsString(p)||strlen(p->valuestring)!=36)return false;
    const char* s=p->valuestring;
    for(unsigned i=0,j=0;i<36;) {
        if(i==8||i==13||i==18||i==23){if(s[i++]!='-')return false;continue;}
        int a=digit(s[i++]),b=digit(s[i++]);if(a<0||b<0)return false;id.bytes[j++]=uint8_t(16*a+b);
    }
    return id.valid();
}
bool number(const cJSON* p,double low,double high,double& value) {
    if(!cJSON_IsNumber(p))return false;
    value=p->valuedouble;return value>=low&&value<=high&&std::floor(value)==value;
}
}
void uuidText(const Id& id,char (&out)[37]) {
    const char* hex="0123456789abcdef";unsigned j=0;
    for(unsigned i=0;i<16;i++) {if(i==4||i==6||i==8||i==10)out[j++]='-';
        out[j++]=hex[id.bytes[i]>>4];out[j++]=hex[id.bytes[i]&15];}out[j]=0;
}
Event parse(const char* data,size_t size,Input& out) {
    if(!size||size>2048||memchr(data,0,size))return Event::Invalid;
    const char* end=nullptr;
    cJSON* root=cJSON_ParseWithLengthOpts(data,size,&end,false);
    if(!root)return Event::Invalid;
    auto decode=[&]() {
        if(!cJSON_IsObject(root) || end!=data+size)return Event::Invalid;
        const auto field=[&](const char* k){return cJSON_GetObjectItemCaseSensitive(root,k);};
        double n=0; int count=0;
        for(auto p=root->child;p;p=p->next){++count;if(!p->string||field(p->string)!=p)return Event::Invalid;}
        if(!number(field("v"),1,1,n)||!cJSON_IsString(field("type")))return Event::Invalid;
        const auto type=field("type")->valuestring;
        if(!strcmp(type,"challenge") && count==3 && number(field("challenge"),1,UINT32_MAX,n)){
            out.challenge=uint32_t(n);return Event::Challenge;}
        if(!strcmp(type,"demand") && count==4 && cJSON_IsBool(field("enabled"))&&number(field("fps"),1,15,n)){
            out.demand=cJSON_IsTrue(field("enabled"));out.fps=uint8_t(n);return Event::Demand;}
        if(!uuid(field("device"),out.device))return Event::Invalid;
        if(!strcmp(type,"welcome") && count==3)return Event::Welcome;
        return Event::Invalid;
    };
    out={};auto result=decode();cJSON_Delete(root);return result;
}
void jpegHeader(uint8_t* out,const Id& device,uint32_t seq,uint32_t challenge) {
    out[0]='V';out[1]='J';out[2]=1;out[3]=0;memcpy(out+4,device.bytes,16);
    for(int i=0;i<4;++i){out[20+i]=uint8_t(seq>>(24-i*8));out[24+i]=uint8_t(challenge>>(24-i*8));}
}
}
