#include "InstrumentPort.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <cstdarg>
#include <cstdio>

using namespace visc;
namespace {
uint32_t ms(){return uint32_t(esp_timer_get_time()/1000);}
}
void InstrumentPort::off() {
    measureId=procedureId=windowId=closingMeasureId=0; desired={}; deliver=true; armed=false; pending=false;
    labviewOwner=false; pidId=0; pidObserved=0; pidSettings={};
}
void InstrumentPort::fault(const char* reason) {
    ESP_LOGE("Viscometer","Session invalidated reason=%s epoch=%u id=%u",reason,unsigned(epoch),unsigned(id));
    off(); epoch=0; ready=false; result[0]=0;
    link.disconnect();
}
bool InstrumentPort::send(const char* format,...) {
    char line[127]; va_list args; va_start(args,format);
    int n=vsnprintf(line,sizeof(line),format,args); va_end(args);
    if (n<=0 || unsigned(n)>=sizeof(line) || !link.send(line,session)) { fault("TX"); return false; }
    return true;
}
void InstrumentPort::input(const BluetoothMessage& msg,uint32_t now) {
    if (msg.session!=session || now-msg.receivedMs>=leaseMs) return;
    Fields f; uint32_t ep=0,number=0;
    if (!f.parse(msg.text)) return;
    if (f.is("HELLO",2)) {
        if (f.small(0,protocolVersion)!=int(protocolVersion) || !f.number(1,ep) || !ep || (epoch && ep!=epoch)) { fault("HELLO"); return; }
        if (!epoch) { epoch=ep; lastPing=msg.receivedMs; off(); ESP_LOGI("Viscometer","HELLO epoch=%u",unsigned(ep)); }
        else if (ready) send("READY=%u,%u",protocolVersion,unsigned(epoch));
        return;
    }
    if (!epoch || !f.number(0,ep)) return;
    if (ep!=epoch) { fault("epoch"); return; }
    if (!f.number(1,number) || !number) return;
    if (f.is("PING",2)) {
        if (number>ping) { ping=number; lastPing=msg.receivedMs; send("PONG=%u,%u,%u",unsigned(epoch),unsigned(ping),unsigned(ms())); }
        return;
    }
    if (f.is("WINDOW",3)) {
        const int state=f.small(2,Measure);
        if (number==procedureId && windowId!=number && !pending && state==actual.state &&
            (actual.flags&(Sample|Rotation))==(Sample|Rotation) && actual.mask) {
            windowId=number;
            ESP_LOGI("Viscometer","CENTRAL_TIMER_STARTED epoch=%u id=%u state=%d spindle=%d ms=%u",
                     unsigned(epoch),unsigned(number),state,actual.spindle+1,state==Measure?15000u:10000u);
        }
        return;
    }
    const bool labviewArm=f.is("LVARM",2);
    const bool arm=labviewArm || f.is("ARM",2);
    const bool pid=!strcmp(f.name,"PID");
    if (!arm && !pid && strcmp(f.name,"CMD")) return;
    if (number==id) {
        if (strcmp(original,msg.text)) { send("ERR=%u,%u,ID_CONFLICT",unsigned(epoch),unsigned(number)); fault("ID conflict"); return; }
        if (result[0]) send("%s",result); else send("ACK=%u,%u",unsigned(epoch),unsigned(id));
        return;
    }
    if (number<=highest) { send("ERR=%u,%u,STALE",unsigned(epoch),unsigned(number)); return; }
    highest=number;
    Command cmd;
    if (!arm && !pid && !command(f,cmd)) { send("ERR=%u,%u,INVALID",unsigned(epoch),unsigned(number)); return; }
    PidParameters params;
    const bool stop=!arm && !pid && cmd.stop();
    if (!stop && (pending || stopBatch)) {
        send("ERR=%u,%u,BUSY",unsigned(epoch),unsigned(number));
        return;
    }
    id=number; strcpy(original,msg.text); result[0]=0;
    const char* error=nullptr;
    if (!stop && (stopBatch || !ready)) error="NOT_READY";
    else if (cmd.ud || cmd.inc) error="UNSUPPORTED_POT";
    else if (arm && (requireOff || actual.state!=Off || actual.known!=7 || actual.mask)) error="NOT_OFF";
    else if (arm && armed && labviewArm!=labviewOwner) error="OWNER";
    else if (!arm && !stop && !armed) error="DISARMED";
    else if (pid) {
        if (!labviewOwner) error="OWNER";
        else if (f.count!=8 && f.count!=9) error="INVALID";
        else {
            for (unsigned i=0;i<6;++i) {
                const char* begin=f.item[2+i];
                const char* end=begin+strlen(begin);
                float& value=i<3 ? params.target[i] : params.gains[i-3];
                const auto converted=std::from_chars(begin,end,value,std::chars_format::general);
                if (converted.ec!=std::errc{} || converted.ptr!=end) {
                    error="INVALID"; break;
                }
            }
            if (f.count==9 && (params.enableMask=f.small(8,7))<0) error="INVALID";
            if (!error && !params.valid()) error="INVALID";
            const bool passive=!params.mask() && !actual.mask;
            if (!error && (actual.known!=7 || (!passive && !pidSettings.mask() &&
                (actual.mask || actual.flags || (actual.state!=Off && actual.state!=Motors))))) error="STATE";
            cmd=passive ? Command{actual.state,0,actual.spindle,0,0} : Command{Motors,params.mask(),3,0,0};
        }
    } else if (!arm && !stop && pidId && pidSettings.mask()) error="BUSY";
    else if (!arm && !canApply(cmd,actual)) error="STATE";
    if (error) {
        // An invalid replacement cannot leave an earlier drive setpoint running.
        if (pid && pidSettings.mask()) { off(); requireOff=true; }
        snprintf(result,sizeof(result),"ERR=%u,%u,%s",unsigned(epoch),unsigned(id),error); send("%s",result); return;
    }
    if (!send("ACK=%u,%u",unsigned(epoch),unsigned(id))) return;
    if (arm) { labviewOwner=labviewArm; armed=true; finish(); lastStatus=now-publishMs; return; }
    if (stop) {
        const auto previous=closingMeasureId ? closingMeasureId : measureId;
        off(); closingMeasureId=previous; stopBatch=true;
    }
    if (pid) {
        pidSettings=params; pidId=id; pidObserved=0; pidSampled=0; lastReg=now-100;
    } else {
        pidSettings={}; pidId=0; pidObserved=0;
    }
    desired=cmd; pending=deliver=true;
    if (!pid) procedureId=cmd.state>=Air && cmd.state<=Measure ? id : 0;
    lastStatus=now-publishMs;
    if (!pid && (active(cmd) || (cmd.state==Liquid && !cmd.mask) || stop))
        ESP_LOGI("Viscometer","%s epoch=%u id=%u state=%d spindle=%d requested_mask=%d",
                 active(cmd) ? (cmd.state==Air ? "CAL_AIR_ACCEPTED" : "PROCEDURE_ACCEPTED") :
                 (stop ? "OFF_REQUEST" : "MOTOR_STOP_REQUEST"),unsigned(epoch),unsigned(id),cmd.state,cmd.spindle+1,cmd.mask);
}
int InstrumentPort::available() {
    if (!started) {
        started=true;
        if (link.setupInstrument(SimpleBluetooth::CLIENT)) ESP_LOGI("Viscometer","Authenticated SPP client initialized");
        else ESP_LOGE("Viscometer","Authenticated SPP setup failed");
    }
    link.update();
    const auto now=ms(), local=link.session();
    if (local!=session) {
        ESP_LOGI("Viscometer","SPP %s session=%u",local ? "connected" : "disconnected",unsigned(local));
        temperatureId=0; temperatureValid=false;
        lastPing=now; publishedAcquisition=0; lastData=now-publishMs;
        off(); ready=requireOff=false; session=local; epoch=id=highest=ping=sample=0; original[0]=result[0]=0;
    }
    if (local && now-lastPing>=leaseMs) {
        ESP_LOGW("Viscometer","%s expired, disarming",epoch ? "Heartbeat" : "HELLO");
        fault("lease expired");
    }
    stopBatch=false;
    BluetoothMessage msg;
    for (unsigned i=0;i<12 && link.read(msg);++i) input(msg,ms());
    if (session && session!=link.session()) { off(); ready=false; epoch=0; }
    return deliver ? 1 : 0;
}
int InstrumentPort::read(char* buffer,uint32_t size) {
    if (!deliver || !buffer || !size) return 0;
    int n=snprintf(buffer,size,"%d,%d,%d,%d,%d,%d,%d",desired.state,desired.mask&1,
        (desired.mask>>1)&1,(desired.mask>>2)&1,desired.spindle,desired.ud,desired.inc);
    if (n<=0 || unsigned(n)>=size) { fault("command encoding"); return 0; }
    deliver=false; return n;
}
void InstrumentPort::terminalFailure(const char* motorError,const char* adcStage,int adcError) {
    if (!epoch || !closingMeasureId || !pending || !desired.stop()) return;
    const auto previous=closingMeasureId;
    closingMeasureId=0;
    ESP_LOGE("Viscometer","FINAL_INVALID epoch=%u measurement=%u off=%u reason=%s",
             unsigned(epoch),unsigned(previous),unsigned(id),adcStage ? adcStage : motorError);
    if (adcStage) send("ERR=%u,%u,ACQUISITION,%s,%d",unsigned(epoch),unsigned(previous),adcStage,adcError);
    else send("ERR=%u,%u,%s",unsigned(epoch),unsigned(previous),motorError);
}

void InstrumentPort::rejectIdlePid(const char* reason) {
    // The local controller rejected this transaction before writing any output.
    pending=false; pidSettings={}; pidId=pidObserved=pidSampled=0;
    desired={actual.state,actual.mask,actual.spindle,0,0};
    snprintf(result,sizeof(result),"ERR=%u,%u,%s",unsigned(epoch),unsigned(id),reason);
    ESP_LOGW("Viscometer","PID rejected epoch=%u id=%u reason=%s",unsigned(epoch),unsigned(id),reason);
    send("%s",result);
}

void InstrumentPort::pidFeedback(int observed,uint32_t sampledMs,const float errors[3]) {
    pidObserved=observed; pidSampled=sampledMs;
    for (unsigned i=0;i<3;++i) pidErrors[i]=errors[i];
}

void InstrumentPort::finish() {
    snprintf(result,sizeof(result),"DONE=%u,%u,%d,%d,%d,%d,%d",unsigned(epoch),unsigned(id),actual.state,
             actual.mask,actual.known,actual.spindle,actual.flags);
    ESP_LOGI("Viscometer","%s armed=%d",result,int(armed));
    if (!pidId && actual.state==Liquid && !actual.mask)
        ESP_LOGI("Viscometer","MOTOR_STOP_CONFIRMED spindle=%d mask=0 flags=%d",actual.spindle+1,actual.flags);
    else if (actual.state==Off && desired.stop() && !armed)
        ESP_LOGI("Viscometer","OFF_CONFIRMED mask=0 disarmed");
    else if (actual.state==Measure && (actual.flags&Dac))
        ESP_LOGI("Viscometer","DAC applied spindle=%d k=%d m=%d mV",actual.spindle+1,actual.k,actual.m);
    pending=false; send("%s",result);
}
void InstrumentPort::report(const Evidence& e,bool ok,bool safeAdcFailure,const char* adcOperation,int adcError,const char* motorError) {
    if (actual.state!=e.state || actual.mask!=e.mask || actual.flags!=e.flags) lastStatus=ms()-publishMs;
    actual=e;
    if (!ok) {
        if (epoch && (pending || procedureId)) {
            ESP_LOGE("Viscometer","EXECUTION_FAILED epoch=%u id=%u state=%d spindle=%d mask=%d adc=%s err=%d",
                     unsigned(epoch),unsigned(procedureId ? procedureId : id),desired.state,desired.spindle+1,
                     desired.mask,adcOperation ? adcOperation : "NONE",adcError);
        }
        if (epoch && (procedureId || pidId) && (safeAdcFailure || motorError) && e.state==Off && e.known==7 &&
            !e.mask && e.spindle==3 && !e.flags) {
            const auto failed=pidId ? pidId : procedureId;
            off(); requireOff=true;
            char failure[64];
            if (motorError) snprintf(failure,sizeof(failure),"ERR=%u,%u,%s",unsigned(epoch),unsigned(failed),motorError);
            else if (visc::adcStage(adcOperation) && adcError)
                snprintf(failure,sizeof(failure),"ERR=%u,%u,ACQUISITION,%s,%d",unsigned(epoch),unsigned(failed),adcOperation,adcError);
            else snprintf(failure,sizeof(failure),"ERR=%u,%u,ACQUISITION",unsigned(epoch),unsigned(failed));
            if (id==failed) strcpy(result,failure);
            ESP_LOGE("Viscometer","Procedure failed epoch=%u id=%u reason=%s; OFF checked, disarmed",unsigned(epoch),unsigned(failed),motorError ? motorError : "ACQUISITION");
            if (send("%s",failure)) lastStatus=ms()-publishMs;
        } else {
            if (epoch && (pending || procedureId || pidId)) send("ERR=%u,%u,HARDWARE",unsigned(epoch),unsigned(pending ? id : (pidId ? pidId : procedureId)));
            if (epoch || armed || desired.state!=Off) fault("hardware or uncertain OFF");
        }
        return;
    }
    if (!epoch || deliver || session!=link.session()) return;
    if (!ready) {
        if (e.state!=Off || e.known!=7 || e.mask || e.spindle!=3) return;
        if (!send("READY=%u,%u",protocolVersion,unsigned(epoch))) return;
        ESP_LOGI("Viscometer","READY epoch=%u disarmed",unsigned(epoch));
        ready=true; lastStatus=ms()-publishMs;
    }
    if (pending && (!pidId || pidObserved==desired.mask) && e.state==desired.state && e.mask==desired.mask && e.known==7 &&
        e.spindle==desired.spindle && (e.state==Off || e.state==Motors ||
        (e.state==Liquid && !e.mask && (e.flags==K || e.flags==(K|LiquidHeld))) ||
        (e.state==Air && e.flags==(Rotation|Sample)) || (e.state==Liquid && e.flags==(Rotation|Sample|K)) ||
        (e.state==Measure && e.flags==(Rotation|Sample|K|M|Dac) && (e.valid&8)))) {
        if (desired.stop()) { requireOff=false; closingMeasureId=0; }
        if (e.state==Measure) { publishedAcquisition=e.acquisition; measureId=id; }
        finish(); lastStatus=ms()-publishMs;
    }
    if (pidId && armed && !pending && pidObserved && pidObserved==desired.mask && ms()-lastReg>=100) {
        char values[3][20]={"-","-","-"};
        for (unsigned i=0;i<3;++i) if (pidObserved&(1<<i))
            snprintf(values[i],sizeof(values[i]),"%.9g",double(pidErrors[i]));
        char line[110];
        const int n=snprintf(line,sizeof(line),"REG=%u,%u,%d,%u,%s,%s,%s",
                             unsigned(epoch),unsigned(pidId),pidObserved,unsigned(pidSampled),
                             values[0],values[1],values[2]);
        if (n>0 && size_t(n)<sizeof(line) && link.send(line,session,false,true)) lastReg=ms();
    }
    if (ready && ms()-lastStatus>=publishMs) {
        lastStatus=ms(); send("STATUS=%u,%d,%d,%d,%d,%d,%d",unsigned(epoch),armed,e.state,e.mask,e.known,e.spindle,e.flags);
    }
}
void InstrumentPort::publishTemperature(const Temperature::Reading& r) {
    if (!ready || !epoch || pending || deliver || stopBatch || requireOff || temperatureId==UINT32_MAX) return;
    if (temperatureId && r.valid==temperatureValid && (!r.valid || r.acquiredMs==temperatureStamp)) return;
    char line[80], value[8]="-";
    if (r.valid) snprintf(value,sizeof(value),"%d",r.deciC);
    const int n=snprintf(line,sizeof(line),"TEMP=%u,%u,%u,%u,%s,%u",unsigned(epoch),
        unsigned(temperatureId+1),thermal::origin,unsigned(r.valid),value,unsigned(r.valid ? r.acquiredMs : ms()));
    if (n>0 && size_t(n)<sizeof(line) && link.send(line,session,false,true)) {
        ++temperatureId;
        temperatureStamp=r.acquiredMs;
        temperatureValid=r.valid;
    }
}

void InstrumentPort::write(const char* bytes,uint32_t size) {
    if (!ready || !epoch || !bytes || !size || size>maxLine || ms()-lastData<publishMs) return;
    char line[127]; memcpy(line,bytes,size);
    if (line[size-1]=='\n') --size;
    line[size]=0;
    char* fields[4]={line}; unsigned n=1;
    for (char* p=line;*p;++p) if (*p==',') { if (n==4) return; *p=0; fields[n++]=p+1; }
    if (n!=4) return;
    Fields values;
    values.count=4;
    for (unsigned i=0;i<4;++i) {
        values.item[i]=fields[i];
        double value;
        if ((actual.valid & (i ? 1u<<(i-1) : 8u)) && !values.decimal(i,value)) { fault("telemetry value"); return; }
    }
    if (sample==UINT32_MAX) { fault("sample ID exhausted"); return; }
    if ((actual.valid&8) && actual.acquisition==publishedAcquisition) return;
    publishedAcquisition=actual.acquisition;
    lastData=ms();
    char acquisition[32]{};
    if (actual.valid&8) {
        if (!measureId || actual.state!=Measure || lastData-actual.acquiredMs>=leaseMs) return;
        snprintf(acquisition,sizeof(acquisition),",%u,%u",unsigned(measureId),unsigned(actual.acquiredMs));
    }
    send("DATA=%u,%u,%d,%u,%s,%s,%s,%s%s",unsigned(epoch),unsigned(++sample),
         actual.state==Measure && (actual.valid&8)?actual.spindle+1:0,actual.valid,
         actual.valid&8?fields[0]:"-",actual.valid&1?fields[1]:"-",actual.valid&2?fields[2]:"-",actual.valid&4?fields[3]:"-",acquisition);
}
