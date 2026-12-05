#pragma once
#include "SimpleBluetooth.h"
#include "ViscProtocol.h"
#include "PidParameters.h"
#include "../Temperature/Temperature.h"

// UART-compatible application surface; only report() can complete an operation.
class InstrumentPort {
public:
    int available();
    int read(char*,uint32_t);
    void publishTemperature(const Temperature::Reading& reading);
    void write(const char*,uint32_t);
    const visc::PidParameters* pidCommand() const { return labviewOwner && pidId ? &pidSettings : nullptr; }
    void rejectIdlePid(const char* reason);
    void pidFeedback(int observed,uint32_t sampledMs,const float errors[3]);
    void terminalFailure(const char* motorError,const char* adcStage,int adcError);
    void report(const visc::Evidence&,bool hardwareOK,bool safeAdcFailure=false,const char* adcStage=nullptr,int adcError=0,const char* motorError=nullptr);
private:
    void input(const BluetoothMessage&,uint32_t);
    void off();
    void fault(const char* reason);
    bool send(const char*,...);
    void finish();
    SimpleBluetooth link;
    visc::Command desired{};
    visc::Evidence actual{};
    uint32_t session=0,epoch=0,id=0,highest=0,ping=0,lastPing=0,lastStatus=0,lastData=0,sample=0,publishedAcquisition=0,measureId=0,procedureId=0,windowId=0,closingMeasureId=0;
    bool started=false,ready=false,armed=false,deliver=true,pending=false,stopBatch=false,requireOff=false;
    bool labviewOwner=false; // Valid only within this armed SPP epoch.
    visc::PidParameters pidSettings{};
    uint32_t pidId=0, pidSampled=0, lastReg=0;
    int pidObserved=0;
    float pidErrors[3]{};
    uint32_t temperatureId=0, temperatureStamp=0;
    bool temperatureValid=false;
    char original[127]{},result[127]{};
};
