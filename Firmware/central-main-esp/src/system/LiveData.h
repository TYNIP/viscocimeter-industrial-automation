#pragma once
#include <cstdint>
#include <limits>
#include <cmath>

#include "process/manual/Measurement.h"
#include "SimpleBluetooth.h"
#include "SimpleLCD_I2C.h"
#include "Nextion/NextionAPP.h"

class LiveData {
public:
    struct Data {
        uint32_t id = 0;
        double viscosity = std::numeric_limits<double>::quiet_NaN();
        double rpm[3] = {NAN, NAN, NAN};
        unsigned source = 0;
        bool valid = false;
    };

    void setup(SimpleBluetooth& bluetooth, SimpleLCD_I2C& lcd, Nextion& nextion, Measurement* measurement=nullptr);
    bool onMessage(const char* line);   // true: paquete DATA nuevo aceptado
    bool onMessage(const BluetoothMessage& message); // Conserva la fecha real de RX.
    void update(const ColorData& localColor = {});                      // llamar aprox. cada 10 ms
    void expectSource(unsigned spindle);
    bool getData(Data& out) const;      // false: sin dato valido/reciente
    bool hasValidData() const;
    bool linkConnected() const;
    float temperatureC() const;
    uint32_t rejectedCount() const { return rejected_; }

private:
    static constexpr uint32_t STALE_MS = 2000;
    static constexpr uint32_t LCD_PERIOD_MS = 500;

    SimpleBluetooth* bluetooth_ = nullptr;
    SimpleLCD_I2C* lcd_ = nullptr;
    Nextion* nextion_ = nullptr;
    Data data_{};
    uint32_t tempSession_=0, tempId_=0, tempStamp_=0, tempPeerStamp_=0;
    int tempDeciC_=0;
    bool tempValid_=false;
    bool acceptTemperature(const char* line,uint32_t received);


    bool initialized_ = false;
    bool haveSample_ = false;
    uint32_t session_ = 0;
    uint8_t measurementMotor_ = 0;
    Measurement* measurement_ = nullptr;
    unsigned plotted_ = 0, columns_ = 0;
    int graphPage_ = -1, graphLow_ = 0, graphHigh_ = 0;
    uint32_t graphEpoch_ = 0, graphOperation_ = 0, displaySeconds_ = 0;
    Measurement::Phase displayPhase_ = Measurement::Idle;
    bool graphReset_ = false;
    bool previousNextion_ = false;
    bool lastValid_ = false;
    bool lcdDirty_ = true;
    bool nextionDirty_ = true;
    struct Point { float value; uint32_t stamp; };
    Point points_[12]{};
    unsigned head_ = 0, count_ = 0;
    bool lcdHeadingSent_ = false;
    bool stalePublished_ = false;
    char lastLcd_[17] = {};

    uint32_t receivedAt_ = 0;
    uint32_t lcdAt_ = 0;
    uint32_t rejected_ = 0;
    uint32_t revision_ = 0;       // ID local, monotono entre reconexiones
    uint32_t publishedRevision_ = 0;

    static uint32_t millis();
    bool fresh() const;
    bool acceptMessage(const char* line, uint32_t receivedAt);
    void renderLCD();
    void renderNextion();
};
