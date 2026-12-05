#include "LiveData.h"
#include "../../../visc-main-esp/src/Communication/ViscProtocol.h"
#include "../../../visc-main-esp/src/config/TemperatureConfig.h"
#include "esp_timer.h"
#include <algorithm>
#include <cstdio>
#include <cstring>

uint32_t LiveData::millis()
{
    return static_cast<uint32_t>(esp_timer_get_time() / 1000);
}

void LiveData::setup(SimpleBluetooth& bt, SimpleLCD_I2C& lcd, Nextion& nx, Measurement* measurement)
{
    tempSession_=tempId_=0; tempValid_=false;
    measurement_ = measurement;
    bluetooth_ = &bt;
    lcd_ = &lcd;
    nextion_ = &nx;
    initialized_ = true;
    session_ = bt.session();
    previousNextion_ = nx.connected();
    haveSample_ = lastValid_ = false;
    lcdDirty_ = nextionDirty_ = true;
    head_ = count_ = 0;
    graphPage_=-1;
    lcdHeadingSent_ = false;
    stalePublished_ = false;
    lastLcd_[0] = '\0';
    lcdAt_ = millis() - LCD_PERIOD_MS;
    receivedAt_ = rejected_ = revision_ = publishedRevision_ = 0;
    data_ = {};
}

bool LiveData::linkConnected() const
{
    return initialized_ && bluetooth_ && bluetooth_->connected();
}

bool LiveData::fresh() const
{
    return linkConnected() && session_ == bluetooth_->session() && haveSample_ &&
           millis() - receivedAt_ < STALE_MS;
}

bool LiveData::hasValidData() const
{
    return fresh() && data_.valid;
}

bool LiveData::getData(Data& out) const
{
    if (!fresh()) return false;
    out = data_;
    return true;
}

bool LiveData::onMessage(const char* line)
{
    return acceptMessage(line, millis());
}

void LiveData::expectSource(unsigned spindle)
{
    if (spindle == measurementMotor_) return;
    measurementMotor_ = spindle;
    data_.valid = false; data_.viscosity = NAN; data_.source = 0;
    count_ = 0;
    nextionDirty_ = lcdDirty_ = true;
    if (!measurement_) graphReset_ = true;
}

bool LiveData::onMessage(const BluetoothMessage& msg)
{
    return bluetooth_ && msg.session && msg.session==bluetooth_->session() &&
           acceptMessage(msg.text,msg.receivedMs);
}

bool LiveData::acceptMessage(const char* line,uint32_t stamp)
{
    if (line && !strncmp(line,"TEMP=",5)) return acceptTemperature(line,stamp);
    if (!line || !linkConnected() || strncmp(line,"DATA=",5)) return false;
    visc::Fields f;
    Data next;
    uint32_t epoch=0;
    const uint32_t current=bluetooth_->session();
    bool ok=f.parse(line) && (f.is("DATA",8) || f.is("DATA",10)) && f.number(0,epoch) && epoch==current &&
        f.number(1,next.id) && next.id && (session_!=current || !haveSample_ || next.id>data_.id) &&
        millis()-stamp<STALE_MS;
    const int source=f.small(2,3), bits=f.small(3,15);
    ok=ok && source>=0 && bits>=0 && ((bits&8)!=0)==(source!=0);
    for (unsigned i=0;i<4 && ok;++i) {
        double& value=i ? next.rpm[i-1] : next.viscosity;
        ok=(bits & (i ? 1<<(i-1) : 8)) ? f.decimal(4+i,value) : !strcmp(f.item[4+i],"-");
    }
    uint32_t operation=0, acquired=0;
    if (f.count==10) ok=ok && source>0 && f.number(8,operation) && operation && f.number(9,acquired);
    if (!ok) { ++rejected_; return false; }
    next.source=source;
    next.valid=source && measurementMotor_==source && next.viscosity>=0 && next.viscosity<=INT32_MAX/10;
    if (measurement_ && next.valid) next.valid = measurement_->accept(epoch,operation,source,next.id,
        acquired,stamp,millis(),next.viscosity,visc::rotationInBand(source-1,next.rpm[source-1]));
    if (!next.valid) next.viscosity=NAN;
    if (!measurement_ && (session_!=current || data_.source!=next.source || (data_.valid && !next.valid))) {
        graphReset_=true; count_=0;
    }
    if (!measurement_ && next.valid && nextion_->connected() && nextion_->page()==Nextion::LIVE) {
        if (count_==12) { head_=(head_+1)%12; --count_; }
        points_[(head_+count_)%12]={float(next.viscosity),stamp}; ++count_;
    }
    session_=current; data_=next; haveSample_=true; receivedAt_=stamp;
    stalePublished_=false; lcdDirty_=nextionDirty_=true;
    if (++revision_==0) ++revision_;
    return true;
}

float LiveData::temperatureC() const {
    return tempValid_ && linkConnected() && bluetooth_->session()==tempSession_ &&
           millis()-tempStamp_<thermal::staleMs ? tempDeciC_/10.0f : NAN;
}

bool LiveData::acceptTemperature(const char* line,uint32_t received) {
    visc::Fields f;
    uint32_t epoch,id,peerStamp;
    const uint32_t now=millis();
    if (!linkConnected() || !f.parse(line) || !f.is("TEMP",6) || !f.number(0,epoch) ||
        !epoch || epoch!=bluetooth_->session() || !f.number(1,id) || !id ||
        (epoch==tempSession_ && id<=tempId_) || f.small(2,thermal::origin)!=int(thermal::origin) ||
        !f.number(5,peerStamp) || now-received>=thermal::staleMs) return false;
    const int valid=f.small(3,1);
    int value=0;
    if (!measurement_ || !measurement_->clock.known) return false;
    const auto& clock=measurement_->clock;
    if (now-clock.received>=visc::leaseMs) return false;
    uint32_t earliest=clock.sent+(peerStamp-clock.peer);
    if (int32_t(received-earliest)<-1 || int32_t(now-earliest)>=int32_t(thermal::staleMs) ||
        (epoch==tempSession_ && int32_t(peerStamp-tempPeerStamp_)<0)) return false;
    if (int32_t(received-earliest)<0) earliest=received;
    if (valid==1) {
        const char* end=f.item[4]+strlen(f.item[4]);
        const auto result=std::from_chars(f.item[4],end,value);
        if (result.ec!=std::errc{} || result.ptr!=end || value < -550 || value > 1250 ||
            (epoch==tempSession_ && peerStamp==tempPeerStamp_)) return false;
    } else if (valid!=0 || strcmp(f.item[4],"-")) return false;
    tempSession_=epoch; tempId_=id; tempStamp_=earliest; tempPeerStamp_=peerStamp;
    tempValid_=valid==1; tempDeciC_=value;
    nextionDirty_=true;
    return true;
}

void LiveData::renderLCD()
{
    if (!lcd_ || !lcd_->ready()) return;

    char line[32];
    if (hasValidData()) {
        std::snprintf(line, sizeof(line), "%.1f", data_.viscosity);
        if (std::strlen(line) > 16) std::strcpy(line, "OUT OF RANGE");
    } else {
        std::snprintf(line, sizeof(line), "%s",
                      linkConnected() ? "NO DATA" : "DISCONNECTED");
    }

    if (!lcdHeadingSent_) {
        lcd_->printLine(0, "VISCOSITY (cP)");
        if (lcd_->lastError() != ESP_OK) return;
        lcdHeadingSent_ = true;
    }

    if (std::strcmp(lastLcd_, line)) {
        lcd_->printLine(1, line);
        if (lcd_->lastError() != ESP_OK) return;
        std::strcpy(lastLcd_, line);
    }
    lcdDirty_ = false;
}

void LiveData::renderNextion()
{
    if (!nextion_ || !nextion_->connected()) return;

    const bool link = linkConnected();
    const bool valid = hasValidData();
    const bool recent = fresh();
    Nextion::Telemetry telemetry;
    telemetry.temperature = temperatureC();
    if (recent) {
        telemetry.viscosity = data_.viscosity;
        for (unsigned i=0;i<3;++i) telemetry.motorRpm[i]=data_.rpm[i];
        telemetry.spindle=valid ? data_.source : 0;
        telemetry.measured=visc::classification(valid,data_.viscosity,VISCOSITY_THRESHOLD_CP);
    }

    telemetry.source = link;
    telemetry.valid = valid;
    telemetry.remoteValid = link;
    telemetry.remote = !link ? "DISCONNECTED" : (valid ? "CONNECTED" : "NO DATA");
    telemetry.sample = recent && revision_ != publishedRevision_ ? revision_ : 0;

    char title[27]{};
    if (measurement_) {
        const auto& m=*measurement_;
        telemetry.archived = m.phase==Measurement::Complete && std::isfinite(m.mean);
        if (std::isfinite(m.mean)) {
            telemetry.viscosity=m.mean;
            telemetry.measured=visc::classification(true,m.mean,VISCOSITY_THRESHOLD_CP);
            telemetry.spindle=0;
            telemetry.valid=telemetry.archived;
            if (m.phase==Measurement::StopUnconfirmed) telemetry.remote="AVG - STOP UNCONFIRMED";
            else if (m.phase==Measurement::CheckingOff) telemetry.remote="AVG - CHECKING OFF";
            else {
                snprintf(title,sizeof(title),"FINAL AVG - SPINDLE %u",unsigned(m.spindle));
                telemetry.remote=title;
            }
        } else if (m.phase==Measurement::Collecting) {
            snprintf(title,sizeof(title),"MEASURING - %u s",unsigned(displaySeconds_));
            telemetry.remote=title;
            telemetry.spindle=0;
        } else if (m.phase==Measurement::Invalid) telemetry.remote="MEASUREMENT INVALID";
        else if (m.phase==Measurement::StopUnconfirmed) telemetry.remote="STOP UNCONFIRMED";
    }
    if (nextion_->setTelemetry(telemetry)) {
        if (telemetry.sample) publishedRevision_ = telemetry.sample;
        nextionDirty_ = false;
    }
}

void LiveData::update(const ColorData& localColor)
{
    if (!initialized_) return;
    nextion_->setProductColor(localColor);

    uint32_t current = bluetooth_->session();
    if (tempValid_ && !std::isfinite(temperatureC())) {
        tempValid_=false;
        nextionDirty_=true;
    }
    const bool nx = nextion_ && nextion_->connected();
    if (current != session_) {
        session_ = current;
        if (!measurement_ && measurementMotor_) graphReset_ = true;
        measurementMotor_ = 0;
        haveSample_ = false;
        data_ = {};
        count_ = 0;
        lcdDirty_ = nextionDirty_ = true;
    }

    const int page = nx ? nextion_->page() : -1;
    const bool live = page == Nextion::LIVE;
    const bool showTrace = live || (measurement_ && page == Nextion::VISC);
    if (!live) count_=0;
    if (showTrace && page != graphPage_) {
        graphReset_=nextionDirty_=true;
        columns_=plotted_=0;
        if (!measurement_ && !count_ && hasValidData()) { points_[head_]={float(data_.viscosity),receivedAt_}; count_=1; }
    }
    graphPage_=page;

    if (nx != previousNextion_) {
        previousNextion_ = nx;
        nextionDirty_ = true;
        if (nx) publishedRevision_ = 0;
    }

    const bool valid = hasValidData();
    if (valid != lastValid_) {
        lastValid_ = valid;
        lcdDirty_ = nextionDirty_ = true;
        if (!valid && !measurement_) { count_ = 0; graphReset_ = true; }
    }

    // Tambien retirar RPM/temperatura parciales cuando vence una muestra sin viscosidad.
    if (haveSample_ && !fresh() && !stalePublished_) {
        stalePublished_ = true;
        count_ = 0;
        nextionDirty_ = lcdDirty_ = true;
    }

    if (measurement_) {
        const auto& m=*measurement_;
        if (graphEpoch_!=m.epoch || graphOperation_!=m.operation || plotted_>m.count) {
            graphEpoch_=m.epoch; graphOperation_=m.operation;
            columns_=plotted_=0; graphHigh_=0; graphReset_=true;
        }
        // Keep a stable vertical scale until an actual sample falls outside it.
        if (m.count && (!graphHigh_ || m.trace[m.count-1] < graphLow_ || m.trace[m.count-1] > graphHigh_)) {
            int low=int(m.trace[0]), high=low;
            for (unsigned i=0;i<m.count;++i) {
                low=std::min(low,int(m.trace[i]));
                high=std::max(high,int(std::ceil(m.trace[i])));
            }
            int span=16;
            while (span/2 < high-low) span*=2;
            graphLow_=std::max(0,(low+high-span)/2);
            graphHigh_=graphLow_+span;
            columns_=plotted_=0; graphReset_=true;
        }
        const auto elapsed=millis()-m.started;
        const unsigned seconds=m.phase==Measurement::Collecting && elapsed<MEASUREMENT_WINDOW_MS ?
            (MEASUREMENT_WINDOW_MS-elapsed+999)/1000 : 0;
        if (seconds!=displaySeconds_ || displayPhase_!=m.phase) {
            displaySeconds_=seconds; displayPhase_=m.phase; nextionDirty_=true;
        }
    }
    if (nx && nextionDirty_) renderNextion();
    if (showTrace && graphReset_ && nextion_->clearGraph(graphHigh_ ? graphLow_ : 250,graphHigh_ ? graphHigh_ : 1650))
        graphReset_=false;
    if (showTrace && !graphReset_ && measurement_ && plotted_<measurement_->count) {
        // One column per 125 ms. Hold the last observed value between actual sample times.
        const unsigned column=measurement_->elapsedMs[plotted_]/125;
        const bool hold=plotted_ && columns_<column;
        const float value=measurement_->trace[plotted_-unsigned(hold)];
        if (nextion_->addViscositySample(value,millis(),true)) {
            ++columns_;
            if (!hold) ++plotted_;
        }
    }
    if (live && !graphReset_ && count_) {
        const auto& point=points_[head_];
        if (millis()-point.stamp>=STALE_MS || nextion_->addViscositySample(point.value,point.stamp)) {
            head_=(head_+1)%12; --count_;
        }
    }

    const uint32_t now = millis();
    if (lcdDirty_ && now - lcdAt_ >= LCD_PERIOD_MS) {
        renderLCD();
        lcdAt_ = now;
    }
}
