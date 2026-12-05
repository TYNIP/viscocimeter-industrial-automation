#include "definitions.h"
#include "SpindlePid.h"
#include "Temperature/Temperature.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_system.h"

extern "C" void app_main()
{
    // SETUP
    ESP_LOGI("Viscometer","BOOT reset_reason=%d",int(esp_reset_reason()));
    for (unsigned i = 0; i < 3; ++i) mosfets[i].setupOutput(MOSFET_PINS[i], false);
    const bool encoderOK[] = {
        encoders[0].setup(ENC1_PINS, deg_per_edge),
        encoders[1].setup(ENC2_PINS, deg_per_edge),
        encoders[2].setup(ENC3_PINS, deg_per_edge)
    };
    for (auto& channel : filter) channel.setup(a, b);
    viscometer.setup(MUX_PINS, DAC_PIN);
    pot[0].setupOutput(POT_PINS[0], false);
    pot[1].setupOutput(POT_PINS[1], true);
    pot[2].setupOutput(POT_PINS[2], false);

    reportAdcSetup(adc.setup(ADC_PINS));
    Temperature temperature;
    SpindlePid regulation;
    visc::Evidence applied;
    bool sampling=false, tracking=false;
    int expectedMask=0, filtered=0, heldLiquidMv=0, runDirection=0;
    unsigned samples=0;
    int64_t enabledAt=0, nextAnalogLog=0;
    double procedureRpm=0;

    auto muxMatches = [&]() {
        const unsigned address=viscometer.muxAddress();
        if (address==unsigned(applied.spindle)) return true;
        ESP_LOGE("Viscometer","MUX_MISMATCH state=%d spindle=%d GPIO5=%u GPIO15=%u",
                 applied.state,applied.spindle+1,address & 1u,address >> 1);
        return false;
    };

    auto checkProcedure = [&]() -> const char* {
        const auto now=esp_timer_get_time();
        const int spindle=applied.spindle;
        if (!muxMatches()) return "HARDWARE";
        const auto motion=encoders[spindle].rotation();
        procedureRpm=motion.rpm;
        const bool fresh=motion.moving && !motion.broken && visc::rotationInBand(spindle,procedureRpm);
        const int direction=procedureRpm>0 ? 1 : -1;
        if (fresh && runDirection && direction!=runDirection) return "RPM_LOST";
        if (applied.flags&visc::Rotation) return fresh ? nullptr : "RPM_LOST";
        if (now-enabledAt>=int64_t(visc::startupMs)*1000) return "NO_ROTATION";
        if (fresh) {
            runDirection=direction;
            applied.flags|=visc::Rotation;
            ESP_LOGI("Viscometer","ROTATION_DETECTED spindle=%d rpm=%.2f",spindle+1,procedureRpm);
        }
        return nullptr;
    };

    // MAIN LOOP
    while (true) {
        bool ok=true, acquisitionFailed=false, hardwareError=false;
        const char* motorError=nullptr;
        const char* terminalAdc=nullptr;
        const char* terminalMotor=nullptr;
        int terminalCode=0;
        char buffer[128];
        if (bluetooth.available()) {
            int length=bluetooth.read(buffer,sizeof(buffer)-1);
            visc::Fields fields;
            visc::Command cmd;
            ok=!adc.stopFailed() && length>0 && size_t(length)<sizeof(buffer);
            const auto* pid=bluetooth.pidCommand();
            const bool idle=!regulation.mask() && !applied.mask && applied.known==7;
            const bool passive=pid && !pid->mask() && idle;
            if (ok) {
                if (buffer[length-1]=='\n') --length;
                if (length && buffer[length-1]=='\r') --length;
                buffer[length]=0;
                ok=fields.parse(buffer,true) && visc::payload(fields,0,cmd) && !cmd.ud && !cmd.inc &&
                   (passive || visc::canApply(cmd,applied));
            }
            if (ok && pid) {
                motorError=regulation.admission(*pid);
                if (motorError && idle) {
                    bluetooth.rejectIdlePid(motorError);
                    motorError=nullptr;
                } else {
                    if (!motorError && !passive && applied.spindle!=3 && !viscometer.selectSpindle(4)) {
                        motorError="HARDWARE"; hardwareError=true;
                    }
                    if (!motorError)
                        motorError=regulation.applyAdmitted(*pid,MOSFET_PINS,encoderOK,encoders,esp_timer_get_time());
                    ok=!motorError;
                    if (ok && !passive) {
                        expectedMask=regulation.mask();
                        applied={}; applied.state=visc::Motors; applied.spindle=3;
                    }
                }
            } else if (ok) {
                // A priority OFF also detaches every PWM channel before fixed-DC writes.
                if (regulation.mask() && !regulation.stop(MOSFET_PINS,encoders)) { ok=false; hardwareError=true; }
                const int state=cmd.state, mask=cmd.mask, spindle=cmd.spindle;
                const bool start=visc::active(cmd);
                const bool park=state==visc::Liquid && !mask;
                const bool captureAir=park && applied.state==visc::Air;
                const bool endingMeasure=cmd.stop() && tracking && applied.state==visc::Measure && (applied.flags&visc::Sample);
                if (park) {
                    acquisitionFailed=!adc.referenceFresh();
                    if (!acquisitionFailed) motorError=checkProcedure();
                    ok=!acquisitionFailed && !motorError;
                }
                // A procedure starts from checked LOW, even when the selected motor was already on.
                for (int i=0;i<3;++i) {
                    if (start || !(mask & (1<<i))) {
                        if (mosfets[i].set(0)) expectedMask&=~(1<<i);
                        else { ok=false; hardwareError=true; }
                    }
                }
                // All enables have already been driven LOW. Validate the last measured interval
                // before cancelling DMA; a stale result can never prevent the requested OFF.
                if (endingMeasure) {
                    if (!adc.referenceFresh()) {
                        terminalAdc=adc.diagnostics().stage;
                        terminalCode=adc.diagnostics().error;
                        reportAdcFault(samples);
                    } else terminalMotor=checkProcedure();
                }
                if (tracking) { encoders[applied.spindle].endRotation(); tracking=false; }
                if (sampling) { ok=adc.cancel() && ok; sampling=false; }
                ok=ok && viscometer.selectSpindle(spindle+1);
                if (ok && start && !encoderOK[spindle]) { motorError="ENCODER"; ok=false; }
                if (ok && start) {
                    ok=adc.setup(ADC_PINS);
                    acquisitionFailed=!ok;
                    if (!ok) reportAdcSetup(false);
                }
                if (ok) {
                    if (park) {
                        if (captureAir) { applied.k=filtered; applied.flags=visc::K; }
                        else { heldLiquidMv=filtered; applied.flags=visc::K|visc::LiquidHeld; }
                        ESP_LOGI("Viscometer","%s spindle=%d mv=%d",
                                 captureAir ? "CAL_AIR_REFERENCE_CAPTURED" : "LIQUID_REFERENCE_HELD",spindle+1,filtered);
                    } else if (start) {
                        applied.flags=state==visc::Air ? 0 : visc::K;
                        if (state==visc::Air) { applied.k=applied.m=heldLiquidMv=runDirection=0; }
                        filter[2+state].setup(a,b);
                    } else if (state==visc::Off || !(applied.flags&visc::K)) {
                        applied.flags=0; applied.k=applied.m=heldLiquidMv=runDirection=0;
                    }
                    samples=0;
                    applied.valid&=~8u;
                    applied.viscosity=0;
                    for (int i=0;i<3 && ok;++i) {
                        if (mask&(1<<i)) {
                            if (mosfets[i].set(1)) expectedMask|=1<<i;
                            else { ok=false; hardwareError=true; }
                        }
                    }
                    if (ok) {
                        expectedMask=mask; applied.state=state; applied.spindle=spindle;
                        if (start) {
                            encoders[spindle].beginRotation();
                            tracking=true; procedureRpm=0;
                            enabledAt=esp_timer_get_time();
                            ESP_LOGI("Viscometer","MOTOR_START state=%d spindle=%d mask=%d",state,spindle+1,mask);
                        }
                    }
                }
            }
        }

        // STATE MACHINE
        if (ok && regulation.mask()) {
            motorError=regulation.update(encoders,esp_timer_get_time());
            ok=!motorError;
        }
        if (ok && tracking) { motorError=checkProcedure(); ok=!motorError; }
        if (ok && tracking && (applied.flags&visc::Rotation)) {
            if (!sampling) {
                if (applied.state==visc::Measure) {
                    applied.m=heldLiquidMv;
                    ok=viscometer.updateCalibration(applied.k,applied.m);
                    if (ok) applied.flags|=visc::M|visc::Dac;
                }
                if (ok) {
                    ok=sampling=adc.start(applied.state==visc::Measure ? 1 : 0);
                    acquisitionFailed=!ok;
                    if (ok) ESP_LOGI("Viscometer","ADC_READY state=%d spindle=%d",applied.state,applied.spindle+1);
                }
            } else {
                int mv;
                const auto result=adc.poll(mv);
                ok=result!=SimpleADC::Result::FAILED;
                acquisitionFailed=!ok;
                if (result==SimpleADC::Result::READY && !muxMatches()) {
                    motorError="HARDWARE";
                    ok=false;
                } else if (result==SimpleADC::Result::READY) {
                    filtered=int(filter[2+applied.state].apply(mv));
                    if (samples<FILTER_SAMPLES) ++samples;
                    if (samples==FILTER_SAMPLES) {
                        if (!(applied.flags&visc::Sample))
                            ESP_LOGI("Viscometer","FIRST_VALID_SAMPLE state=%d spindle=%d mv=%d",applied.state,applied.spindle+1,filtered);
                        const auto now=esp_timer_get_time();
                        if (!(applied.flags&visc::Sample) || now>=nextAnalogLog) {
                            const auto& reading=adc.diagnostics();
                            const unsigned address=viscometer.muxAddress();
                            ESP_LOGI("Viscometer","MUX_ADC state=%d spindle=%d GPIO5=%u GPIO15=%u adc_gpio=%u ch=%d raw=%d mv=%d filtered_mv=%d",
                                     applied.state,applied.spindle+1,address & 1u,address >> 1,
                                     unsigned(ADC_PINS[applied.state==visc::Measure]),reading.channel,reading.raw,mv,filtered);
                            nextAnalogLog=now+1000000;
                        }
                        applied.flags|=visc::Sample;
                        if (applied.state==visc::Measure) {
                            applied.viscosity=viscometer.returnVisc(filtered);
                            applied.valid|=8;
                            ++applied.acquisition;
                            applied.acquiredMs=uint32_t(esp_timer_get_time()/1000);
                        }
                    }
                }
            }
        }
        const char* adcStage=nullptr;
        int adcError=0;
        if (acquisitionFailed || (!ok && adc.stopFailed())) {
            adcStage=adc.diagnostics().stage;
            adcError=adc.diagnostics().error;
        }
        for (int i=0;i<3;++i) {
            if (regulation.mask()&(1<<i)) continue; // Duty readback is checked by regulation.update().
            if (mosfets[i].get()!=((expectedMask>>i)&1)) {
                if (ok) ESP_LOGE("Viscometer","Unexpected motor %d level",i+1);
                ok=false;
                hardwareError=true;
            }
        }
        if (!ok) {
            bool safe=regulation.stop(MOSFET_PINS,encoders);
            for (auto& motor:mosfets) safe=motor.set(0) && safe;
            if (tracking) { encoders[applied.spindle].endRotation(); tracking=false; }
            if (adcStage) reportAdcFault(samples);
            if (motorError) ESP_LOGE("Viscometer","%s state=%d spindle=%d rpm=%.2f",motorError,applied.state,applied.spindle+1,procedureRpm);
            safe=adc.cancel() && safe;
            safe=viscometer.selectSpindle(4) && safe;
            acquisitionFailed=acquisitionFailed && safe && !hardwareError;
            // A failed PWM register or driver setup invalidates its execution evidence.
            if (!safe || hardwareError || (motorError && !strcmp(motorError,"HARDWARE"))) motorError=nullptr;
            applied={}; sampling=false; samples=0; expectedMask=heldLiquidMv=runDirection=0;
        }

        // TELEMETRY
        applied.mask = 0;
        applied.known = 0;
        for (int i = 0; i < 3; ++i) {
            const int level = regulation.mask()&(1<<i) ? (ok ? 1 : -1) : mosfets[i].get();
            if (level == 0 || level == 1) {
                applied.known |= 1 << i;
                applied.mask |= level << i;
            }
            if (encoderOK[i]) {
                applied.rpm[i] = filter[i].apply((encoders[i].getSpeed() / 360) * 60);
                if (tracking && i==applied.spindle && (applied.flags&visc::Rotation)) applied.rpm[i]=procedureRpm;
                if (std::isfinite(applied.rpm[i])) applied.valid |= 1u << i;
                else applied.valid &= ~(1u << i);
            }
        }
        if (terminalAdc || terminalMotor) reportTerminalFailure(terminalMotor,terminalAdc,terminalCode);
        if (bluetooth.pidCommand()) {
            const float errors[]={regulation.error(0),regulation.error(1),regulation.error(2)};
            bluetooth.pidFeedback(regulation.observed(),regulation.sampleMs(),errors);
        }
        reportExecution(applied, ok && !adc.stopFailed(), acquisitionFailed, adcStage, adcError, motorError);
        const int length = snprintf(buffer, sizeof(buffer), "%d,%.2f,%.2f,%.2f\n",
            int(applied.viscosity), applied.rpm[0], applied.rpm[1], applied.rpm[2]);
        if (length > 0 && size_t(length) < sizeof(buffer)) bluetooth.write(buffer, length);
        const uint32_t nowMs = uint32_t(esp_timer_get_time() / 1000);
        temperature.update(nowMs);
        bluetooth.publishTemperature(temperature.reading(nowMs));
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
