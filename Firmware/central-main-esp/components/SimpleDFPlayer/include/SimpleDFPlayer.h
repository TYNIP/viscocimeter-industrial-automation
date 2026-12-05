#pragma once

#include <cstdint>

class SimpleDFPlayer
{
public:
    // UART1 exclusivo. Llamar desde una sola tarea.
    bool setup(int txPin, int powerPin);
    void on();
    void off();
    void update();
    bool ready() const; // Secuencia de arranque enviada; el módulo no devuelve confirmación.

    // false: no se envio una trama completa. Sin cola ni reintento automatico.
    // Si aun no esta listo o falta el intervalo, volver a intentar en otro ciclo.
    bool play(uint16_t track); // 1..9999, /MP3/NNNN.mp3.
    bool pause();
    bool resume();
    bool stop();
    bool setVolume(uint8_t volume); // 0..30.
    bool next();
    bool previous();

private:
    enum class State { OFF, STARTING, SELECT_SD, SET_VOLUME, WAIT_READY, READY };

    bool sendCommand(uint8_t command, uint16_t parameter = 0);
    bool writeCommand(uint8_t command, uint16_t parameter, int64_t settleUs);

    int txPin_ = -1;
    int powerPin_ = -1;
    State state_ = State::OFF;
    bool txErrorLogged_ = false;
    int64_t nextCommandUs_ = 0;
};
