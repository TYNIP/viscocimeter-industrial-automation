#pragma once

#include <cstddef>
#include <cstdint>

class SimpleESPNow
{
public:
    // Un solo receptor ESP-NOW por dispositivo. Llamar desde la tarea de aplicación.
    // Canal 0 adopta el actual. Un canal explícito solo se ajusta al arrancar Wi-Fi.
    bool setup(uint8_t channel);
    bool setup(uint8_t channel, bool installReceiver);
    bool addPeer(const uint8_t* mac);

    // Unicast de 1 a 250 bytes. true indica que ESP-IDF aceptó el envío.
    bool send(const uint8_t* mac, const void* data, size_t size);

    // Consume el último paquete. Solo copia si el tamaño coincide exactamente.
    // Si se pasa sourceMac, debe apuntar a 6 bytes para la MAC del transmisor.
    bool receive(void* data, size_t size, uint8_t* sourceMac = nullptr);

    bool getStaMac(uint8_t* mac) const; // mac debe apuntar a 6 bytes.
    uint8_t channel() const;            // 0 si no está inicializado o falla la consulta.
};
