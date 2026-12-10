#ifndef MICROPY_INCLUDED_ESP32_MODEPUCK2_H
#define MICROPY_INCLUDED_ESP32_MODEPUCK2_H

#define EPUCK2_API_MAJOR_VERSION 1
#define EPUCK2_API_MINOR_VERSION 5

// Called by the firmware at each soft reset.
void epuck2_reset(void);

#endif // MICROPY_INCLUDED_ESP32_MODEPUCK2_H
