#ifndef UART_H
#define UART_H

#include <stdint.h>

class UART_Driver
{
public:
    void init(void);
    bool available(void);
    bool read(uint8_t *data);
};

#endif // UART_H