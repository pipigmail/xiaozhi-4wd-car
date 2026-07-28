#pragma once

#include <string>
#include <driver/uart.h>

class CarController {
public:
    static CarController& Instance();

    // Initialize UART1 to talk to the car board. Idempotent.
    bool Init();

    // Send a command line to the car, wait for the ">> " reply.
    // Returns the reply text (without the ">> " prefix). Empty/"ERR ..." on timeout.
    std::string Send(const std::string& cmd, int timeout_ms = 3000);

private:
    CarController() = default;
    bool inited_ = false;
};
