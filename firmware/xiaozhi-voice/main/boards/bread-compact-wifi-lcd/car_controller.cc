#include "car_controller.h"

#include <esp_log.h>
#include <cstring>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* TAG = "car_ctrl";

#define CAR_UART_NUM   UART_NUM_1
#define CAR_UART_TX    13
#define CAR_UART_RX    14
#define CAR_UART_BAUD  115200

CarController& CarController::Instance() {
    static CarController inst;
    return inst;
}

bool CarController::Init() {
    if (inited_) return true;

    uart_config_t cfg = {};
    cfg.baud_rate  = CAR_UART_BAUD;
    cfg.data_bits  = UART_DATA_8_BITS;
    cfg.parity     = UART_PARITY_DISABLE;
    cfg.stop_bits  = UART_STOP_BITS_1;
    cfg.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;

    bool ok = (uart_param_config(CAR_UART_NUM, &cfg) == ESP_OK);
    ok &= (uart_set_pin(CAR_UART_NUM, CAR_UART_TX, CAR_UART_RX,
                        UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) == ESP_OK);
    ok &= (uart_driver_install(CAR_UART_NUM, 512, 512, 0, NULL, 0) == ESP_OK);
    inited_ = ok;
    ESP_LOGI(TAG, "UART%d init TX=%d RX=%d %s", CAR_UART_NUM, CAR_UART_TX, CAR_UART_RX, ok ? "OK" : "FAIL");
    return ok;
}

std::string CarController::Send(const std::string& cmd, int timeout_ms) {
    if (!inited_ && !Init()) {
        return std::string("ERR car uart init failed");
    }

    uart_flush_input(CAR_UART_NUM);
    std::string out = cmd + "\n";
    uart_write_bytes(CAR_UART_NUM, out.data(), out.size());

    std::string buf;
    uint8_t ch = 0;
    int elapsed = 0;
    const int step = 50;
    while (elapsed < timeout_ms) {
        int n = uart_read_bytes(CAR_UART_NUM, &ch, 1, pdMS_TO_TICKS(step));
        if (n > 0) {
            buf += (char)ch;
            if (ch == '\n') break;
        } else {
            elapsed += step;
        }
    }

    size_t pos = buf.find(">> ");
    std::string reply = (pos != std::string::npos) ? buf.substr(pos + 3) : buf;
    while (!reply.empty() && (reply.back() == '\n' || reply.back() == '\r')) {
        reply.pop_back();
    }
    if (reply.empty()) {
        reply = "ERR no reply (timeout)";
    }
    ESP_LOGI(TAG, "send '%s' -> '%s'", cmd.c_str(), reply.c_str());
    return reply;
}
