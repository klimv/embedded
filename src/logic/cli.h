/*
 * [Logic] Командний інтерфейс у UART: налаштування параметрів,
 *        діагностика, калібрування. Стійкий до "сміття" на вході.
 */
#pragma once
#include <Arduino.h>
#include "config.h"

namespace cli {

class Parser {
public:
    // Подати один байт з UART. Рядок обробляється по '\n' або '\r'.
    void feed(char c);

private:
    void execute(char* line);
    char    buf_[cfg::CMD_BUF_LEN] = {};
    uint8_t len_      = 0;
    bool    overflow_ = false;
};

} // namespace cli
