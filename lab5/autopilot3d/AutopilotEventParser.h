#pragma once

#include "AutopilotEvent.h"

#include <string>


class AutopilotEventParser {
public:
    static AutopilotEvent ParseLine(const std::string& line);
};

#include "AutopilotEventParser.tpp"
