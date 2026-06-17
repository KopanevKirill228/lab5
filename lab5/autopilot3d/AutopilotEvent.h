#pragma once

#include "AutopilotEventType.h"
#include "Point3D.h"

#include <string>


struct AutopilotEvent {
    AutopilotEventType type;
    Point3D position;
    double value;
    std::string message;

    AutopilotEvent()
        : type(AutopilotEventType::Unknown),
        position(),
        value(0.0),
        message("") {
    }

    AutopilotEvent(
        AutopilotEventType eventType,
        const Point3D& eventPosition,
        double eventValue,
        const std::string& eventMessage
    )
        : type(eventType),
        position(eventPosition),
        value(eventValue),
        message(eventMessage) {
    }
};
