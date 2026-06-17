#pragma once

#include "AutopilotEventType.h"
#include "Point3D.h"

#include <string>


struct AutopilotEvent {
    AutopilotEventType type;

    Point3D position;
    Point3D obstacle;

    double azimuth;
    double elevation;
    double distance;

    std::string message;

    AutopilotEvent()
        : type(AutopilotEventType::Unknown),
        position(),
        obstacle(),
        azimuth(0.0),
        elevation(0.0),
        distance(0.0),
        message("") {
    }

    AutopilotEvent(
        AutopilotEventType eventType,
        const Point3D& eventPosition,
        const Point3D& eventObstacle,
        double eventAzimuth,
        double eventElevation,
        double eventDistance,
        const std::string& eventMessage
    )
        : type(eventType),
        position(eventPosition),
        obstacle(eventObstacle),
        azimuth(eventAzimuth),
        elevation(eventElevation),
        distance(eventDistance),
        message(eventMessage) {
    }
};
