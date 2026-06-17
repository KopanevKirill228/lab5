#pragma once

#include "AutopilotEvent.h"
#include "Point3D.h"
#include "SphericalObservation.h"


class AutopilotObservationBuilder {
public:
    static SphericalObservation BuildObservation(
        const Point3D& observer,
        const AutopilotEvent& event
    );
};
