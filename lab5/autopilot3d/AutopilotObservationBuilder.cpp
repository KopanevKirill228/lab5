#include "AutopilotObservationBuilder.h"

#include <stdexcept>


SphericalObservation AutopilotObservationBuilder::BuildObservation(
    const Point3D& observer,
    const AutopilotEvent& event
) {
    if (event.type != AutopilotEventType::Observe) {
        throw std::invalid_argument(
            "AutopilotObservationBuilder: event is not OBSERVE"
        );
    }

    return SphericalObservation(
        observer,
        event.position.GetX(),
        event.position.GetY(),
        event.position.GetZ()
    );
}
