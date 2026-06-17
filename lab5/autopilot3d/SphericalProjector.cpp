#include "SphericalProjector.h"

#include <cmath>


double SphericalProjector::DegreesToRadians(double degrees) {
    const double pi = 3.14159265358979323846;

    return degrees * pi / 180.0;
}


int SphericalProjector::RoundToInt(double value) {
    if (value >= 0.0) {
        return static_cast<int>(value + 0.5);
    }

    return static_cast<int>(value - 0.5);
}


Point3D SphericalProjector::Project(
    const Point3D& origin,
    const SphericalObservation& observation
) {
    double azimuth = DegreesToRadians(observation.GetAzimuth());
    double elevation = DegreesToRadians(observation.GetElevation());
    double distance = observation.GetDistance();

    double horizontal = distance * std::cos(elevation);

    int dx = RoundToInt(horizontal * std::cos(azimuth));
    int dy = RoundToInt(horizontal * std::sin(azimuth));
    int dz = RoundToInt(distance * std::sin(elevation));

    return Point3D(
        origin.GetX() + dx,
        origin.GetY() + dy,
        origin.GetZ() + dz
    );
}
