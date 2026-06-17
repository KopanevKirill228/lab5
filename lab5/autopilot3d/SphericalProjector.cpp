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


Point3D SphericalProjector::RestorePoint(
    const SphericalObservation& observation
) const {
    double azimuth = DegreesToRadians(observation.GetAzimuthDegrees());
    double elevation = DegreesToRadians(observation.GetElevationDegrees());
    int distance = observation.GetDistance();

    double horizontal = static_cast<double>(distance) * std::cos(elevation);

    int dx = RoundToInt(horizontal * std::cos(azimuth));
    int dy = RoundToInt(horizontal * std::sin(azimuth));
    int dz = RoundToInt(static_cast<double>(distance) * std::sin(elevation));

    const Point3D& observer = observation.GetObserver();

    // Without distance, spherical direction gives a ray of possible positions, not one exact point.
    return Point3D(
        observer.GetX() + dx,
        observer.GetY() + dy,
        observer.GetZ() + dz
    );
}
