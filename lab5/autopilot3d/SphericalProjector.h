#pragma once

#include "Point3D.h"
#include "SphericalObservation.h"


class SphericalProjector {
private:
    static double DegreesToRadians(double degrees);
    static int RoundToInt(double value);

public:
    static Point3D Project(
        const Point3D& origin,
        const SphericalObservation& observation
    );
};
