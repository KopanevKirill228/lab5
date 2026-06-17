#pragma once

#include "Point3D.h"
#include "SphericalObservation.h"


class SphericalProjector {
private:
    static double DegreesToRadians(double degrees);
    static int RoundToInt(double value);

public:
    Point3D RestorePoint(const SphericalObservation& observation) const;
};
