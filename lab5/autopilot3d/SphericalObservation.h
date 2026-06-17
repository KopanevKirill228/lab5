#pragma once

#include "Point3D.h"

#include <stdexcept>


class SphericalObservation {
private:
    Point3D observer_;
    int azimuth_degrees_;
    int elevation_degrees_;
    int distance_;

public:
    SphericalObservation()
        : observer_(),
        azimuth_degrees_(0),
        elevation_degrees_(0),
        distance_(0) {
    }

    SphericalObservation(
        const Point3D& observer,
        int azimuthDegrees,
        int elevationDegrees,
        int distance
    )
        : observer_(observer),
        azimuth_degrees_(azimuthDegrees),
        elevation_degrees_(elevationDegrees),
        distance_(distance) {
        if (distance_ < 0) {
            throw std::invalid_argument("SphericalObservation: distance is negative");
        }
    }

    const Point3D& GetObserver() const {
        return observer_;
    }

    int GetAzimuthDegrees() const {
        return azimuth_degrees_;
    }

    int GetElevationDegrees() const {
        return elevation_degrees_;
    }

    int GetDistance() const {
        return distance_;
    }
};
