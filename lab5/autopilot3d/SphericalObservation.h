#pragma once

#include <stdexcept>


class SphericalObservation {
private:
    double azimuth_;
    double elevation_;
    double distance_;

public:
    SphericalObservation()
        : azimuth_(0.0),
        elevation_(0.0),
        distance_(0.0) {
    }

    SphericalObservation(double azimuth, double elevation, double distance)
        : azimuth_(azimuth),
        elevation_(elevation),
        distance_(distance) {
        if (distance_ < 0.0) {
            throw std::invalid_argument("SphericalObservation: distance is negative");
        }
    }

    double GetAzimuth() const {
        return azimuth_;
    }

    double GetElevation() const {
        return elevation_;
    }

    double GetDistance() const {
        return distance_;
    }
};
