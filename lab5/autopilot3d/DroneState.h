#pragma once

#include "Point3D.h"


class DroneState {
private:
    Point3D position_;
    Point3D target_;
    bool has_target_;

public:
    DroneState()
        : position_(),
        target_(),
        has_target_(false) {
    }

    DroneState(const Point3D& position, const Point3D& target)
        : position_(position),
        target_(target),
        has_target_(true) {
    }

    const Point3D& GetPosition() const {
        return position_;
    }

    const Point3D& GetTarget() const {
        return target_;
    }

    bool HasTarget() const {
        return has_target_;
    }

    void SetPosition(const Point3D& position) {
        position_ = position;
    }

    void SetTarget(const Point3D& target) {
        target_ = target;
        has_target_ = true;
    }

    void ClearTarget() {
        has_target_ = false;
    }
};
