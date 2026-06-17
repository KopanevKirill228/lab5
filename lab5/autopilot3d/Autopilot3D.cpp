#include "Autopilot3D.h"

#include <stdexcept>


Autopilot3D::Autopilot3D()
    : world_(),
    state_(),
    strategy_(nullptr) {
}


Autopilot3D::Autopilot3D(
    const World3D& world,
    const Point3D& start,
    const Point3D& target,
    RouteStrategy* strategy
)
    : world_(world),
    state_(start, target),
    strategy_(strategy) {
    if (strategy_ == nullptr) {
        throw std::invalid_argument("Autopilot3D: route strategy is nullptr");
    }

    if (!world_.IsInside(start)) {
        throw std::invalid_argument("Autopilot3D: start point is outside the world");
    }

    if (!world_.IsInside(target)) {
        throw std::invalid_argument("Autopilot3D: target point is outside the world");
    }
}


const World3D& Autopilot3D::GetWorld() const {
    return world_;
}


World3D& Autopilot3D::GetWorld() {
    return world_;
}


const DroneState& Autopilot3D::GetState() const {
    return state_;
}


void Autopilot3D::SetRouteStrategy(RouteStrategy* strategy) {
    if (strategy == nullptr) {
        throw std::invalid_argument("Autopilot3D: route strategy is nullptr");
    }

    strategy_ = strategy;
}


void Autopilot3D::SetPosition(const Point3D& position) {
    if (!world_.IsInside(position)) {
        throw std::invalid_argument("Autopilot3D: position is outside the world");
    }

    state_.SetPosition(position);
}


void Autopilot3D::SetTarget(const Point3D& target) {
    if (!world_.IsInside(target)) {
        throw std::invalid_argument("Autopilot3D: target is outside the world");
    }

    state_.SetTarget(target);
}


void Autopilot3D::AddObstacle(const Point3D& obstacle) {
    world_.SetObstacle(obstacle);
}


void Autopilot3D::ClearCell(const Point3D& point) {
    world_.ClearCell(point);
}


LazySequence<Point3D>* Autopilot3D::BuildRoute() {
    if (strategy_ == nullptr) {
        throw std::logic_error("Autopilot3D: route strategy is not set");
    }

    if (!state_.HasTarget()) {
        throw std::logic_error("Autopilot3D: target is not set");
    }

    return strategy_->BuildRoute(
        world_,
        state_.GetPosition(),
        state_.GetTarget()
    );
}


LazySequence<Point3D>* Autopilot3D::RebuildRoute(const Point3D& currentPosition) {
    SetPosition(currentPosition);

    return BuildRoute();
}
