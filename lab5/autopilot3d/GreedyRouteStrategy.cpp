#include "GreedyRouteStrategy.h"

#include <stdexcept>


LazySequence<Point3D>* GreedyRouteStrategy::BuildRoute(
    const World3D& world,
    const Point3D& start,
    const Point3D& target
) {
    if (!world.IsInside(start)) {
        throw std::invalid_argument("GreedyRouteStrategy: start point is outside the world");
    }

    if (!world.IsInside(target)) {
        throw std::invalid_argument("GreedyRouteStrategy: target point is outside the world");
    }

    if (!world.IsFree(start)) {
        throw std::invalid_argument("GreedyRouteStrategy: start point is not free");
    }

    if (!world.IsFree(target)) {
        throw std::invalid_argument("GreedyRouteStrategy: target point is not free");
    }

    throw std::logic_error("GreedyRouteStrategy: route building is not implemented yet");
}
