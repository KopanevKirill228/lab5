#pragma once

#include "RouteStrategy.h"


class GreedyRouteStrategy : public RouteStrategy {
private:
    int GetIndex(const World3D& world, const Point3D& point) const;

public:
    LazySequence<Point3D>* BuildRoute(
        const World3D& world,
        const Point3D& start,
        const Point3D& target
    ) override;
};
