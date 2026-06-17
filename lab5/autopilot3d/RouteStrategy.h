#pragma once

#include "Point3D.h"
#include "World3D.h"


template <class T>
class LazySequence;


class RouteStrategy {
public:
    virtual ~RouteStrategy() = default;

    // Returned pointer is owned by caller.
    virtual LazySequence<Point3D>* BuildRoute(
        const World3D& world,
        const Point3D& start,
        const Point3D& target
    ) = 0;
};
