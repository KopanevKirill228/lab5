#pragma once

#include "AutopilotEvent.h"
#include "Point3D.h"
#include "RouteStrategy.h"
#include "World3D.h"


template <class T>
class LazySequence;

template <class T>
class Sequence;


class Autopilot3D {
private:
    World3D world_;
    Point3D start_;
    Point3D target_;
    // Route strategy is not owned by Autopilot3D.
    RouteStrategy* strategy_;

public:
    Autopilot3D(
        const World3D& world,
        const Point3D& start,
        const Point3D& target,
        RouteStrategy* strategy
    );

    // Returned pointer is owned by caller.
    LazySequence<Point3D>* BuildRoute() const;

    // Returned pointer is owned by caller.
    Sequence<AutopilotEvent>* Simulate() const;

    // Returned pointer is owned by caller.
    Sequence<AutopilotEvent>* SimulateWithDynamicObstacle(
        const Point3D& obstacle,
        int appearAfterMoves
    ) const;
};
