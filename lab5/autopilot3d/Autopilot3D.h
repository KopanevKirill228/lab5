#pragma once

#include "DroneState.h"
#include "RouteStrategy.h"
#include "World3D.h"


class Autopilot3D {
private:
    World3D world_;
    DroneState state_;
    RouteStrategy* strategy_;

public:
    Autopilot3D();
    Autopilot3D(
        const World3D& world,
        const Point3D& start,
        const Point3D& target,
        RouteStrategy* strategy
    );

    const World3D& GetWorld() const;
    World3D& GetWorld();

    const DroneState& GetState() const;

    void SetRouteStrategy(RouteStrategy* strategy);
    void SetPosition(const Point3D& position);
    void SetTarget(const Point3D& target);
    void AddObstacle(const Point3D& obstacle);
    void ClearCell(const Point3D& point);

    LazySequence<Point3D>* BuildRoute();
    LazySequence<Point3D>* RebuildRoute(const Point3D& currentPosition);
};
