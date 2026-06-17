#include "Autopilot3D.h"

#include "../common/lazy/LazySequence.h"
#include "../common/lib/ArraySequence.h"

#include <stdexcept>


static void AppendAutopilotEvent(
    MutableArraySequence<AutopilotEvent>* events,
    const AutopilotEvent& event
) {
    if (events == nullptr) {
        throw std::invalid_argument("Autopilot3D: events sequence is nullptr");
    }

    Sequence<AutopilotEvent>* result = events->Append(event);

    if (result == nullptr) {
        throw std::runtime_error("Autopilot3D: append returned nullptr");
    }

    if (result != events) {
        delete result;
        throw std::runtime_error("Autopilot3D: event sequence must be mutable");
    }
}


static void ValidateRouteStart(
    const LazySequence<Point3D>* route,
    const Point3D& expectedStart
) {
    if (route == nullptr) {
        throw std::runtime_error("Autopilot3D: route strategy returned nullptr");
    }

    if (route->GetLength() == 0) {
        throw std::runtime_error("Autopilot3D: route is empty");
    }

    if (!route->GetFirst().Equals(expectedStart)) {
        throw std::runtime_error("Autopilot3D: route does not start at current position");
    }
}


Autopilot3D::Autopilot3D(
    const World3D& world,
    const Point3D& start,
    const Point3D& target,
    RouteStrategy* strategy
)
    : world_(world),
    start_(start),
    target_(target),
    strategy_(strategy) {
    if (strategy_ == nullptr) {
        throw std::invalid_argument("Autopilot3D: route strategy is nullptr");
    }

    if (!world_.IsInside(start_)) {
        throw std::invalid_argument("Autopilot3D: start point is outside the world");
    }

    if (!world_.IsInside(target_)) {
        throw std::invalid_argument("Autopilot3D: target point is outside the world");
    }
}


LazySequence<Point3D>* Autopilot3D::BuildRoute() const {
    if (strategy_ == nullptr) {
        throw std::logic_error("Autopilot3D: route strategy is not set");
    }

    return strategy_->BuildRoute(world_, start_, target_);
}


Sequence<AutopilotEvent>* Autopilot3D::Simulate() const {
    MutableArraySequence<AutopilotEvent>* events = nullptr;
    LazySequence<Point3D>* route = nullptr;

    try {
        events = new MutableArraySequence<AutopilotEvent>();
        route = BuildRoute();
        ValidateRouteStart(route, start_);

        AppendAutopilotEvent(
            events,
            AutopilotEvent(AutopilotEventType::Start, start_, 0.0, "")
        );

        for (int i = 1; i < route->GetLength(); ++i) {
            AppendAutopilotEvent(
                events,
                AutopilotEvent(AutopilotEventType::Move, route->Get(i), 0.0, "")
            );
        }

        AppendAutopilotEvent(
            events,
            AutopilotEvent(AutopilotEventType::Arrived, target_, 0.0, "")
        );

        AppendAutopilotEvent(
            events,
            AutopilotEvent(AutopilotEventType::End, Point3D(), 0.0, "")
        );

        delete route;

        return events;
    }
    catch (...) {
        delete route;
        delete events;

        throw;
    }
}


Sequence<AutopilotEvent>* Autopilot3D::SimulateWithDynamicObstacle(
    const Point3D& obstacle,
    int appearAfterMoves
) const {
    if (appearAfterMoves < 0) {
        throw std::invalid_argument("Autopilot3D: appearAfterMoves is negative");
    }

    MutableArraySequence<AutopilotEvent>* events = nullptr;
    LazySequence<Point3D>* route = nullptr;

    try {
        World3D dynamicWorld(world_);

        if (!dynamicWorld.IsInside(obstacle)) {
            throw std::invalid_argument("Autopilot3D: dynamic obstacle is outside the world");
        }

        events = new MutableArraySequence<AutopilotEvent>();
        route = strategy_->BuildRoute(dynamicWorld, start_, target_);
        ValidateRouteStart(route, start_);

        AppendAutopilotEvent(
            events,
            AutopilotEvent(AutopilotEventType::Start, start_, 0.0, "")
        );

        Point3D current = start_;
        bool obstacleAppeared = false;
        int movesDone = 0;
        int routeIndex = 1;

        while (!current.Equals(target_)) {
            if (!obstacleAppeared && movesDone == appearAfterMoves) {
                if (obstacle.Equals(current)) {
                    throw std::invalid_argument(
                        "Autopilot3D: dynamic obstacle cannot appear at current position"
                    );
                }

                dynamicWorld.SetObstacle(obstacle);
                obstacleAppeared = true;

                AppendAutopilotEvent(
                    events,
                    AutopilotEvent(AutopilotEventType::Obstacle, obstacle, 0.0, "")
                );

                AppendAutopilotEvent(
                    events,
                    AutopilotEvent(AutopilotEventType::Replan, Point3D(), 0.0, "")
                );

                LazySequence<Point3D>* newRoute = strategy_->BuildRoute(
                    dynamicWorld,
                    current,
                    target_
                );

                delete route;
                route = newRoute;
                newRoute = nullptr;

                ValidateRouteStart(route, current);
                routeIndex = 1;

                continue;
            }

            if (routeIndex >= route->GetLength()) {
                throw std::runtime_error("Autopilot3D: route ended before target");
            }

            current = route->Get(routeIndex);
            ++routeIndex;
            ++movesDone;

            AppendAutopilotEvent(
                events,
                AutopilotEvent(AutopilotEventType::Move, current, 0.0, "")
            );
        }

        AppendAutopilotEvent(
            events,
            AutopilotEvent(AutopilotEventType::Arrived, target_, 0.0, "")
        );

        AppendAutopilotEvent(
            events,
            AutopilotEvent(AutopilotEventType::End, Point3D(), 0.0, "")
        );

        delete route;

        return events;
    }
    catch (...) {
        delete route;
        delete events;

        throw;
    }
}
