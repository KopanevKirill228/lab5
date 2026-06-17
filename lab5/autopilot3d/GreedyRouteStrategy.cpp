#include "GreedyRouteStrategy.h"
#include "../common/lazy/LazySequence.h"

#include <stdexcept>


int GreedyRouteStrategy::GetIndex(const World3D& world, const Point3D& point) const {
    return point.GetZ() * world.GetWidth() * world.GetHeight()
        + point.GetY() * world.GetWidth()
        + point.GetX();
}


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

    int capacity = world.GetWidth() * world.GetHeight() * world.GetDepth();

    Point3D* routeData = nullptr;
    bool* visited = nullptr;

    try {
        routeData = new Point3D[capacity];
        visited = new bool[capacity];

        for (int i = 0; i < capacity; ++i) {
            visited[i] = false;
        }

        Point3D current = start;
        int routeLength = 0;

        routeData[routeLength] = current;
        ++routeLength;
        visited[GetIndex(world, current)] = true;

        int dx[6] = { 1, -1, 0, 0, 0, 0 };
        int dy[6] = { 0, 0, 1, -1, 0, 0 };
        int dz[6] = { 0, 0, 0, 0, 1, -1 };

        while (!current.Equals(target)) {
            if (routeLength >= capacity) {
                throw std::logic_error("GreedyRouteStrategy: route not found");
            }

            bool hasBest = false;
            Point3D best;
            int bestDistance = 0;

            for (int i = 0; i < 6; ++i) {
                Point3D next(
                    current.GetX() + dx[i],
                    current.GetY() + dy[i],
                    current.GetZ() + dz[i]
                );

                if (!world.IsInside(next)) {
                    continue;
                }

                if (!world.IsFree(next)) {
                    continue;
                }

                if (visited[GetIndex(world, next)]) {
                    continue;
                }

                int distance = next.GetManhattanDistanceTo(target);

                if (!hasBest || distance < bestDistance) {
                    hasBest = true;
                    best = next;
                    bestDistance = distance;
                }
            }

            if (!hasBest) {
                throw std::logic_error("GreedyRouteStrategy: route not found");
            }

            current = best;
            routeData[routeLength] = current;
            ++routeLength;
            visited[GetIndex(world, current)] = true;
        }

        LazySequence<Point3D>* result = new LazySequence<Point3D>(
            routeData,
            routeLength
        );

        delete[] visited;
        delete[] routeData;

        return result;
    }
    catch (...) {
        delete[] visited;
        delete[] routeData;

        throw;
    }
}
