#include "BfsRouteStrategy.h"
#include "../common/lazy/LazySequence.h"

#include <stdexcept>


int BfsRouteStrategy::GetIndex(const World3D& world, const Point3D& point) const {
    return point.GetZ() * world.GetWidth() * world.GetHeight()
        + point.GetY() * world.GetWidth()
        + point.GetX();
}


LazySequence<Point3D>* BfsRouteStrategy::BuildRoute(
    const World3D& world,
    const Point3D& start,
    const Point3D& target
) {
    if (!world.IsInside(start)) {
        throw std::invalid_argument("BfsRouteStrategy: start point is outside the world");
    }

    if (!world.IsInside(target)) {
        throw std::invalid_argument("BfsRouteStrategy: target point is outside the world");
    }

    if (!world.IsFree(start)) {
        throw std::invalid_argument("BfsRouteStrategy: start point is not free");
    }

    if (!world.IsFree(target)) {
        throw std::invalid_argument("BfsRouteStrategy: target point is not free");
    }

    int capacity = world.GetWidth() * world.GetHeight() * world.GetDepth();

    Point3D* queue = nullptr;
    Point3D* parent = nullptr;
    bool* visited = nullptr;
    bool* hasParent = nullptr;
    Point3D* routeData = nullptr;

    try {
        queue = new Point3D[capacity];
        parent = new Point3D[capacity];
        visited = new bool[capacity];
        hasParent = new bool[capacity];

        for (int i = 0; i < capacity; ++i) {
            visited[i] = false;
            hasParent[i] = false;
        }

        int head = 0;
        int tail = 0;

        int startIndex = GetIndex(world, start);
        visited[startIndex] = true;
        queue[tail] = start;
        ++tail;

        int dx[6] = { 1, -1, 0, 0, 0, 0 };
        int dy[6] = { 0, 0, 1, -1, 0, 0 };
        int dz[6] = { 0, 0, 0, 0, 1, -1 };

        while (head < tail) {
            Point3D current = queue[head];
            ++head;

            if (current.Equals(target)) {
                break;
            }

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

                int nextIndex = GetIndex(world, next);

                if (visited[nextIndex]) {
                    continue;
                }

                visited[nextIndex] = true;
                parent[nextIndex] = current;
                hasParent[nextIndex] = true;

                queue[tail] = next;
                ++tail;
            }
        }

        int targetIndex = GetIndex(world, target);

        if (!visited[targetIndex]) {
            throw std::logic_error("BfsRouteStrategy: route not found");
        }

        int routeLength = 1;
        Point3D current = target;

        while (!current.Equals(start)) {
            int currentIndex = GetIndex(world, current);

            if (!hasParent[currentIndex]) {
                throw std::logic_error("BfsRouteStrategy: route not found");
            }

            current = parent[currentIndex];
            ++routeLength;
        }

        routeData = new Point3D[routeLength];
        current = target;

        for (int i = routeLength - 1; i >= 0; --i) {
            routeData[i] = current;

            if (!current.Equals(start)) {
                current = parent[GetIndex(world, current)];
            }
        }

        LazySequence<Point3D>* result = new LazySequence<Point3D>(
            routeData,
            routeLength
        );

        delete[] routeData;
        delete[] hasParent;
        delete[] visited;
        delete[] parent;
        delete[] queue;

        return result;
    }
    catch (...) {
        delete[] routeData;
        delete[] hasParent;
        delete[] visited;
        delete[] parent;
        delete[] queue;

        throw;
    }
}
