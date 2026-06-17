#pragma once

#include "../autopilot3d/Point3D.h"
#include "../autopilot3d/World3D.h"
#include "../common/lazy/LazySequence.h"

#include "raylib.h"


class World3DRenderer {
private:
    float cell_size_;

public:
    World3DRenderer();

    Vector3 GetCellCenter(const Point3D& point) const;

    void DrawWorld(
        const World3D& world,
        const Point3D& start,
        const Point3D& target,
        const LazySequence<Point3D>* route,
        bool showGrid
    ) const;

    void DrawRoute(const LazySequence<Point3D>* route) const;
    void DrawDrone(const Vector3& position, float angle) const;
};
