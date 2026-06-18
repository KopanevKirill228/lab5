#include "World3DRenderer.h"

#include "../autopilot3d/CellType.h"

#include "raylib.h"
#include "raymath.h"

#include <cmath>


World3DRenderer::World3DRenderer()
    : cell_size_(1.0f) {
}


Vector3 World3DRenderer::GetCellCenter(const Point3D& point) const {
    Vector3 result;

    result.x = static_cast<float>(point.GetX()) * cell_size_;
    result.y = static_cast<float>(point.GetZ()) * cell_size_;
    result.z = static_cast<float>(point.GetY()) * cell_size_;

    return result;
}


void World3DRenderer::DrawWorld(
    const World3D& world,
    const Point3D& start,
    const Point3D& target,
    const LazySequence<Point3D>* route,
    bool showGrid,
    Color routeColor
) const {
    if (showGrid) {
        Color gridColor = Fade(LIGHTGRAY, 0.32f);
        float halfCell = cell_size_ * 0.5f;
        float minX = -halfCell;
        float maxX = (static_cast<float>(world.GetWidth()) - 0.5f) * cell_size_;
        float minZ = -halfCell;
        float maxZ = (static_cast<float>(world.GetHeight()) - 0.5f) * cell_size_;

        for (int level = 0; level < world.GetDepth(); ++level) {
            float levelY = (static_cast<float>(level) - 0.5f) * cell_size_;

            for (int y = 0; y <= world.GetHeight(); ++y) {
                float lineZ = (static_cast<float>(y) - 0.5f) * cell_size_;
                DrawLine3D(
                    Vector3{ minX, levelY, lineZ },
                    Vector3{ maxX, levelY, lineZ },
                    gridColor
                );
            }

            for (int x = 0; x <= world.GetWidth(); ++x) {
                float lineX = (static_cast<float>(x) - 0.5f) * cell_size_;
                DrawLine3D(
                    Vector3{ lineX, levelY, minZ },
                    Vector3{ lineX, levelY, maxZ },
                    gridColor
                );
            }
        }
    }

    for (int z = 0; z < world.GetDepth(); ++z) {
        for (int y = 0; y < world.GetHeight(); ++y) {
            for (int x = 0; x < world.GetWidth(); ++x) {
                Point3D point(x, y, z);
                Vector3 center = GetCellCenter(point);

                if (world.GetCell(point) == CellType::Obstacle) {
                    DrawCube(center, cell_size_ * 0.85f, cell_size_ * 0.85f,
                        cell_size_ * 0.85f, DARKGRAY);
                    DrawCubeWires(center, cell_size_ * 0.85f, cell_size_ * 0.85f,
                        cell_size_ * 0.85f, BLACK);
                }
            }
        }
    }

    DrawRoute(route, routeColor);

    Vector3 startCenter = GetCellCenter(start);
    Vector3 targetCenter = GetCellCenter(target);

    DrawSphere(startCenter, cell_size_ * 0.28f, GREEN);
    DrawSphere(targetCenter, cell_size_ * 0.30f, BLUE);
}


void World3DRenderer::DrawRoute(
    const LazySequence<Point3D>* route,
    Color routeColor
) const {
    if (route == nullptr) {
        return;
    }

    for (int i = 0; i < route->GetLength(); ++i) {
        Vector3 current = GetCellCenter(route->Get(i));
        DrawCube(current, cell_size_ * 0.22f, cell_size_ * 0.22f,
            cell_size_ * 0.22f, routeColor);

        if (i + 1 < route->GetLength()) {
            Vector3 next = GetCellCenter(route->Get(i + 1));
            DrawLine3D(current, next, routeColor);
        }
    }
}


void World3DRenderer::DrawDrone(
    const Vector3& position,
    float angle,
    Color droneColor
) const {
    Vector3 bodySize;
    bodySize.x = 0.45f;
    bodySize.y = 0.16f;
    bodySize.z = 0.22f;

    DrawCubeV(position, bodySize, droneColor);

    Vector3 nose = position;
    nose.x += 0.34f * cosf(angle);
    nose.z += 0.34f * sinf(angle);
    DrawSphere(nose, 0.13f, ColorBrightness(droneColor, -0.35f));

    Vector3 directionTip = position;
    directionTip.x += 0.72f * cosf(angle);
    directionTip.z += 0.72f * sinf(angle);
    DrawCylinderEx(nose, directionTip, 0.055f, 0.0f, 6, YELLOW);

    Vector3 leftWing = position;
    Vector3 rightWing = position;

    leftWing.x += 0.18f * cosf(angle + 1.5708f);
    leftWing.z += 0.18f * sinf(angle + 1.5708f);
    rightWing.x += 0.18f * cosf(angle - 1.5708f);
    rightWing.z += 0.18f * sinf(angle - 1.5708f);

    DrawCube(leftWing, 0.14f, 0.06f, 0.56f, droneColor);
    DrawCube(rightWing, 0.14f, 0.06f, 0.56f, droneColor);
}


void World3DRenderer::DrawObstacleMarker(
    const Point3D& point,
    Color color
) const {
    Vector3 center = GetCellCenter(point);

    DrawCube(center, cell_size_ * 0.88f, cell_size_ * 0.88f,
        cell_size_ * 0.88f, color);
    DrawCubeWires(center, cell_size_ * 0.92f, cell_size_ * 0.92f,
        cell_size_ * 0.92f, RAYWHITE);
}


void World3DRenderer::DrawObservation(
    const Point3D& observer,
    const Point3D& restoredPoint
) const {
    Vector3 observerCenter = GetCellCenter(observer);
    Vector3 restoredCenter = GetCellCenter(restoredPoint);
    Color observationColor = Color{ 0, 220, 210, 255 };

    DrawLine3D(observerCenter, restoredCenter, observationColor);
    DrawSphere(restoredCenter, cell_size_ * 0.24f, MAGENTA);
    DrawSphereWires(restoredCenter, cell_size_ * 0.30f, 8, 8, RAYWHITE);
}
