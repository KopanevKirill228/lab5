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
    bool showGrid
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

    DrawRoute(route);

    Vector3 startCenter = GetCellCenter(start);
    Vector3 targetCenter = GetCellCenter(target);

    DrawSphere(startCenter, cell_size_ * 0.28f, GREEN);
    DrawSphere(targetCenter, cell_size_ * 0.30f, BLUE);
}


void World3DRenderer::DrawRoute(const LazySequence<Point3D>* route) const {
    if (route == nullptr) {
        return;
    }

    for (int i = 0; i < route->GetLength(); ++i) {
        Vector3 current = GetCellCenter(route->Get(i));
        DrawCube(current, cell_size_ * 0.22f, cell_size_ * 0.22f,
            cell_size_ * 0.22f, GOLD);

        if (i + 1 < route->GetLength()) {
            Vector3 next = GetCellCenter(route->Get(i + 1));
            DrawLine3D(current, next, ORANGE);
        }
    }
}


void World3DRenderer::DrawDrone(const Vector3& position, float angle) const {
    Vector3 bodySize;
    bodySize.x = 0.45f;
    bodySize.y = 0.16f;
    bodySize.z = 0.22f;

    DrawCubeV(position, bodySize, RED);

    Vector3 nose = position;
    nose.x += 0.34f * cosf(angle);
    nose.z += 0.34f * sinf(angle);
    DrawSphere(nose, 0.13f, MAROON);

    Vector3 leftWing = position;
    Vector3 rightWing = position;

    leftWing.x += 0.18f * cosf(angle + 1.5708f);
    leftWing.z += 0.18f * sinf(angle + 1.5708f);
    rightWing.x += 0.18f * cosf(angle - 1.5708f);
    rightWing.z += 0.18f * sinf(angle - 1.5708f);

    DrawCube(leftWing, 0.14f, 0.06f, 0.56f, RED);
    DrawCube(rightWing, 0.14f, 0.06f, 0.56f, RED);
}
