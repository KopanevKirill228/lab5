#pragma once

#include "CellType.h"
#include "Point3D.h"


class World3D {
private:
    int width_;
    int height_;
    int depth_;
    CellType* cells_;

    void CheckDimensions(int width, int height, int depth) const;
    int GetIndex(const Point3D& point) const;
    void CheckPointInside(const Point3D& point) const;
    void CopyFrom(const World3D& other);

public:
    World3D();
    World3D(int width, int height, int depth);
    World3D(const World3D& other);
    World3D& operator=(const World3D& other);
    ~World3D();

    int GetWidth() const;
    int GetHeight() const;
    int GetDepth() const;

    bool IsInside(const Point3D& point) const;
    CellType GetCell(const Point3D& point) const;
    void SetCell(const Point3D& point, CellType type);

    bool IsFree(const Point3D& point) const;
    void SetObstacle(const Point3D& point);
    void ClearCell(const Point3D& point);
};
