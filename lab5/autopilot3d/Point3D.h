#pragma once


class Point3D {
private:
    int x_;
    int y_;
    int z_;

public:
    Point3D();
    Point3D(int x, int y, int z);

    int GetX() const;
    int GetY() const;
    int GetZ() const;

    void SetX(int x);
    void SetY(int y);
    void SetZ(int z);

    bool Equals(const Point3D& other) const;
    int GetManhattanDistanceTo(const Point3D& other) const;
};
