#include "Point3D.h"


Point3D::Point3D()
    : x_(0),
    y_(0),
    z_(0) {
}


Point3D::Point3D(int x, int y, int z)
    : x_(x),
    y_(y),
    z_(z) {
}


int Point3D::GetX() const {
    return x_;
}


int Point3D::GetY() const {
    return y_;
}


int Point3D::GetZ() const {
    return z_;
}


void Point3D::SetX(int x) {
    x_ = x;
}


void Point3D::SetY(int y) {
    y_ = y;
}


void Point3D::SetZ(int z) {
    z_ = z;
}


bool Point3D::Equals(const Point3D& other) const {
    return x_ == other.x_ && y_ == other.y_ && z_ == other.z_;
}


int Point3D::GetManhattanDistanceTo(const Point3D& other) const {
    int dx = x_ - other.x_;
    int dy = y_ - other.y_;
    int dz = z_ - other.z_;

    if (dx < 0) {
        dx = -dx;
    }

    if (dy < 0) {
        dy = -dy;
    }

    if (dz < 0) {
        dz = -dz;
    }

    return dx + dy + dz;
}
