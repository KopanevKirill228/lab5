#include "World3D.h"

#include <stdexcept>


void World3D::CheckDimensions(int width, int height, int depth) const {
    if (width <= 0) {
        throw std::invalid_argument("World3D: width must be positive");
    }

    if (height <= 0) {
        throw std::invalid_argument("World3D: height must be positive");
    }

    if (depth <= 0) {
        throw std::invalid_argument("World3D: depth must be positive");
    }
}


int World3D::GetIndex(const Point3D& point) const {
    return point.GetZ() * width_ * height_
        + point.GetY() * width_
        + point.GetX();
}


void World3D::CheckPointInside(const Point3D& point) const {
    if (!IsInside(point)) {
        throw std::out_of_range("World3D: point is outside the world");
    }
}


void World3D::CopyFrom(const World3D& other) {
    width_ = other.width_;
    height_ = other.height_;
    depth_ = other.depth_;

    int count = width_ * height_ * depth_;
    cells_ = new CellType[count];

    for (int i = 0; i < count; ++i) {
        cells_[i] = other.cells_[i];
    }
}


World3D::World3D()
    : width_(1),
    height_(1),
    depth_(1),
    cells_(new CellType[1]) {
    cells_[0] = CellType::Free;
}


World3D::World3D(int width, int height, int depth)
    : width_(width),
    height_(height),
    depth_(depth),
    cells_(nullptr) {
    CheckDimensions(width, height, depth);

    int count = width_ * height_ * depth_;
    cells_ = new CellType[count];

    for (int i = 0; i < count; ++i) {
        cells_[i] = CellType::Free;
    }
}


World3D::World3D(const World3D& other)
    : width_(0),
    height_(0),
    depth_(0),
    cells_(nullptr) {
    CopyFrom(other);
}


World3D& World3D::operator=(const World3D& other) {
    if (this == &other) {
        return *this;
    }

    int newWidth = other.width_;
    int newHeight = other.height_;
    int newDepth = other.depth_;
    int count = newWidth * newHeight * newDepth;
    CellType* newCells = new CellType[count];

    for (int i = 0; i < count; ++i) {
        newCells[i] = other.cells_[i];
    }

    delete[] cells_;

    width_ = newWidth;
    height_ = newHeight;
    depth_ = newDepth;
    cells_ = newCells;

    return *this;
}


World3D::~World3D() {
    delete[] cells_;
}


int World3D::GetWidth() const {
    return width_;
}


int World3D::GetHeight() const {
    return height_;
}


int World3D::GetDepth() const {
    return depth_;
}


bool World3D::IsInside(const Point3D& point) const {
    return point.GetX() >= 0 && point.GetX() < width_
        && point.GetY() >= 0 && point.GetY() < height_
        && point.GetZ() >= 0 && point.GetZ() < depth_;
}


CellType World3D::GetCell(const Point3D& point) const {
    CheckPointInside(point);

    return cells_[GetIndex(point)];
}


void World3D::SetCell(const Point3D& point, CellType type) {
    CheckPointInside(point);

    cells_[GetIndex(point)] = type;
}


bool World3D::IsFree(const Point3D& point) const {
    return IsInside(point) && GetCell(point) == CellType::Free;
}


void World3D::SetObstacle(const Point3D& point) {
    SetCell(point, CellType::Obstacle);
}


void World3D::ClearCell(const Point3D& point) {
    SetCell(point, CellType::Free);
}
