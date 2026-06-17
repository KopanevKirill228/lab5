#pragma once

#include "World3DRenderer.h"

#include "../autopilot3d/BfsRouteStrategy.h"
#include "../autopilot3d/Point3D.h"
#include "../autopilot3d/World3D.h"
#include "../common/lazy/LazySequence.h"

#include "raylib.h"


class AutopilotVisualizer {
private:
    World3D world_;
    Point3D start_;
    Point3D target_;
    BfsRouteStrategy strategy_;
    LazySequence<Point3D>* route_;
    World3DRenderer renderer_;

    bool paused_;
    bool arrived_;
    bool show_grid_;
    bool overview_camera_;

    int current_index_;
    float segment_time_;
    float segment_progress_;
    float seconds_per_step_;
    float speed_;

    void BuildDemoWorld();
    void BuildDemoRoute();
    Vector3 InterpolateCurrentPosition() const;
    float GetCurrentAngle() const;
    void Advance(float deltaTime);
    void Restart();
    void NextStep();
    void IncreaseSpeed();
    void DecreaseSpeed();
    void DrawOverlay() const;
    void UpdateCamera(Camera3D& camera, const Vector3& dronePosition) const;

public:
    AutopilotVisualizer();
    ~AutopilotVisualizer();

    void Run();
};
