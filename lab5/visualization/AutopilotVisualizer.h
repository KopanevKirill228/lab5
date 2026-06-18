#pragma once

#include "World3DRenderer.h"

#include "../autopilot3d/BfsRouteStrategy.h"
#include "../autopilot3d/GreedyRouteStrategy.h"
#include "../autopilot3d/RouteStrategy.h"
#include "../autopilot3d/SphericalObservation.h"
#include "../autopilot3d/AutopilotStatistics.h"
#include "../autopilot3d/Point3D.h"
#include "../autopilot3d/World3D.h"
#include "../common/lazy/LazySequence.h"

#include "raylib.h"


enum class VisualizationScenario {
    Normal,
    DynamicObstacle,
    Stuck,
    Observe
};


enum class VisualizationStrategy {
    Bfs,
    Greedy
};


enum class VisualizationWorld {
    TrainingField,
    Maze,
    VerticalLayers,
    DenseObstacles,
    BlockedGoal,
    ObservationField
};


enum class ObservePhase {
    None,
    Flying,
    Scanning,
    RayVisible,
    RestoredPoint
};


class AutopilotVisualizer {
private:
    World3D world_;
    Point3D start_;
    Point3D target_;
    BfsRouteStrategy bfs_strategy_;
    GreedyRouteStrategy greedy_strategy_;
    LazySequence<Point3D>* route_;
    World3DRenderer renderer_;
    AutopilotStatistics statistics_;
    VisualizationScenario scenario_;
    VisualizationStrategy selected_strategy_;
    VisualizationWorld selected_world_;
    Point3D current_position_;
    Point3D observation_point_;
    Point3D restored_point_;
    Point3D scenario_obstacles_[3];
    SphericalObservation observation_;
    ObservePhase observe_phase_;

    bool paused_;
    bool arrived_;
    bool stuck_;
    bool replanning_;
    bool scenario_triggered_;
    bool route_replanned_;
    bool show_grid_;
    bool overview_camera_;
    bool show_help_;

    int scenario_obstacle_count_;
    int trigger_after_moves_;
    int current_index_;
    float segment_time_;
    float segment_progress_;
    float seconds_per_step_;
    float speed_;
    float replan_time_remaining_;
    float observe_phase_time_;

    void BuildDemoWorld();
    void BuildTrainingField();
    void BuildMaze();
    void BuildVerticalLayers();
    void BuildDenseObstacles();
    void BuildBlockedGoal();
    void BuildObservationField();
    void BuildDemoRoute();
    const char* GetWorldName() const;
    void NextWorld();
    RouteStrategy* GetSelectedStrategy();
    void SelectStrategy(VisualizationStrategy strategy);
    void StartScenario(VisualizationScenario scenario);
    void AddStatisticsEvent(
        AutopilotEventType type,
        const Point3D& position,
        const char* message
    );
    void CompleteStep();
    void TryStartScenarioEvent();
    void StartDynamicReplan();
    void StartStuckReplan();
    void StartObserveScenario();
    void BeginObservationScanning();
    void AdvanceObservePhase(float deltaTime);
    void NextObservePhase();
    void ReplaceRouteFromCurrentPosition();
    void AddScenarioObstacle(const Point3D& point);
    Vector3 InterpolateCurrentPosition() const;
    float GetCurrentAngle() const;
    void Advance(float deltaTime);
    void Restart();
    void NextStep();
    void IncreaseSpeed();
    void DecreaseSpeed();
    void DrawOverlay() const;
    void DrawHelpOverlay() const;
    void UpdateCamera(Camera3D& camera, const Vector3& dronePosition) const;

public:
    AutopilotVisualizer();
    ~AutopilotVisualizer();

    void Run();
};
