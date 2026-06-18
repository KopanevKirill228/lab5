#include "AutopilotVisualizer.h"

#include "../autopilot3d/Autopilot3D.h"
#include "../autopilot3d/AutopilotObservationBuilder.h"
#include "../autopilot3d/SphericalProjector.h"

#include "raylib.h"
#include "raymath.h"

#include <cmath>
#include <stdexcept>


AutopilotVisualizer::AutopilotVisualizer()
    : world_(1, 1, 1),
    start_(0, 0, 0),
    target_(0, 0, 0),
    bfs_strategy_(),
    greedy_strategy_(),
    route_(nullptr),
    renderer_(),
    statistics_(),
    scenario_(VisualizationScenario::Normal),
    selected_strategy_(VisualizationStrategy::Bfs),
    selected_world_(VisualizationWorld::TrainingField),
    current_position_(0, 0, 0),
    restored_point_(0, 0, 0),
    observation_(),
    paused_(false),
    arrived_(false),
    stuck_(false),
    replanning_(false),
    scenario_triggered_(false),
    route_replanned_(false),
    show_grid_(true),
    overview_camera_(true),
    show_help_(false),
    scenario_obstacle_count_(0),
    trigger_after_moves_(3),
    current_index_(0),
    segment_time_(0.0f),
    segment_progress_(0.0f),
    seconds_per_step_(0.75f),
    speed_(1.0f),
    replan_time_remaining_(0.0f) {
    StartScenario(VisualizationScenario::Normal);
}


AutopilotVisualizer::~AutopilotVisualizer() {
    delete route_;
}


void AutopilotVisualizer::BuildDemoWorld() {
    if (selected_world_ == VisualizationWorld::Maze) {
        BuildMaze();
    }
    else if (selected_world_ == VisualizationWorld::VerticalLayers) {
        BuildVerticalLayers();
    }
    else if (selected_world_ == VisualizationWorld::DenseObstacles) {
        BuildDenseObstacles();
    }
    else if (selected_world_ == VisualizationWorld::BlockedGoal) {
        BuildBlockedGoal();
    }
    else if (selected_world_ == VisualizationWorld::ObservationField) {
        BuildObservationField();
    }
    else {
        BuildTrainingField();
    }
}


void AutopilotVisualizer::BuildTrainingField() {
    World3D world(8, 6, 3);

    world.SetObstacle(Point3D(2, 1, 0));
    world.SetObstacle(Point3D(2, 2, 0));
    world.SetObstacle(Point3D(2, 3, 0));
    world.SetObstacle(Point3D(4, 3, 0));
    world.SetObstacle(Point3D(4, 3, 1));
    world.SetObstacle(Point3D(5, 1, 0));
    world.SetObstacle(Point3D(5, 2, 0));
    world.SetObstacle(Point3D(6, 4, 1));

    world_ = world;
    start_ = Point3D(0, 0, 0);
    target_ = Point3D(7, 5, 2);
}


void AutopilotVisualizer::BuildMaze() {
    World3D world(9, 7, 2);

    for (int z = 0; z < 2; ++z) {
        for (int y = 0; y < 5; ++y) {
            world.SetObstacle(Point3D(2, y, z));
        }

        for (int y = 2; y < 7; ++y) {
            world.SetObstacle(Point3D(5, y, z));
        }
    }

    world.SetObstacle(Point3D(7, 1, 0));
    world.SetObstacle(Point3D(7, 2, 0));
    world.SetObstacle(Point3D(7, 3, 1));

    world_ = world;
    start_ = Point3D(0, 0, 0);
    target_ = Point3D(8, 6, 1);
}


void AutopilotVisualizer::BuildVerticalLayers() {
    World3D world(8, 6, 3);

    for (int z = 0; z < 2; ++z) {
        for (int y = 0; y < world.GetHeight(); ++y) {
            world.SetObstacle(Point3D(3, y, z));
        }
    }

    world.SetObstacle(Point3D(5, 2, 2));
    world.SetObstacle(Point3D(5, 3, 2));

    world_ = world;
    start_ = Point3D(0, 0, 0);
    target_ = Point3D(7, 5, 2);
}


void AutopilotVisualizer::BuildDenseObstacles() {
    World3D world(9, 7, 3);

    for (int z = 0; z < world.GetDepth(); ++z) {
        for (int y = 0; y < world.GetHeight(); ++y) {
            for (int x = 0; x < world.GetWidth(); ++x) {
                if ((x + y * 2 + z * 3) % 4 == 0) {
                    world.SetObstacle(Point3D(x, y, z));
                }
            }
        }
    }

    for (int x = 0; x < world.GetWidth(); ++x) {
        world.ClearCell(Point3D(x, 0, 0));
    }

    for (int y = 0; y < world.GetHeight(); ++y) {
        world.ClearCell(Point3D(8, y, 0));
    }

    for (int z = 0; z < world.GetDepth(); ++z) {
        world.ClearCell(Point3D(8, 6, z));
    }

    world_ = world;
    start_ = Point3D(0, 0, 0);
    target_ = Point3D(8, 6, 2);
}


void AutopilotVisualizer::BuildBlockedGoal() {
    World3D world(8, 6, 3);
    Point3D target(7, 5, 2);

    world.SetObstacle(Point3D(2, 1, 0));
    world.SetObstacle(Point3D(3, 2, 0));
    world.SetObstacle(Point3D(4, 3, 1));
    world.SetObstacle(Point3D(6, 5, 2));
    world.SetObstacle(Point3D(7, 4, 2));
    world.SetObstacle(Point3D(7, 5, 1));

    world_ = world;
    start_ = Point3D(0, 0, 0);
    target_ = target;
}


void AutopilotVisualizer::BuildObservationField() {
    World3D world(10, 6, 3);

    world.SetObstacle(Point3D(2, 3, 0));
    world.SetObstacle(Point3D(3, 3, 0));
    world.SetObstacle(Point3D(4, 4, 0));
    world.SetObstacle(Point3D(6, 3, 1));
    world.SetObstacle(Point3D(7, 4, 1));
    world.SetObstacle(Point3D(8, 2, 2));

    world_ = world;
    start_ = Point3D(0, 0, 0);
    target_ = Point3D(9, 5, 2);
}


const char* AutopilotVisualizer::GetWorldName() const {
    if (selected_world_ == VisualizationWorld::Maze) {
        return "Maze";
    }

    if (selected_world_ == VisualizationWorld::VerticalLayers) {
        return "Vertical Layers";
    }

    if (selected_world_ == VisualizationWorld::DenseObstacles) {
        return "Dense Obstacles";
    }

    if (selected_world_ == VisualizationWorld::BlockedGoal) {
        return "Blocked Goal";
    }

    if (selected_world_ == VisualizationWorld::ObservationField) {
        return "Observation Field";
    }

    return "Training Field";
}


void AutopilotVisualizer::NextWorld() {
    int nextWorld = static_cast<int>(selected_world_) + 1;

    if (nextWorld > static_cast<int>(VisualizationWorld::ObservationField)) {
        nextWorld = static_cast<int>(VisualizationWorld::TrainingField);
    }

    selected_world_ = static_cast<VisualizationWorld>(nextWorld);
    StartScenario(scenario_);
}


void AutopilotVisualizer::BuildDemoRoute() {
    Autopilot3D autopilot(
        world_,
        start_,
        target_,
        GetSelectedStrategy()
    );
    LazySequence<Point3D>* newRoute = autopilot.BuildRoute();

    delete route_;
    route_ = newRoute;
}


RouteStrategy* AutopilotVisualizer::GetSelectedStrategy() {
    if (selected_strategy_ == VisualizationStrategy::Greedy) {
        return &greedy_strategy_;
    }

    return &bfs_strategy_;
}


void AutopilotVisualizer::SelectStrategy(
    VisualizationStrategy strategy
) {
    if (selected_strategy_ == strategy) {
        return;
    }

    selected_strategy_ = strategy;
    StartScenario(scenario_);
}


void AutopilotVisualizer::StartScenario(VisualizationScenario scenario) {
    scenario_ = scenario;
    BuildDemoWorld();

    delete route_;
    route_ = nullptr;
    current_position_ = start_;
    paused_ = false;
    arrived_ = false;
    stuck_ = false;
    replanning_ = false;
    scenario_triggered_ = false;
    route_replanned_ = false;
    scenario_obstacle_count_ = 0;
    current_index_ = 0;
    segment_time_ = 0.0f;
    segment_progress_ = 0.0f;
    replan_time_remaining_ = 0.0f;

    statistics_.Clear();
    AddStatisticsEvent(AutopilotEventType::Start, start_, "");

    if (scenario_ == VisualizationScenario::Observe) {
        StartObserveScenario();
        return;
    }

    try {
        BuildDemoRoute();
    }
    catch (...) {
        delete route_;
        route_ = nullptr;
        stuck_ = true;
        AddStatisticsEvent(
            AutopilotEventType::Error,
            current_position_,
            "route not found"
        );
    }
}


void AutopilotVisualizer::AddStatisticsEvent(
    AutopilotEventType type,
    const Point3D& position,
    const char* message
) {
    statistics_.AddEvent(AutopilotEvent(type, position, 0.0, message));
}


void AutopilotVisualizer::AddScenarioObstacle(const Point3D& point) {
    if (scenario_obstacle_count_ >= 3) {
        throw std::runtime_error(
            "AutopilotVisualizer: too many scenario obstacles"
        );
    }

    if (!world_.IsInside(point)) {
        throw std::runtime_error(
            "AutopilotVisualizer: scenario obstacle is outside the world"
        );
    }

    if (point.Equals(current_position_)) {
        throw std::runtime_error(
            "AutopilotVisualizer: obstacle cannot appear at drone position"
        );
    }

    world_.SetObstacle(point);
    scenario_obstacles_[scenario_obstacle_count_] = point;
    ++scenario_obstacle_count_;
    AddStatisticsEvent(AutopilotEventType::Obstacle, point, "");
}


void AutopilotVisualizer::ReplaceRouteFromCurrentPosition() {
    Autopilot3D autopilot(
        world_,
        current_position_,
        target_,
        GetSelectedStrategy()
    );
    LazySequence<Point3D>* newRoute = autopilot.BuildRoute();

    delete route_;
    route_ = newRoute;
    newRoute = nullptr;

    current_index_ = 0;
    segment_time_ = 0.0f;
    segment_progress_ = 0.0f;
    route_replanned_ = true;
    replanning_ = true;
    replan_time_remaining_ = 1.0f;
}


void AutopilotVisualizer::StartDynamicReplan() {
    int obstacleIndex = current_index_ + 2;

    if (route_ == nullptr || obstacleIndex >= route_->GetLength()) {
        throw std::runtime_error(
            "AutopilotVisualizer: no remaining route for dynamic obstacle"
        );
    }

    AddScenarioObstacle(route_->Get(obstacleIndex));
    AddStatisticsEvent(AutopilotEventType::Replan, current_position_, "");

    try {
        ReplaceRouteFromCurrentPosition();
    }
    catch (...) {
        delete route_;
        route_ = nullptr;
        current_index_ = 0;
        segment_time_ = 0.0f;
        segment_progress_ = 0.0f;
        replanning_ = false;
        stuck_ = true;
        AddStatisticsEvent(
            AutopilotEventType::Error,
            current_position_,
            "route not found"
        );
    }
}


void AutopilotVisualizer::StartStuckReplan() {
    Point3D targetNeighbors[3] = {
        Point3D(target_.GetX() - 1, target_.GetY(), target_.GetZ()),
        Point3D(target_.GetX(), target_.GetY() - 1, target_.GetZ()),
        Point3D(target_.GetX(), target_.GetY(), target_.GetZ() - 1)
    };

    for (int i = 0; i < 3; ++i) {
        AddScenarioObstacle(targetNeighbors[i]);
    }

    AddStatisticsEvent(AutopilotEventType::Replan, current_position_, "");

    try {
        ReplaceRouteFromCurrentPosition();
    }
    catch (...) {
        delete route_;
        route_ = nullptr;
        current_index_ = 0;
        segment_time_ = 0.0f;
        segment_progress_ = 0.0f;
        replanning_ = false;
        stuck_ = true;
        AddStatisticsEvent(
            AutopilotEventType::Error,
            current_position_,
            "route not found"
        );
    }
}


void AutopilotVisualizer::StartObserveScenario() {
    const int azimuth = 0;
    const int elevation = 0;
    const int distance = 5;

    current_position_ = start_;

    AutopilotEvent observeEvent(
        AutopilotEventType::Observe,
        Point3D(azimuth, elevation, distance),
        static_cast<double>(distance),
        ""
    );

    observation_ = AutopilotObservationBuilder::BuildObservation(
        current_position_,
        observeEvent
    );

    SphericalProjector projector;
    restored_point_ = projector.RestorePoint(observation_);
    statistics_.AddEvent(observeEvent);

    delete route_;
    route_ = nullptr;
    current_index_ = 0;
    segment_time_ = 0.0f;
    segment_progress_ = 0.0f;
}


void AutopilotVisualizer::TryStartScenarioEvent() {
    if (scenario_triggered_
        || statistics_.GetMoveEvents() < trigger_after_moves_) {
        return;
    }

    scenario_triggered_ = true;

    if (scenario_ == VisualizationScenario::DynamicObstacle) {
        StartDynamicReplan();
    }
    else if (scenario_ == VisualizationScenario::Stuck) {
        StartStuckReplan();
    }
}


void AutopilotVisualizer::CompleteStep() {
    if (route_ == nullptr || current_index_ + 1 >= route_->GetLength()) {
        return;
    }

    ++current_index_;
    current_position_ = route_->Get(current_index_);
    segment_time_ = 0.0f;
    segment_progress_ = 0.0f;
    AddStatisticsEvent(AutopilotEventType::Move, current_position_, "");

    if (current_position_.Equals(target_)
        || current_index_ + 1 >= route_->GetLength()) {
        arrived_ = true;
        segment_progress_ = 1.0f;
        AddStatisticsEvent(AutopilotEventType::Arrived, target_, "");
        return;
    }

    TryStartScenarioEvent();
}


Vector3 AutopilotVisualizer::InterpolateCurrentPosition() const {
    if (route_ == nullptr || route_->GetLength() == 0) {
        return renderer_.GetCellCenter(current_position_);
    }

    if (arrived_ || current_index_ + 1 >= route_->GetLength()) {
        return renderer_.GetCellCenter(route_->Get(route_->GetLength() - 1));
    }

    Vector3 first = renderer_.GetCellCenter(route_->Get(current_index_));
    Vector3 second = renderer_.GetCellCenter(route_->Get(current_index_ + 1));

    return Vector3Lerp(first, second, segment_progress_);
}


float AutopilotVisualizer::GetCurrentAngle() const {
    if (route_ == nullptr || route_->GetLength() < 2) {
        return 0.0f;
    }

    int fromIndex = current_index_;
    int toIndex = current_index_ + 1;

    if (toIndex >= route_->GetLength()) {
        fromIndex = route_->GetLength() - 2;
        toIndex = route_->GetLength() - 1;
    }

    Vector3 first = renderer_.GetCellCenter(route_->Get(fromIndex));
    Vector3 second = renderer_.GetCellCenter(route_->Get(toIndex));

    return atan2f(second.z - first.z, second.x - first.x);
}


void AutopilotVisualizer::Advance(float deltaTime) {
    if (paused_
        || arrived_
        || stuck_
        || scenario_ == VisualizationScenario::Observe) {
        return;
    }

    if (replanning_) {
        replan_time_remaining_ -= deltaTime;

        if (replan_time_remaining_ <= 0.0f) {
            replan_time_remaining_ = 0.0f;
            replanning_ = false;
        }

        return;
    }

    if (route_ == nullptr || route_->GetLength() <= 1) {
        return;
    }

    segment_time_ += deltaTime * speed_;
    segment_progress_ = segment_time_ / seconds_per_step_;

    while (segment_progress_ >= 1.0f
        && !arrived_
        && !stuck_
        && !replanning_) {
        CompleteStep();
    }
}


void AutopilotVisualizer::Restart() {
    StartScenario(scenario_);
}


void AutopilotVisualizer::NextStep() {
    if (!paused_
        || route_ == nullptr
        || arrived_
        || stuck_
        || replanning_) {
        return;
    }

    CompleteStep();
}


void AutopilotVisualizer::IncreaseSpeed() {
    if (speed_ < 4.0f) {
        speed_ += 0.25f;
    }
}


void AutopilotVisualizer::DecreaseSpeed() {
    if (speed_ > 0.25f) {
        speed_ -= 0.25f;
    }
}


void AutopilotVisualizer::UpdateCamera(
    Camera3D& camera,
    const Vector3& dronePosition
) const {
    if (overview_camera_) {
        float worldWidth = static_cast<float>(world_.GetWidth());
        float worldHeight = static_cast<float>(world_.GetHeight());
        float worldDepth = static_cast<float>(world_.GetDepth());
        float worldSize = worldWidth;

        if (worldHeight > worldSize) {
            worldSize = worldHeight;
        }

        if (worldDepth > worldSize) {
            worldSize = worldDepth;
        }

        camera.target.x = (worldWidth - 1.0f) * 0.5f - worldSize * 0.10f;
        camera.target.y = (worldDepth - 1.0f) * 0.5f;
        camera.target.z = (worldHeight - 1.0f) * 0.5f + worldSize * 0.10f;

        camera.position.x = camera.target.x + worldSize * 1.65f;
        camera.position.y = camera.target.y + worldSize * 1.25f;
        camera.position.z = camera.target.z + worldSize * 1.65f;
    }
    else {
        float angle = GetCurrentAngle();
        float followDistance = 10.0f;

        camera.target = dronePosition;
        camera.target.y += 0.35f;
        camera.position.x = dronePosition.x - followDistance * cosf(angle);
        camera.position.y = dronePosition.y + 6.5f;
        camera.position.z = dronePosition.z - followDistance * sinf(angle);
    }

    camera.up = Vector3{ 0.0f, 1.0f, 0.0f };
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;
}


void AutopilotVisualizer::DrawOverlay() const {
    if (show_help_) {
        DrawHelpOverlay();
        return;
    }

    const char* status = "MOVING";
    const char* scenarioName = "Normal";
    const char* strategyName = "BFS";

    if (selected_strategy_ == VisualizationStrategy::Greedy) {
        strategyName = "Greedy";
    }

    if (scenario_ == VisualizationScenario::DynamicObstacle) {
        scenarioName = "Dynamic obstacle + REPLAN";
    }
    else if (scenario_ == VisualizationScenario::Stuck) {
        scenarioName = "STUCK";
    }
    else if (scenario_ == VisualizationScenario::Observe) {
        scenarioName = "OBSERVE";
    }

    if (scenario_ == VisualizationScenario::Observe) {
        status = "OBSERVE - RESTORED POINT";
    }
    else if (stuck_) {
        status = "STUCK - ROUTE NOT FOUND";
    }
    else if (replanning_) {
        status = "REPLAN";
    }
    else if (arrived_) {
        status = "ARRIVED";
    }
    else if (paused_) {
        status = "PAUSED";
    }

    int routeLength = 0;

    if (route_ != nullptr) {
        routeLength = route_->GetLength();
    }

    const char* cameraMode = "overview";

    if (!overview_camera_) {
        cameraMode = "follow";
    }

    const char* arrivedText = "no";

    if (statistics_.IsArrived()) {
        arrivedText = "yes";
    }

    int overlayHeight = 241;

    if (scenario_ == VisualizationScenario::Observe) {
        overlayHeight = 263;
    }

    DrawRectangle(12, 12, 430, overlayHeight, Fade(BLACK, 0.48f));
    DrawRectangleLines(12, 12, 430, overlayHeight, Fade(RAYWHITE, 0.18f));

    DrawText("LAB5 3D Autopilot", 24, 24, 19, RAYWHITE);
    DrawText(TextFormat("scenario: %s", scenarioName), 24, 50, 15, RAYWHITE);
    DrawText(TextFormat("world: %s", GetWorldName()), 24, 71, 15, RAYWHITE);
    DrawText(TextFormat("strategy: %s", strategyName), 24, 92, 15, RAYWHITE);
    DrawText(TextFormat("camera: %s", cameraMode), 225, 92, 15, RAYWHITE);
    DrawText(TextFormat("status: %s", status), 24, 113, 15, RAYWHITE);
    DrawText(
        TextFormat("route: %d / %d", current_index_, routeLength),
        24, 134, 15, RAYWHITE
    );
    DrawText(TextFormat("speed: %.2fx", speed_), 225, 134, 15, RAYWHITE);
    DrawText(
        TextFormat(
            "moves %d   replans %d",
            statistics_.GetMoveEvents(),
            statistics_.GetReplanEvents()
        ),
        24, 155, 15, RAYWHITE
    );
    DrawText(
        TextFormat(
            "obstacles %d   arrived %s",
            statistics_.GetObstacleEvents(),
            arrivedText
        ),
        24, 176, 15, RAYWHITE
    );

    int helpY = 209;

    if (scenario_ == VisualizationScenario::Observe) {
        DrawText(
            TextFormat(
                "observe %d / %d deg   distance %d   point (%d,%d,%d)",
                observation_.GetAzimuthDegrees(),
                observation_.GetElevationDegrees(),
                observation_.GetDistance(),
                restored_point_.GetX(),
                restored_point_.GetY(),
                restored_point_.GetZ()
            ),
            24, 197, 13, Color{ 125, 240, 230, 255 }
        );
        helpY = 231;
    }

    DrawText("H help", 24, helpY, 14, Fade(RAYWHITE, 0.78f));

}


void AutopilotVisualizer::DrawHelpOverlay() const {
    int panelX = 12;
    int panelY = 12;

    DrawRectangle(panelX, panelY, 360, 307, Fade(BLACK, 0.52f));
    DrawRectangleLines(
        panelX,
        panelY,
        360,
        307,
        Fade(RAYWHITE, 0.20f)
    );

    DrawText("CONTROLS", panelX + 16, panelY + 14, 18, RAYWHITE);
    DrawText("1  Normal", panelX + 16, panelY + 44, 14, RAYWHITE);
    DrawText("2  Dynamic + REPLAN", panelX + 16, panelY + 65, 14, RAYWHITE);
    DrawText("3  STUCK", panelX + 16, panelY + 86, 14, RAYWHITE);
    DrawText("4  OBSERVE", panelX + 16, panelY + 107, 14, RAYWHITE);
    DrawText("B  BFS", panelX + 16, panelY + 136, 14, RAYWHITE);
    DrawText("Y  Greedy", panelX + 150, panelY + 136, 14, RAYWHITE);
    DrawText("SPACE  pause / resume", panelX + 16, panelY + 165, 14, RAYWHITE);
    DrawText("R  restart", panelX + 16, panelY + 186, 14, RAYWHITE);
    DrawText("N  next step", panelX + 150, panelY + 186, 14, RAYWHITE);
    DrawText("G  grid", panelX + 16, panelY + 207, 14, RAYWHITE);
    DrawText("C  camera", panelX + 150, panelY + 207, 14, RAYWHITE);
    DrawText("M  next world", panelX + 16, panelY + 228, 14, RAYWHITE);
    DrawText("+ / -  speed", panelX + 150, panelY + 228, 14, RAYWHITE);
    DrawText("ESC  exit", panelX + 16, panelY + 249, 14, RAYWHITE);
    DrawText("H  close help", panelX + 16, panelY + 278, 14,
        Fade(RAYWHITE, 0.78f));
}


void AutopilotVisualizer::Run() {
    InitWindow(1280, 720, "LAB5 3D Autopilot");
    SetTargetFPS(60);

    Camera3D camera;
    Vector3 dronePosition = InterpolateCurrentPosition();
    UpdateCamera(camera, dronePosition);

    while (!WindowShouldClose()) {
        if (IsKeyPressed(KEY_SPACE)) {
            if (!arrived_ && !stuck_ && !replanning_) {
                paused_ = !paused_;
            }
        }

        if (IsKeyPressed(KEY_ONE)) {
            StartScenario(VisualizationScenario::Normal);
        }

        if (IsKeyPressed(KEY_TWO)) {
            StartScenario(VisualizationScenario::DynamicObstacle);
        }

        if (IsKeyPressed(KEY_THREE)) {
            StartScenario(VisualizationScenario::Stuck);
        }

        if (IsKeyPressed(KEY_FOUR)) {
            StartScenario(VisualizationScenario::Observe);
        }

        if (IsKeyPressed(KEY_B)) {
            SelectStrategy(VisualizationStrategy::Bfs);
        }

        if (IsKeyPressed(KEY_Y)) {
            SelectStrategy(VisualizationStrategy::Greedy);
        }

        if (IsKeyPressed(KEY_R)) {
            Restart();
        }

        if (IsKeyPressed(KEY_N)) {
            NextStep();
        }

        if (IsKeyPressed(KEY_G)) {
            show_grid_ = !show_grid_;
        }

        if (IsKeyPressed(KEY_C)) {
            overview_camera_ = !overview_camera_;
        }

        if (IsKeyPressed(KEY_H)) {
            show_help_ = !show_help_;
        }

        if (IsKeyPressed(KEY_M)) {
            NextWorld();
        }

        if (IsKeyPressed(KEY_EQUAL)
            || IsKeyPressed(KEY_KP_ADD)
            || IsKeyPressed(KEY_KP_MULTIPLY)) {
            IncreaseSpeed();
        }

        if (IsKeyPressed(KEY_MINUS) || IsKeyPressed(KEY_KP_SUBTRACT)) {
            DecreaseSpeed();
        }

        Advance(GetFrameTime());

        dronePosition = InterpolateCurrentPosition();
        UpdateCamera(camera, dronePosition);

        BeginDrawing();
        ClearBackground(Color{ 32, 36, 42, 255 });

        BeginMode3D(camera);
        Color routeColor = GOLD;

        if (route_replanned_) {
            routeColor = SKYBLUE;
        }

        if (replanning_ && static_cast<int>(GetTime() * 6.0) % 2 == 0) {
            routeColor = RAYWHITE;
        }

        renderer_.DrawWorld(
            world_,
            start_,
            target_,
            route_,
            show_grid_,
            routeColor
        );

        for (int i = 0; i < scenario_obstacle_count_; ++i) {
            renderer_.DrawObstacleMarker(scenario_obstacles_[i], RED);
        }

        if (scenario_ == VisualizationScenario::Observe) {
            renderer_.DrawObservation(current_position_, restored_point_);
        }

        Color droneColor = RED;

        if (stuck_) {
            droneColor = MAROON;
        }

        renderer_.DrawDrone(dronePosition, GetCurrentAngle(), droneColor);
        EndMode3D();

        DrawOverlay();

        EndDrawing();
    }

    CloseWindow();
}
