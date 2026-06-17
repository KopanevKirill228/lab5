#include "AutopilotVisualizer.h"

#include "../autopilot3d/Autopilot3D.h"

#include "raylib.h"
#include "raymath.h"

#include <cmath>
#include <stdexcept>


AutopilotVisualizer::AutopilotVisualizer()
    : world_(1, 1, 1),
    start_(0, 0, 0),
    target_(0, 0, 0),
    strategy_(),
    route_(nullptr),
    renderer_(),
    paused_(false),
    arrived_(false),
    show_grid_(true),
    overview_camera_(true),
    current_index_(0),
    segment_time_(0.0f),
    segment_progress_(0.0f),
    seconds_per_step_(0.75f),
    speed_(1.0f) {
    BuildDemoWorld();
    BuildDemoRoute();
}


AutopilotVisualizer::~AutopilotVisualizer() {
    delete route_;
}


void AutopilotVisualizer::BuildDemoWorld() {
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


void AutopilotVisualizer::BuildDemoRoute() {
    Autopilot3D autopilot(world_, start_, target_, &strategy_);
    LazySequence<Point3D>* newRoute = autopilot.BuildRoute();

    delete route_;
    route_ = newRoute;
}


Vector3 AutopilotVisualizer::InterpolateCurrentPosition() const {
    if (route_ == nullptr || route_->GetLength() == 0) {
        return renderer_.GetCellCenter(start_);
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
    if (paused_ || arrived_ || route_ == nullptr || route_->GetLength() <= 1) {
        return;
    }

    segment_time_ += deltaTime * speed_;
    segment_progress_ = segment_time_ / seconds_per_step_;

    while (segment_progress_ >= 1.0f && !arrived_) {
        ++current_index_;
        segment_time_ -= seconds_per_step_;
        segment_progress_ = segment_time_ / seconds_per_step_;

        if (current_index_ + 1 >= route_->GetLength()) {
            arrived_ = true;
            segment_progress_ = 1.0f;
        }
    }
}


void AutopilotVisualizer::Restart() {
    current_index_ = 0;
    segment_time_ = 0.0f;
    segment_progress_ = 0.0f;
    arrived_ = false;
    paused_ = false;
}


void AutopilotVisualizer::NextStep() {
    if (route_ == nullptr || arrived_) {
        return;
    }

    if (current_index_ + 1 < route_->GetLength()) {
        ++current_index_;
        segment_time_ = 0.0f;
        segment_progress_ = 0.0f;
    }

    if (current_index_ + 1 >= route_->GetLength()) {
        arrived_ = true;
        segment_progress_ = 1.0f;
    }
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

        camera.target.x = (worldWidth - 1.0f) * 0.5f;
        camera.target.y = (worldDepth - 1.0f) * 0.5f;
        camera.target.z = (worldHeight - 1.0f) * 0.5f;

        camera.position.x = camera.target.x + worldSize * 1.65f;
        camera.position.y = camera.target.y + worldSize * 1.25f;
        camera.position.z = camera.target.z + worldSize * 1.65f;
    }
    else {
        float angle = GetCurrentAngle();
        float followDistance = 9.0f;

        camera.target = dronePosition;
        camera.target.y += 0.35f;
        camera.position.x = dronePosition.x - followDistance * cosf(angle);
        camera.position.y = dronePosition.y + 6.0f;
        camera.position.z = dronePosition.z - followDistance * sinf(angle);
    }

    camera.up = Vector3{ 0.0f, 1.0f, 0.0f };
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;
}


void AutopilotVisualizer::DrawOverlay() const {
    const char* status = "MOVING";

    if (arrived_) {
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

    DrawRectangle(10, 10, 570, 242, Fade(BLACK, 0.60f));
    DrawText("LAB5 3D Autopilot", 22, 22, 20, RAYWHITE);
    DrawText("scenario: Normal", 22, 50, 16, RAYWHITE);
    DrawText("strategy: BFS", 22, 72, 16, RAYWHITE);
    DrawText(TextFormat("camera: %s", cameraMode), 22, 94, 16, RAYWHITE);
    DrawText(TextFormat("route index: %d", current_index_), 22, 116, 16, RAYWHITE);
    DrawText(TextFormat("route length: %d", routeLength), 22, 138, 16, RAYWHITE);
    DrawText(TextFormat("speed: %.2fx", speed_), 22, 160, 16, RAYWHITE);
    DrawText(TextFormat("status: %s", status), 22, 182, 16, RAYWHITE);
    DrawText("SPACE pause | R restart | N next | G grid | C camera",
        22, 204, 14, RAYWHITE);
    DrawText("+/= faster | - slower | ESC exit", 22, 226, 14, RAYWHITE);
}


void AutopilotVisualizer::Run() {
    InitWindow(1280, 720, "LAB5 3D Autopilot");
    SetTargetFPS(60);

    Camera3D camera;
    Vector3 dronePosition = InterpolateCurrentPosition();
    UpdateCamera(camera, dronePosition);

    while (!WindowShouldClose()) {
        if (IsKeyPressed(KEY_SPACE)) {
            paused_ = !paused_;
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
        renderer_.DrawWorld(world_, start_, target_, route_, show_grid_);
        renderer_.DrawDrone(dronePosition, GetCurrentAngle());
        EndMode3D();

        DrawOverlay();

        EndDrawing();
    }

    CloseWindow();
}
