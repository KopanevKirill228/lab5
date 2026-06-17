#include "AutopilotStatistics.h"


AutopilotStatistics::AutopilotStatistics()
    : total_events_(0),
    start_events_(0),
    move_events_(0),
    obstacle_events_(0),
    observe_events_(0),
    rebuild_events_(0),
    finish_events_(0),
    error_events_(0),
    unknown_events_(0),
    previous_position_(),
    has_previous_position_(false),
    total_distance_(0) {
}


void AutopilotStatistics::AddMoveDistance(const Point3D& position) {
    if (has_previous_position_) {
        total_distance_ += previous_position_.GetManhattanDistanceTo(position);
    }

    previous_position_ = position;
    has_previous_position_ = true;
}


void AutopilotStatistics::AddEvent(const AutopilotEvent& event) {
    ++total_events_;

    if (event.type == AutopilotEventType::Start) {
        ++start_events_;
        previous_position_ = event.position;
        has_previous_position_ = true;
    }
    else if (event.type == AutopilotEventType::Move) {
        ++move_events_;
        AddMoveDistance(event.position);
    }
    else if (event.type == AutopilotEventType::Obstacle) {
        ++obstacle_events_;
    }
    else if (event.type == AutopilotEventType::Observe) {
        ++observe_events_;
    }
    else if (event.type == AutopilotEventType::Rebuild) {
        ++rebuild_events_;
    }
    else if (event.type == AutopilotEventType::Finish) {
        ++finish_events_;
        AddMoveDistance(event.position);
    }
    else if (event.type == AutopilotEventType::Error) {
        ++error_events_;
    }
    else {
        ++unknown_events_;
    }
}


void AutopilotStatistics::Clear() {
    total_events_ = 0;
    start_events_ = 0;
    move_events_ = 0;
    obstacle_events_ = 0;
    observe_events_ = 0;
    rebuild_events_ = 0;
    finish_events_ = 0;
    error_events_ = 0;
    unknown_events_ = 0;

    previous_position_ = Point3D();
    has_previous_position_ = false;
    total_distance_ = 0;
}


int AutopilotStatistics::GetTotalEvents() const {
    return total_events_;
}


int AutopilotStatistics::GetStartEvents() const {
    return start_events_;
}


int AutopilotStatistics::GetMoveEvents() const {
    return move_events_;
}


int AutopilotStatistics::GetObstacleEvents() const {
    return obstacle_events_;
}


int AutopilotStatistics::GetObserveEvents() const {
    return observe_events_;
}


int AutopilotStatistics::GetRebuildEvents() const {
    return rebuild_events_;
}


int AutopilotStatistics::GetFinishEvents() const {
    return finish_events_;
}


int AutopilotStatistics::GetErrorEvents() const {
    return error_events_;
}


int AutopilotStatistics::GetUnknownEvents() const {
    return unknown_events_;
}


int AutopilotStatistics::GetTotalDistance() const {
    return total_distance_;
}
