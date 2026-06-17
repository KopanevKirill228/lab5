#include "AutopilotStatistics.h"


AutopilotStatistics::AutopilotStatistics()
    : total_events_(0),
    move_events_(0),
    observe_events_(0),
    obstacle_events_(0),
    replan_events_(0),
    error_events_(0),
    is_arrived_(false),
    has_position_(false),
    previous_position_(),
    max_height_(0),
    route_length_(0) {
}


void AutopilotStatistics::AddPosition(const Point3D& position) {
    if (has_position_) {
        route_length_ += previous_position_.GetManhattanDistanceTo(position);

        if (position.GetZ() > max_height_) {
            max_height_ = position.GetZ();
        }
    }
    else {
        max_height_ = position.GetZ();
        has_position_ = true;
    }

    previous_position_ = position;
}


void AutopilotStatistics::AddEvent(const AutopilotEvent& event) {
    ++total_events_;

    if (event.type == AutopilotEventType::Start) {
        AddPosition(event.position);
    }
    else if (event.type == AutopilotEventType::Move) {
        ++move_events_;
        AddPosition(event.position);
    }
    else if (event.type == AutopilotEventType::Observe) {
        ++observe_events_;
    }
    else if (event.type == AutopilotEventType::Obstacle) {
        ++obstacle_events_;
    }
    else if (event.type == AutopilotEventType::Replan) {
        ++replan_events_;
    }
    else if (event.type == AutopilotEventType::Arrived) {
        is_arrived_ = true;
        AddPosition(event.position);
    }
    else if (event.type == AutopilotEventType::Error) {
        ++error_events_;
    }
}


void AutopilotStatistics::Clear() {
    total_events_ = 0;
    move_events_ = 0;
    observe_events_ = 0;
    obstacle_events_ = 0;
    replan_events_ = 0;
    error_events_ = 0;

    is_arrived_ = false;
    has_position_ = false;
    previous_position_ = Point3D();
    max_height_ = 0;
    route_length_ = 0;
}


int AutopilotStatistics::GetTotalEvents() const {
    return total_events_;
}


int AutopilotStatistics::GetMoveEvents() const {
    return move_events_;
}


int AutopilotStatistics::GetObserveEvents() const {
    return observe_events_;
}


int AutopilotStatistics::GetObstacleEvents() const {
    return obstacle_events_;
}


int AutopilotStatistics::GetReplanEvents() const {
    return replan_events_;
}


int AutopilotStatistics::GetErrorEvents() const {
    return error_events_;
}


bool AutopilotStatistics::IsArrived() const {
    return is_arrived_;
}


int AutopilotStatistics::GetMaxHeight() const {
    return max_height_;
}


int AutopilotStatistics::GetRouteLength() const {
    return route_length_;
}
