#pragma once

#include "AutopilotEvent.h"


class AutopilotStatistics {
private:
    int total_events_;
    int move_events_;
    int observe_events_;
    int obstacle_events_;
    int replan_events_;
    int error_events_;

    bool is_arrived_;
    bool has_position_;
    Point3D previous_position_;

    int max_height_;
    int route_length_;

    void AddPosition(const Point3D& position);

public:
    AutopilotStatistics();

    void AddEvent(const AutopilotEvent& event);
    void Clear();

    int GetTotalEvents() const;
    int GetMoveEvents() const;
    int GetObserveEvents() const;
    int GetObstacleEvents() const;
    int GetReplanEvents() const;
    int GetErrorEvents() const;
    bool IsArrived() const;
    int GetMaxHeight() const;
    int GetRouteLength() const;
};
