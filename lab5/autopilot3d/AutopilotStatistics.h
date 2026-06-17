#pragma once

#include "AutopilotEvent.h"


class AutopilotStatistics {
private:
    int total_events_;
    int start_events_;
    int move_events_;
    int obstacle_events_;
    int observe_events_;
    int rebuild_events_;
    int finish_events_;
    int error_events_;
    int unknown_events_;

    Point3D previous_position_;
    bool has_previous_position_;
    int total_distance_;

    void AddMoveDistance(const Point3D& position);

public:
    AutopilotStatistics();

    void AddEvent(const AutopilotEvent& event);
    void Clear();

    int GetTotalEvents() const;
    int GetStartEvents() const;
    int GetMoveEvents() const;
    int GetObstacleEvents() const;
    int GetObserveEvents() const;
    int GetRebuildEvents() const;
    int GetFinishEvents() const;
    int GetErrorEvents() const;
    int GetUnknownEvents() const;
    int GetTotalDistance() const;
};
