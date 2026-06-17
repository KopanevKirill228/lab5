#pragma once


enum class AutopilotEventType {
    Start,
    Move,
    Observe,
    Obstacle,
    Replan,
    Arrived,
    Error,
    End,
    Unknown
};
