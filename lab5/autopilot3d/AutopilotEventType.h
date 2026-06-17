#pragma once


enum class AutopilotEventType {
    Start,
    Move,
    Obstacle,
    Observe,
    Rebuild,
    Finish,
    Error,
    Unknown
};
