#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

#include "autopilot3d/Autopilot3D.h"
#include "autopilot3d/AutopilotEvent.h"
#include "autopilot3d/AutopilotEventParser.h"
#include "autopilot3d/AutopilotEventReadOnlyStream.h"
#include "autopilot3d/AutopilotEventType.h"
#include "autopilot3d/AutopilotObservationBuilder.h"
#include "autopilot3d/AutopilotStatistics.h"
#include "autopilot3d/BfsRouteStrategy.h"
#include "autopilot3d/CellType.h"
#include "autopilot3d/GreedyRouteStrategy.h"
#include "autopilot3d/Point3D.h"
#include "autopilot3d/SphericalObservation.h"
#include "autopilot3d/SphericalProjector.h"
#include "autopilot3d/World3D.h"
#include "common/lib/ArraySequence.h"
#include "common/lib/MapReduce.h"
#include "common/lazy/LazySequence.h"
#include "common/lib/Sequence.h"
#include "common/streams/SequenceReadOnlyStream.h"


static void ClearInput() {
    std::cin.clear();
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
}


static bool ReadInt(int& value) {
    if (!(std::cin >> value)) {
        ClearInput();
        return false;
    }

    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
    return true;
}


static int ReadIntWithPrompt(const std::string& prompt) {
    int value = 0;

    while (true) {
        std::cout << prompt;

        if (ReadInt(value)) {
            return value;
        }

        std::cout << "  [ERR] Not a number. Try again.\n";
    }
}


static Point3D ReadPointWithPrompt(const std::string& name) {
    std::cout << "  " << name << ":\n";

    int x = ReadIntWithPrompt("    x: ");
    int y = ReadIntWithPrompt("    y: ");
    int z = ReadIntWithPrompt("    z: ");

    return Point3D(x, y, z);
}


static void PrintSeparator() {
    std::cout << "------------------------------------------------------------\n";
}


static void PrintTitle(const std::string& title) {
    PrintSeparator();
    std::cout << "  " << title << "\n";
    PrintSeparator();
}


static bool RouteContainsPoint(
    const LazySequence<Point3D>* route,
    const Point3D& point
) {
    if (route == nullptr) {
        return false;
    }

    for (int i = 0; i < route->GetLength(); ++i) {
        if (route->Get(i).Equals(point)) {
            return true;
        }
    }

    return false;
}


static void PrintWorldLayers(
    const World3D& world,
    const Point3D& start,
    const Point3D& target,
    const LazySequence<Point3D>* route
) {
    PrintTitle("3D world layers");

    for (int z = 0; z < world.GetDepth(); ++z) {
        std::cout << "Layer z = " << z << "\n";

        for (int y = 0; y < world.GetHeight(); ++y) {
            for (int x = 0; x < world.GetWidth(); ++x) {
                Point3D point(x, y, z);
                char symbol = '.';

                if (world.GetCell(point) == CellType::Obstacle) {
                    symbol = '#';
                }

                if (RouteContainsPoint(route, point)) {
                    symbol = '*';
                }

                if (point.Equals(target)) {
                    symbol = 'T';
                }

                if (point.Equals(start)) {
                    symbol = 'S';
                }

                std::cout << symbol << ' ';
            }

            std::cout << "\n";
        }

        std::cout << "\n";
    }
}


static void PrintRoute(const LazySequence<Point3D>& route) {
    PrintTitle("Route");

    for (int i = 0; i < route.GetLength(); ++i) {
        Point3D point = route.Get(i);

        std::cout << "  " << i << ": ("
                  << point.GetX() << ", "
                  << point.GetY() << ", "
                  << point.GetZ() << ")\n";
    }
}


static const char* EventTypeToText(AutopilotEventType type) {
    if (type == AutopilotEventType::Start) {
        return "START";
    }

    if (type == AutopilotEventType::Move) {
        return "MOVE";
    }

    if (type == AutopilotEventType::Observe) {
        return "OBSERVE";
    }

    if (type == AutopilotEventType::Obstacle) {
        return "OBSTACLE";
    }

    if (type == AutopilotEventType::Replan) {
        return "REPLAN";
    }

    if (type == AutopilotEventType::Arrived) {
        return "ARRIVED";
    }

    if (type == AutopilotEventType::Error) {
        return "ERROR";
    }

    if (type == AutopilotEventType::End) {
        return "END";
    }

    return "UNKNOWN";
}


static void PrintEvent(const AutopilotEvent& event) {
    std::cout << "  " << EventTypeToText(event.type);

    if (event.type == AutopilotEventType::Start
        || event.type == AutopilotEventType::Move
        || event.type == AutopilotEventType::Obstacle
        || event.type == AutopilotEventType::Arrived) {
        std::cout << " ("
                  << event.position.GetX() << ", "
                  << event.position.GetY() << ", "
                  << event.position.GetZ() << ")";
    }

    if (event.type == AutopilotEventType::Observe) {
        std::cout << " azimuth=" << event.position.GetX()
                  << " elevation=" << event.position.GetY()
                  << " distance=" << event.position.GetZ();
    }

    if (event.type == AutopilotEventType::Error) {
        std::cout << " " << event.message;
    }

    std::cout << "\n";
}


static void PrintEvents(const Sequence<AutopilotEvent>& events) {
    PrintTitle("Events");

    for (int i = 0; i < events.GetLength(); ++i) {
        std::cout << i << ".";
        PrintEvent(events.Get(i));
    }
}


static AutopilotStatistics BuildStatistics(
    const Sequence<AutopilotEvent>& events
) {
    AutopilotStatistics statistics;

    for (int i = 0; i < events.GetLength(); ++i) {
        statistics.AddEvent(events.Get(i));
    }

    return statistics;
}


static int MapMoveEventToInt(const AutopilotEvent& event) {
    if (event.type == AutopilotEventType::Move) {
        return 1;
    }

    return 0;
}


static int SumIntReducer(const int& current, const int& value) {
    return current + value;
}


static Sequence<int>* CreateIntSequence() {
    return new MutableArraySequence<int>();
}


static void PrintStatistics(const AutopilotStatistics& statistics) {
    PrintTitle("Statistics");

    std::cout << "  Total events:    " << statistics.GetTotalEvents() << "\n";
    std::cout << "  Move events:     " << statistics.GetMoveEvents() << "\n";
    std::cout << "  Observe events:  " << statistics.GetObserveEvents() << "\n";
    std::cout << "  Obstacle events: " << statistics.GetObstacleEvents() << "\n";
    std::cout << "  Replan events:   " << statistics.GetReplanEvents() << "\n";
    std::cout << "  Error events:    " << statistics.GetErrorEvents() << "\n";
    std::cout << "  Arrived:         "
              << (statistics.IsArrived() ? "yes" : "no") << "\n";
    std::cout << "  Max height:      " << statistics.GetMaxHeight() << "\n";
    std::cout << "  Route length:    " << statistics.GetRouteLength() << "\n";
}


static void RunScenario(
    const World3D& world,
    const Point3D& start,
    const Point3D& target,
    RouteStrategy* strategy,
    bool useDynamicObstacle,
    const Point3D& dynamicObstacle,
    int appearAfterMoves
) {
    if (strategy == nullptr) {
        throw std::invalid_argument("RunScenario: strategy is nullptr");
    }

    Autopilot3D autopilot(world, start, target, strategy);

    LazySequence<Point3D>* route = nullptr;
    Sequence<AutopilotEvent>* events = nullptr;

    try {
        route = autopilot.BuildRoute();

        PrintWorldLayers(world, start, target, route);
        PrintRoute(*route);

        if (useDynamicObstacle) {
            events = autopilot.SimulateWithDynamicObstacle(
                dynamicObstacle,
                appearAfterMoves
            );
        }
        else {
            events = autopilot.Simulate();
        }

        PrintEvents(*events);

        AutopilotStatistics statistics = BuildStatistics(*events);
        PrintStatistics(statistics);

        delete events;
        delete route;
    }
    catch (...) {
        delete events;
        delete route;

        throw;
    }
}


static void RunDemo() {
    PrintTitle("Automatic demo");

    World3D world(5, 5, 2);
    world.SetObstacle(Point3D(2, 1, 0));
    world.SetObstacle(Point3D(2, 2, 0));
    world.SetObstacle(Point3D(2, 3, 0));
    world.SetObstacle(Point3D(1, 3, 1));

    Point3D start(0, 2, 0);
    Point3D target(4, 2, 0);
    Point3D dynamicObstacle(1, 1, 0);

    BfsRouteStrategy strategy;

    RunScenario(
        world,
        start,
        target,
        &strategy,
        true,
        dynamicObstacle,
        1
    );
}


static void RunStreamTelemetryDemo() {
    PrintTitle("Read autopilot events from stream and show statistics");

    std::string linesData[] = {
        "START 0 0 0",
        "MOVE 1 0 0",
        "MOVE 2 0 0",
        "ARRIVED 2 0 0",
        "END"
    };

    MutableArraySequence<std::string> lines(linesData, 5);
    SequenceReadOnlyStream<std::string> lineStream(&lines);
    AutopilotEventReadOnlyStream eventStream(&lineStream);
    AutopilotStatistics statistics;

    eventStream.Open();

    try {
        PrintTitle("Stream events");

        while (!eventStream.IsEndOfStream()) {
            AutopilotEvent event = eventStream.Read();
            PrintEvent(event);
            statistics.AddEvent(event);
        }

        eventStream.Close();
    }
    catch (...) {
        eventStream.Close();
        throw;
    }

    PrintStatistics(statistics);
}


static void RunObserveDemo() {
    PrintTitle("OBSERVE projection demo");

    Point3D observer(0, 0, 0);
    AutopilotEvent event = AutopilotEventParser::ParseLine("OBSERVE 0 0 5");
    SphericalObservation observation =
        AutopilotObservationBuilder::BuildObservation(observer, event);

    SphericalProjector projector;
    Point3D restored = projector.RestorePoint(observation);

    std::cout << "  Observer: (0, 0, 0)\n";
    std::cout << "  Event: OBSERVE 0 0 5\n";
    std::cout << "  Restored point: ("
              << restored.GetX() << ", "
              << restored.GetY() << ", "
              << restored.GetZ() << ")\n";
}


static void RunMapReduceDemo() {
    PrintTitle("MapReduce demo: count MOVE events");

    AutopilotEvent eventsData[] = {
        AutopilotEvent(AutopilotEventType::Start, Point3D(0, 0, 0), 0.0, ""),
        AutopilotEvent(AutopilotEventType::Move, Point3D(1, 0, 0), 0.0, ""),
        AutopilotEvent(AutopilotEventType::Move, Point3D(2, 0, 0), 0.0, ""),
        AutopilotEvent(AutopilotEventType::Replan, Point3D(), 0.0, ""),
        AutopilotEvent(AutopilotEventType::Move, Point3D(2, 1, 0), 0.0, ""),
        AutopilotEvent(AutopilotEventType::Arrived, Point3D(2, 1, 0), 0.0, ""),
        AutopilotEvent(AutopilotEventType::End, Point3D(), 0.0, "")
    };

    MutableArraySequence<AutopilotEvent> events(eventsData, 7);
    Sequence<int>* mapped = nullptr;

    try {
        mapped = Map<AutopilotEvent, int>(
            &events,
            MapMoveEventToInt,
            CreateIntSequence
        );

        int moveCount = Reduce<int, int>(mapped, SumIntReducer, 0);

        PrintEvents(events);
        std::cout << "  MOVE events counted by MapReduce: " << moveCount << "\n";

        delete mapped;
    }
    catch (...) {
        delete mapped;
        throw;
    }
}


static void RunManual() {
    PrintTitle("Manual mode");

    int width = ReadIntWithPrompt("  Width: ");
    int height = ReadIntWithPrompt("  Height: ");
    int depth = ReadIntWithPrompt("  Depth: ");

    World3D world(width, height, depth);

    Point3D start = ReadPointWithPrompt("Start");
    Point3D target = ReadPointWithPrompt("Target");

    int obstacleCount = ReadIntWithPrompt("  Obstacles count: ");

    if (obstacleCount < 0) {
        throw std::invalid_argument("Manual mode: obstacles count is negative");
    }

    for (int i = 0; i < obstacleCount; ++i) {
        Point3D obstacle = ReadPointWithPrompt("Obstacle");
        world.SetObstacle(obstacle);
    }

    std::cout << "  Strategy:\n";
    std::cout << "  1. BFS\n";
    std::cout << "  2. Greedy\n";

    int strategyChoice = ReadIntWithPrompt("  Choice: ");

    BfsRouteStrategy bfsStrategy;
    GreedyRouteStrategy greedyStrategy;
    RouteStrategy* strategy = nullptr;

    if (strategyChoice == 1) {
        strategy = &bfsStrategy;
    }
    else if (strategyChoice == 2) {
        strategy = &greedyStrategy;
    }
    else {
        throw std::invalid_argument("Manual mode: unknown strategy");
    }

    std::cout << "  Dynamic obstacle?\n";
    std::cout << "  1. No\n";
    std::cout << "  2. Yes\n";

    int dynamicChoice = ReadIntWithPrompt("  Choice: ");
    bool useDynamicObstacle = dynamicChoice == 2;
    Point3D dynamicObstacle;
    int appearAfterMoves = 0;

    if (dynamicChoice != 1 && dynamicChoice != 2) {
        throw std::invalid_argument("Manual mode: unknown dynamic obstacle choice");
    }

    if (useDynamicObstacle) {
        dynamicObstacle = ReadPointWithPrompt("Dynamic obstacle");
        appearAfterMoves = ReadIntWithPrompt("  Appear after moves: ");
    }

    RunScenario(
        world,
        start,
        target,
        strategy,
        useDynamicObstacle,
        dynamicObstacle,
        appearAfterMoves
    );
}


int main() {
    while (true) {
        PrintTitle("Laboratory Work 5: 3D Autopilot");
        std::cout << "  1. Manual mode\n";
        std::cout << "  2. Automatic demo\n";
        std::cout << "  3. Read autopilot events from stream and show statistics\n";
        std::cout << "  4. OBSERVE projection demo\n";
        std::cout << "  5. MapReduce demo: count MOVE events\n";
        std::cout << "  0. Exit\n";

        int choice = ReadIntWithPrompt("Choice: ");

        try {
            if (choice == 0) {
                std::cout << "Goodbye.\n";
                return 0;
            }

            if (choice == 1) {
                RunManual();
            }
            else if (choice == 2) {
                RunDemo();
            }
            else if (choice == 3) {
                RunStreamTelemetryDemo();
            }
            else if (choice == 4) {
                RunObserveDemo();
            }
            else if (choice == 5) {
                RunMapReduceDemo();
            }
            else {
                std::cout << "  [ERR] Unknown menu item.\n";
            }
        }
        catch (const std::exception& e) {
            std::cout << "  [ERR] " << e.what() << "\n";
        }
    }
}
