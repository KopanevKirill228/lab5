#include <iostream>
#include <stdexcept>
#include <string>

#include "autopilot3d/Point3D.h"
#include "autopilot3d/World3D.h"
#include "autopilot3d/BfsRouteStrategy.h"
#include "autopilot3d/GreedyRouteStrategy.h"
#include "autopilot3d/Autopilot3D.h"
#include "autopilot3d/AutopilotEventParser.h"
#include "autopilot3d/AutopilotEventReadOnlyStream.h"
#include "autopilot3d/AutopilotObservationBuilder.h"
#include "autopilot3d/AutopilotStatistics.h"
#include "autopilot3d/SphericalObservation.h"
#include "autopilot3d/SphericalProjector.h"
#include "common/lib/ArraySequence.h"
#include "common/lib/MapReduce.h"
#include "common/lazy/LazySequence.h"
#include "common/streams/SequenceReadOnlyStream.h"


static int total = 0;
static int failed = 0;


static void ok(const char* desc) {
    ++total;
    std::cout << "  [PASS] " << desc << "\n";
}


static void fail(const char* desc, const char* file, int line, const char* expr) {
    ++total;
    ++failed;
    std::cout << "  [FAIL] " << desc << "\n"
              << "         " << file << ":" << line << " - " << expr << "\n";
}


#define CHECK(desc, expr) \
    do { if (expr) ok(desc); else fail(desc, __FILE__, __LINE__, #expr); } while (0)

#define CHECK_THROWS(desc, expr) \
    do { bool threw = false; try { expr; } catch (...) { threw = true; } \
        if (threw) ok(desc); else fail(desc, __FILE__, __LINE__, "expected exception: " #expr); } while (0)

#define SUITE(name) \
    do { std::cout << "\n=== " << name << " ===\n"; } while (0)


static bool RouteHasPoint(
    const LazySequence<Point3D>& route,
    const Point3D& point
) {
    for (int i = 0; i < route.GetLength(); ++i) {
        if (route.Get(i).Equals(point)) {
            return true;
        }
    }

    return false;
}


static void CheckThrowsMessage(
    const char* desc,
    const char* expectedMessage,
    RouteStrategy& strategy,
    const World3D& world,
    const Point3D& start,
    const Point3D& target
) {
    try {
        LazySequence<Point3D>* route = strategy.BuildRoute(world, start, target);
        delete route;
        fail(desc, __FILE__, __LINE__, "expected exception");
    }
    catch (const std::exception& e) {
        CHECK(desc, std::string(e.what()) == expectedMessage);
    }
}


static int CountEventsByType(
    const Sequence<AutopilotEvent>& events,
    AutopilotEventType type
) {
    int count = 0;

    for (int i = 0; i < events.GetLength(); ++i) {
        if (events.Get(i).type == type) {
            ++count;
        }
    }

    return count;
}


static bool EventRouteHasPoint(
    const Sequence<AutopilotEvent>& events,
    const Point3D& point
) {
    for (int i = 0; i < events.GetLength(); ++i) {
        if (events.Get(i).type == AutopilotEventType::Move
            && events.Get(i).position.Equals(point)) {
            return true;
        }
    }

    return false;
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


static void CallMapNullSource() {
    Sequence<int>* result = Map<AutopilotEvent, int>(
        nullptr,
        MapMoveEventToInt,
        CreateIntSequence
    );

    delete result;
}


static void CallMapNullMapper(const Sequence<AutopilotEvent>* source) {
    Sequence<int>* result = Map<AutopilotEvent, int>(
        source,
        nullptr,
        CreateIntSequence
    );

    delete result;
}


static void CallReduceNullSource() {
    int result = Reduce<int, int>(
        nullptr,
        SumIntReducer,
        0
    );

    CHECK("unreachable reduce result", result == 0);
}


static void CallReduceNullReducer(const Sequence<int>* source) {
    int result = Reduce<int, int>(
        source,
        nullptr,
        0
    );

    CHECK("unreachable reduce result", result == 0);
}


void test_World3DCreation() {
    SUITE("World3D creation");

    World3D world(4, 3, 2);

    CHECK("width", world.GetWidth() == 4);
    CHECK("height", world.GetHeight() == 3);
    CHECK("depth", world.GetDepth() == 2);
}


void test_World3DSetObstacleAndGetCell() {
    SUITE("World3D SetObstacle and GetCell");

    World3D world(3, 3, 1);
    Point3D point(1, 2, 0);

    world.SetObstacle(point);

    CHECK("cell is obstacle", world.GetCell(point) == CellType::Obstacle);
    CHECK("cell is not free", !world.IsFree(point));
}


void test_World3DClearCell() {
    SUITE("World3D ClearCell");

    World3D world(3, 3, 1);
    Point3D point(1, 1, 0);

    world.SetObstacle(point);
    world.ClearCell(point);

    CHECK("cell is free after clear", world.GetCell(point) == CellType::Free);
    CHECK("IsFree after clear", world.IsFree(point));
}


void test_World3DSetCell() {
    SUITE("World3D SetCell");

    World3D world(2, 2, 1);
    Point3D point(1, 0, 0);

    world.SetCell(point, CellType::Obstacle);
    CHECK("set obstacle by SetCell", world.GetCell(point) == CellType::Obstacle);

    world.SetCell(point, CellType::Free);
    CHECK("set free by SetCell", world.GetCell(point) == CellType::Free);
}


void test_World3DBounds() {
    SUITE("World3D bounds");

    World3D world(2, 2, 2);

    CHECK("inside point", world.IsInside(Point3D(1, 1, 1)));
    CHECK("outside x", !world.IsInside(Point3D(2, 1, 1)));
    CHECK("outside negative x", !world.IsInside(Point3D(-1, 0, 0)));
    CHECK("outside z", !world.IsInside(Point3D(0, 0, 2)));
}


void test_World3DCopyConstructor() {
    SUITE("World3D copy constructor");

    World3D original(2, 2, 1);
    original.SetObstacle(Point3D(0, 0, 0));

    World3D copy(original);
    copy.ClearCell(Point3D(0, 0, 0));
    copy.SetObstacle(Point3D(1, 1, 0));

    CHECK("original keeps obstacle",
        original.GetCell(Point3D(0, 0, 0)) == CellType::Obstacle);
    CHECK("original not affected by copy change",
        original.GetCell(Point3D(1, 1, 0)) == CellType::Free);
    CHECK("copy changed independently",
        copy.GetCell(Point3D(1, 1, 0)) == CellType::Obstacle);
}


void test_World3DAssignmentOperator() {
    SUITE("World3D assignment operator");

    World3D original(2, 2, 1);
    original.SetObstacle(Point3D(0, 1, 0));

    World3D copy(1, 1, 1);
    copy = original;
    copy.ClearCell(Point3D(0, 1, 0));
    copy.SetObstacle(Point3D(1, 0, 0));

    CHECK("assigned dimensions width", copy.GetWidth() == 2);
    CHECK("assigned dimensions height", copy.GetHeight() == 2);
    CHECK("original keeps assigned obstacle",
        original.GetCell(Point3D(0, 1, 0)) == CellType::Obstacle);
    CHECK("original not affected after assignment",
        original.GetCell(Point3D(1, 0, 0)) == CellType::Free);
    CHECK("copy changed independently",
        copy.GetCell(Point3D(1, 0, 0)) == CellType::Obstacle);
}


void test_World3DErrors() {
    SUITE("World3D errors");

    World3D world(2, 2, 1);

    CHECK_THROWS("GetCell outside throws", world.GetCell(Point3D(2, 0, 0)));
    CHECK_THROWS("SetCell outside throws",
        world.SetCell(Point3D(0, 2, 0), CellType::Obstacle));
    CHECK_THROWS("invalid width throws", World3D(0, 1, 1));
    CHECK_THROWS("invalid height throws", World3D(1, 0, 1));
    CHECK_THROWS("invalid depth throws", World3D(1, 1, 0));
}


void test_BfsEmptyWorld() {
    SUITE("BFS empty 3x3x1 world");

    World3D world(3, 3, 1);
    BfsRouteStrategy strategy;

    LazySequence<Point3D>* route = strategy.BuildRoute(
        world,
        Point3D(0, 0, 0),
        Point3D(2, 0, 0)
    );

    CHECK("route length", route->GetLength() == 3);
    CHECK("route first", route->Get(0).Equals(Point3D(0, 0, 0)));
    CHECK("route last", route->Get(2).Equals(Point3D(2, 0, 0)));

    delete route;
}


void test_BfsWithObstacle() {
    SUITE("BFS with obstacle");

    World3D world(3, 3, 1);
    world.SetObstacle(Point3D(1, 1, 0));

    BfsRouteStrategy strategy;

    LazySequence<Point3D>* route = strategy.BuildRoute(
        world,
        Point3D(0, 1, 0),
        Point3D(2, 1, 0)
    );

    CHECK("route avoids obstacle", !RouteHasPoint(*route, Point3D(1, 1, 0)));
    CHECK("route first", route->GetFirst().Equals(Point3D(0, 1, 0)));
    CHECK("route last", route->GetLast().Equals(Point3D(2, 1, 0)));
    CHECK("route around obstacle length", route->GetLength() == 5);

    delete route;
}


void test_BfsImpossible() {
    SUITE("BFS impossible route");

    World3D world(3, 1, 1);
    world.SetObstacle(Point3D(1, 0, 0));

    BfsRouteStrategy strategy;

    CheckThrowsMessage(
        "route not found message",
        "BfsRouteStrategy: route not found",
        strategy,
        world,
        Point3D(0, 0, 0),
        Point3D(2, 0, 0)
    );
}


void test_BfsStartEqualsTarget() {
    SUITE("BFS start equals target");

    World3D world(3, 3, 1);
    BfsRouteStrategy strategy;

    LazySequence<Point3D>* route = strategy.BuildRoute(
        world,
        Point3D(1, 1, 0),
        Point3D(1, 1, 0)
    );

    CHECK("single point route", route->GetLength() == 1);
    CHECK("single point is start", route->Get(0).Equals(Point3D(1, 1, 0)));

    delete route;
}


void test_BfsStartOutside() {
    SUITE("BFS start outside world");

    World3D world(3, 3, 1);
    BfsRouteStrategy strategy;

    CHECK_THROWS(
        "start outside throws",
        strategy.BuildRoute(world, Point3D(-1, 0, 0), Point3D(2, 0, 0))
    );
}


void test_BfsTargetInObstacle() {
    SUITE("BFS target in obstacle");

    World3D world(3, 3, 1);
    world.SetObstacle(Point3D(2, 0, 0));

    BfsRouteStrategy strategy;

    CHECK_THROWS(
        "target obstacle throws",
        strategy.BuildRoute(world, Point3D(0, 0, 0), Point3D(2, 0, 0))
    );
}


void test_BfsStartInObstacle() {
    SUITE("BFS start in obstacle");

    World3D world(3, 3, 1);
    world.SetObstacle(Point3D(0, 0, 0));

    BfsRouteStrategy strategy;

    CHECK_THROWS(
        "start obstacle throws",
        strategy.BuildRoute(world, Point3D(0, 0, 0), Point3D(2, 0, 0))
    );
}


void test_GreedySimpleWorld() {
    SUITE("Greedy simple world");

    World3D world(3, 1, 1);
    GreedyRouteStrategy strategy;

    LazySequence<Point3D>* route = strategy.BuildRoute(
        world,
        Point3D(0, 0, 0),
        Point3D(2, 0, 0)
    );

    CHECK("greedy route length", route->GetLength() == 3);
    CHECK("greedy route first", route->GetFirst().Equals(Point3D(0, 0, 0)));
    CHECK("greedy route last", route->GetLast().Equals(Point3D(2, 0, 0)));

    delete route;
}


void test_GreedyDeadEnd() {
    SUITE("Greedy dead end");

    World3D world(3, 1, 1);
    world.SetObstacle(Point3D(1, 0, 0));

    GreedyRouteStrategy strategy;

    CHECK_THROWS(
        "greedy route not found throws",
        strategy.BuildRoute(world, Point3D(0, 0, 0), Point3D(2, 0, 0))
    );
}


void test_ParseStart() {
    SUITE("AutopilotEventParser START");

    AutopilotEvent event = AutopilotEventParser::ParseLine("START 1 2 3");

    CHECK("start type", event.type == AutopilotEventType::Start);
    CHECK("start position", event.position.Equals(Point3D(1, 2, 3)));
    CHECK("start value", event.value == 0.0);
}


void test_ParseMove() {
    SUITE("AutopilotEventParser MOVE");

    AutopilotEvent event = AutopilotEventParser::ParseLine("MOVE 2 3 4");

    CHECK("move type", event.type == AutopilotEventType::Move);
    CHECK("move position", event.position.Equals(Point3D(2, 3, 4)));
}


void test_ParseObserve() {
    SUITE("AutopilotEventParser OBSERVE");

    AutopilotEvent event = AutopilotEventParser::ParseLine("OBSERVE 90 0 5");

    CHECK("observe type", event.type == AutopilotEventType::Observe);
    CHECK("observe values stored", event.position.Equals(Point3D(90, 0, 5)));
    CHECK("observe distance value", event.value == 5.0);
}


void test_ParseError() {
    SUITE("AutopilotEventParser ERROR");

    AutopilotEvent event = AutopilotEventParser::ParseLine("ERROR sensor disconnected");

    CHECK("error type", event.type == AutopilotEventType::Error);
    CHECK("error message", event.message == "sensor disconnected");
}


void test_ParseUnknownCommandThrows() {
    SUITE("AutopilotEventParser unknown command");

    CHECK_THROWS(
        "unknown command throws",
        AutopilotEventParser::ParseLine("FLY 1 2 3")
    );
}


void test_ParseIncompleteLineThrows() {
    SUITE("AutopilotEventParser incomplete line");

    CHECK_THROWS(
        "incomplete START throws",
        AutopilotEventParser::ParseLine("START 1 2")
    );
}


void test_AutopilotStatistics() {
    SUITE("AutopilotStatistics");

    AutopilotStatistics statistics;

    statistics.AddEvent(AutopilotEventParser::ParseLine("START 0 0 0"));
    statistics.AddEvent(AutopilotEventParser::ParseLine("MOVE 1 0 2"));
    statistics.AddEvent(AutopilotEventParser::ParseLine("OBSERVE 0 0 5"));
    statistics.AddEvent(AutopilotEventParser::ParseLine("OBSTACLE 2 0 2"));
    statistics.AddEvent(AutopilotEventParser::ParseLine("REPLAN"));
    statistics.AddEvent(AutopilotEventParser::ParseLine("ERROR route blocked"));
    statistics.AddEvent(AutopilotEventParser::ParseLine("ARRIVED 1 1 3"));
    statistics.AddEvent(AutopilotEventParser::ParseLine("END"));

    CHECK("total events", statistics.GetTotalEvents() == 8);
    CHECK("move events", statistics.GetMoveEvents() == 1);
    CHECK("observe events", statistics.GetObserveEvents() == 1);
    CHECK("obstacle events", statistics.GetObstacleEvents() == 1);
    CHECK("replan events", statistics.GetReplanEvents() == 1);
    CHECK("error events", statistics.GetErrorEvents() == 1);
    CHECK("is arrived", statistics.IsArrived());
    CHECK("max height", statistics.GetMaxHeight() == 3);
    CHECK("route length", statistics.GetRouteLength() == 5);
}


void test_MapReduceMoveEvents() {
    SUITE("MapReduce MOVE events");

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

        CHECK("move count by map-reduce", moveCount == 3);
        CHECK_THROWS("Map null source throws", CallMapNullSource());
        CHECK_THROWS("Map null mapper throws", CallMapNullMapper(&events));
        CHECK_THROWS("Reduce null source throws", CallReduceNullSource());
        CHECK_THROWS("Reduce null reducer throws", CallReduceNullReducer(mapped));

        delete mapped;
    }
    catch (...) {
        delete mapped;
        throw;
    }
}


void test_SphericalProjectorAzimuthZero() {
    SUITE("OBSERVE to SphericalProjector azimuth 0");

    SphericalProjector projector;
    AutopilotEvent event = AutopilotEventParser::ParseLine("OBSERVE 0 0 5");
    SphericalObservation observation =
        AutopilotObservationBuilder::BuildObservation(Point3D(0, 0, 0), event);

    Point3D restored = projector.RestorePoint(observation);

    CHECK("x increased by distance", restored.Equals(Point3D(5, 0, 0)));
}


void test_SphericalProjectorAzimuthNinety() {
    SUITE("OBSERVE to SphericalProjector azimuth 90");

    SphericalProjector projector;
    AutopilotEvent event = AutopilotEventParser::ParseLine("OBSERVE 90 0 5");
    SphericalObservation observation =
        AutopilotObservationBuilder::BuildObservation(Point3D(0, 0, 0), event);

    Point3D restored = projector.RestorePoint(observation);

    CHECK("y increased by distance", restored.Equals(Point3D(0, 5, 0)));
}


void test_SphericalProjectorElevationNinety() {
    SUITE("OBSERVE to SphericalProjector elevation 90");

    SphericalProjector projector;
    AutopilotEvent event = AutopilotEventParser::ParseLine("OBSERVE 0 90 5");
    SphericalObservation observation =
        AutopilotObservationBuilder::BuildObservation(Point3D(0, 0, 0), event);

    Point3D restored = projector.RestorePoint(observation);

    CHECK("z increased by distance", restored.Equals(Point3D(0, 0, 5)));
}


void test_AutopilotEventReadOnlyStreamStatistics() {
    SUITE("AutopilotEventReadOnlyStream statistics");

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

    while (!eventStream.IsEndOfStream()) {
        statistics.AddEvent(eventStream.Read());
    }

    CHECK("stream total events", statistics.GetTotalEvents() == 5);
    CHECK("stream move events", statistics.GetMoveEvents() == 2);
    CHECK("stream arrived", statistics.IsArrived());
    CHECK("stream errors", statistics.GetErrorEvents() == 0);
    CHECK_THROWS("stream read after end throws", eventStream.Read());

    eventStream.Close();
}


void test_AutopilotEventReadOnlyStreamBadCommand() {
    SUITE("AutopilotEventReadOnlyStream bad command");

    std::string linesData[] = {
        "START 0 0 0",
        "FLY 1 0 0"
    };

    MutableArraySequence<std::string> lines(linesData, 2);
    SequenceReadOnlyStream<std::string> lineStream(&lines);
    AutopilotEventReadOnlyStream eventStream(&lineStream);

    eventStream.Open();
    eventStream.Read();
    CHECK_THROWS("unknown command throws through stream", eventStream.Read());
    eventStream.Close();
}


void test_AutopilotEventReadOnlyStreamIncompleteMove() {
    SUITE("AutopilotEventReadOnlyStream incomplete MOVE");

    std::string linesData[] = {
        "MOVE 1 0"
    };

    MutableArraySequence<std::string> lines(linesData, 1);
    SequenceReadOnlyStream<std::string> lineStream(&lines);
    AutopilotEventReadOnlyStream eventStream(&lineStream);

    eventStream.Open();
    CHECK_THROWS("incomplete MOVE throws through stream", eventStream.Read());
    eventStream.Close();
}


void test_AutopilotSimulate() {
    SUITE("Autopilot3D simulate");

    World3D world(3, 1, 1);
    BfsRouteStrategy strategy;
    Autopilot3D autopilot(
        world,
        Point3D(0, 0, 0),
        Point3D(2, 0, 0),
        &strategy
    );

    Sequence<AutopilotEvent>* events = autopilot.Simulate();

    CHECK("simulate event count", events->GetLength() == 5);
    CHECK("simulate starts", events->Get(0).type == AutopilotEventType::Start);
    CHECK("simulate first move", events->Get(1).position.Equals(Point3D(1, 0, 0)));
    CHECK("simulate second move", events->Get(2).position.Equals(Point3D(2, 0, 0)));
    CHECK("simulate arrived", events->Get(3).type == AutopilotEventType::Arrived);
    CHECK("simulate end", events->Get(4).type == AutopilotEventType::End);

    delete events;
}


void test_AutopilotDynamicObstacle() {
    SUITE("Autopilot3D dynamic obstacle");

    World3D world(3, 3, 1);
    BfsRouteStrategy strategy;
    Autopilot3D autopilot(
        world,
        Point3D(0, 1, 0),
        Point3D(2, 1, 0),
        &strategy
    );

    Sequence<AutopilotEvent>* events = autopilot.SimulateWithDynamicObstacle(
        Point3D(1, 1, 0),
        0
    );

    CHECK("dynamic has obstacle event",
        CountEventsByType(*events, AutopilotEventType::Obstacle) == 1);
    CHECK("dynamic has replan event",
        CountEventsByType(*events, AutopilotEventType::Replan) == 1);
    CHECK("dynamic avoids obstacle move",
        !EventRouteHasPoint(*events, Point3D(1, 1, 0)));
    CHECK("dynamic arrived",
        CountEventsByType(*events, AutopilotEventType::Arrived) == 1);
    CHECK("dynamic ended",
        events->Get(events->GetLength() - 1).type == AutopilotEventType::End);

    delete events;
}


void test_AutopilotDynamicObstacleImpossibleReplan() {
    SUITE("Autopilot3D dynamic obstacle impossible replan");

    World3D world(3, 1, 1);
    BfsRouteStrategy strategy;
    Autopilot3D autopilot(
        world,
        Point3D(0, 0, 0),
        Point3D(2, 0, 0),
        &strategy
    );

    try {
        Sequence<AutopilotEvent>* events = autopilot.SimulateWithDynamicObstacle(
            Point3D(1, 0, 0),
            0
        );

        delete events;
        fail(__FUNCTION__, __FILE__, __LINE__, "expected exception");
    }
    catch (...) {
        ok("impossible replan throws without double delete");
    }
}


void run_all_tests() {
    test_World3DCreation();
    test_World3DSetObstacleAndGetCell();
    test_World3DClearCell();
    test_World3DSetCell();
    test_World3DBounds();
    test_World3DCopyConstructor();
    test_World3DAssignmentOperator();
    test_World3DErrors();
    test_BfsEmptyWorld();
    test_BfsWithObstacle();
    test_BfsImpossible();
    test_BfsStartEqualsTarget();
    test_BfsStartOutside();
    test_BfsStartInObstacle();
    test_BfsTargetInObstacle();
    test_GreedySimpleWorld();
    test_GreedyDeadEnd();
    test_ParseStart();
    test_ParseMove();
    test_ParseObserve();
    test_ParseError();
    test_ParseUnknownCommandThrows();
    test_ParseIncompleteLineThrows();
    test_AutopilotStatistics();
    test_MapReduceMoveEvents();
    test_SphericalProjectorAzimuthZero();
    test_SphericalProjectorAzimuthNinety();
    test_SphericalProjectorElevationNinety();
    test_AutopilotEventReadOnlyStreamStatistics();
    test_AutopilotEventReadOnlyStreamBadCommand();
    test_AutopilotEventReadOnlyStreamIncompleteMove();
    test_AutopilotSimulate();
    test_AutopilotDynamicObstacle();
    test_AutopilotDynamicObstacleImpossibleReplan();

    std::cout << "\n=== RESULT ===\n";
    std::cout << "Passed: " << total - failed << " / " << total << "\n";

    if (failed > 0) {
        std::cout << "Failed: " << failed << "\n";
    }
}


int main() {
    run_all_tests();

    return failed == 0 ? 0 : 1;
}
