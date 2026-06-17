#pragma once

#include <cerrno>
#include <cstdlib>
#include <stdexcept>


static bool IsAutopilotParserSpace(char ch) {
    return ch == ' ' || ch == '\t' || ch == '\n' || ch == '\r';
}


static void SkipAutopilotParserSpaces(const std::string& line, int& index) {
    while (index < static_cast<int>(line.size()) && IsAutopilotParserSpace(line[index])) {
        ++index;
    }
}


static std::string ReadAutopilotParserToken(const std::string& line, int& index) {
    SkipAutopilotParserSpaces(line, index);

    int start = index;

    while (index < static_cast<int>(line.size()) && !IsAutopilotParserSpace(line[index])) {
        ++index;
    }

    return line.substr(start, index - start);
}


static std::string ReadAutopilotParserRest(const std::string& line, int& index) {
    SkipAutopilotParserSpaces(line, index);

    return line.substr(index);
}


static bool TryParseAutopilotInt(const std::string& text, int& value) {
    const char* begin = text.c_str();
    char* end = nullptr;

    errno = 0;

    long parsed = std::strtol(begin, &end, 10);

    if (begin == end || errno == ERANGE) {
        return false;
    }

    while (*end != '\0') {
        if (!IsAutopilotParserSpace(*end)) {
            return false;
        }

        ++end;
    }

    value = static_cast<int>(parsed);

    return true;
}


static int ReadAutopilotParserInt(
    const std::string& line,
    int& index,
    const std::string& command,
    const std::string& name
) {
    std::string text = ReadAutopilotParserToken(line, index);
    int value = 0;

    if (!TryParseAutopilotInt(text, value)) {
        throw std::invalid_argument(
            "AutopilotEventParser: " + command + " has invalid " + name
        );
    }

    return value;
}


static Point3D ReadAutopilotParserPoint(
    const std::string& line,
    int& index,
    const std::string& command
) {
    int x = ReadAutopilotParserInt(line, index, command, "x");
    int y = ReadAutopilotParserInt(line, index, command, "y");
    int z = ReadAutopilotParserInt(line, index, command, "z");

    return Point3D(x, y, z);
}


static void CheckAutopilotParserEnd(
    const std::string& line,
    int& index,
    const std::string& command
) {
    SkipAutopilotParserSpaces(line, index);

    if (index < static_cast<int>(line.size())) {
        throw std::invalid_argument(
            "AutopilotEventParser: " + command + " has extra data"
        );
    }
}


inline AutopilotEvent AutopilotEventParser::ParseLine(const std::string& line) {
    int index = 0;
    std::string command = ReadAutopilotParserToken(line, index);

    if (command == "") {
        throw std::invalid_argument("AutopilotEventParser: empty line");
    }

    if (command == "START") {
        Point3D position = ReadAutopilotParserPoint(line, index, command);
        CheckAutopilotParserEnd(line, index, command);

        return AutopilotEvent(
            AutopilotEventType::Start,
            position,
            0.0,
            ""
        );
    }

    if (command == "MOVE") {
        Point3D position = ReadAutopilotParserPoint(line, index, command);
        CheckAutopilotParserEnd(line, index, command);

        return AutopilotEvent(
            AutopilotEventType::Move,
            position,
            0.0,
            ""
        );
    }

    if (command == "OBSERVE") {
        int azimuth = ReadAutopilotParserInt(line, index, command, "azimuth");
        int elevation = ReadAutopilotParserInt(line, index, command, "elevation");
        int distance = ReadAutopilotParserInt(line, index, command, "distance");
        CheckAutopilotParserEnd(line, index, command);

        if (distance < 0) {
            throw std::invalid_argument("AutopilotEventParser: OBSERVE distance is negative");
        }

        return AutopilotEvent(
            AutopilotEventType::Observe,
            Point3D(azimuth, elevation, distance),
            static_cast<double>(distance),
            ""
        );
    }

    if (command == "OBSTACLE") {
        Point3D position = ReadAutopilotParserPoint(line, index, command);
        CheckAutopilotParserEnd(line, index, command);

        return AutopilotEvent(
            AutopilotEventType::Obstacle,
            position,
            0.0,
            ""
        );
    }

    if (command == "REPLAN") {
        CheckAutopilotParserEnd(line, index, command);

        return AutopilotEvent(
            AutopilotEventType::Replan,
            Point3D(),
            0.0,
            ""
        );
    }

    if (command == "ARRIVED") {
        Point3D position = ReadAutopilotParserPoint(line, index, command);
        CheckAutopilotParserEnd(line, index, command);

        return AutopilotEvent(
            AutopilotEventType::Arrived,
            position,
            0.0,
            ""
        );
    }

    if (command == "ERROR") {
        std::string message = ReadAutopilotParserRest(line, index);

        if (message == "") {
            throw std::invalid_argument("AutopilotEventParser: ERROR requires message");
        }

        return AutopilotEvent(
            AutopilotEventType::Error,
            Point3D(),
            0.0,
            message
        );
    }

    if (command == "END") {
        CheckAutopilotParserEnd(line, index, command);

        return AutopilotEvent(
            AutopilotEventType::End,
            Point3D(),
            0.0,
            ""
        );
    }

    throw std::invalid_argument("AutopilotEventParser: unknown command");
}
