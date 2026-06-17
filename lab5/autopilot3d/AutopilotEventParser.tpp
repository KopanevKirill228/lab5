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


static bool TryParseAutopilotDouble(const std::string& text, double& value) {
    const char* begin = text.c_str();
    char* end = nullptr;

    errno = 0;

    double parsed = std::strtod(begin, &end);

    if (begin == end || errno == ERANGE) {
        return false;
    }

    while (*end != '\0') {
        if (!IsAutopilotParserSpace(*end)) {
            return false;
        }

        ++end;
    }

    value = parsed;

    return true;
}


static Point3D ReadAutopilotParserPoint(
    const std::string& line,
    int& index,
    const std::string& command
) {
    std::string xText = ReadAutopilotParserToken(line, index);
    std::string yText = ReadAutopilotParserToken(line, index);
    std::string zText = ReadAutopilotParserToken(line, index);

    int x = 0;
    int y = 0;
    int z = 0;

    if (!TryParseAutopilotInt(xText, x)
        || !TryParseAutopilotInt(yText, y)
        || !TryParseAutopilotInt(zText, z)) {
        throw std::invalid_argument(
            "AutopilotEventParser: " + command + " requires three integer coordinates"
        );
    }

    return Point3D(x, y, z);
}


static double ReadAutopilotParserDouble(
    const std::string& line,
    int& index,
    const std::string& command,
    const std::string& name
) {
    std::string text = ReadAutopilotParserToken(line, index);
    double value = 0.0;

    if (!TryParseAutopilotDouble(text, value)) {
        throw std::invalid_argument(
            "AutopilotEventParser: " + command + " has invalid " + name
        );
    }

    return value;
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
        return AutopilotEvent(
            AutopilotEventType::Unknown,
            Point3D(),
            Point3D(),
            0.0,
            0.0,
            0.0,
            line
        );
    }

    if (command == "START") {
        Point3D position = ReadAutopilotParserPoint(line, index, command);
        CheckAutopilotParserEnd(line, index, command);

        return AutopilotEvent(
            AutopilotEventType::Start,
            position,
            Point3D(),
            0.0,
            0.0,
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
            Point3D(),
            0.0,
            0.0,
            0.0,
            ""
        );
    }

    if (command == "OBSTACLE") {
        Point3D obstacle = ReadAutopilotParserPoint(line, index, command);
        CheckAutopilotParserEnd(line, index, command);

        return AutopilotEvent(
            AutopilotEventType::Obstacle,
            Point3D(),
            obstacle,
            0.0,
            0.0,
            0.0,
            ""
        );
    }

    if (command == "OBSERVE") {
        double azimuth = ReadAutopilotParserDouble(line, index, command, "azimuth");
        double elevation = ReadAutopilotParserDouble(line, index, command, "elevation");
        double distance = ReadAutopilotParserDouble(line, index, command, "distance");
        CheckAutopilotParserEnd(line, index, command);

        if (distance < 0.0) {
            throw std::invalid_argument("AutopilotEventParser: OBSERVE distance is negative");
        }

        return AutopilotEvent(
            AutopilotEventType::Observe,
            Point3D(),
            Point3D(),
            azimuth,
            elevation,
            distance,
            ""
        );
    }

    if (command == "REBUILD") {
        Point3D position = ReadAutopilotParserPoint(line, index, command);
        CheckAutopilotParserEnd(line, index, command);

        return AutopilotEvent(
            AutopilotEventType::Rebuild,
            position,
            Point3D(),
            0.0,
            0.0,
            0.0,
            ""
        );
    }

    if (command == "FINISH" || command == "END") {
        Point3D position = ReadAutopilotParserPoint(line, index, command);
        CheckAutopilotParserEnd(line, index, command);

        return AutopilotEvent(
            AutopilotEventType::Finish,
            position,
            Point3D(),
            0.0,
            0.0,
            0.0,
            ""
        );
    }

    if (command == "ERROR") {
        std::string message = ReadAutopilotParserRest(line, index);

        return AutopilotEvent(
            AutopilotEventType::Error,
            Point3D(),
            Point3D(),
            0.0,
            0.0,
            0.0,
            message
        );
    }

    return AutopilotEvent(
        AutopilotEventType::Unknown,
        Point3D(),
        Point3D(),
        0.0,
        0.0,
        0.0,
        line
    );
}
