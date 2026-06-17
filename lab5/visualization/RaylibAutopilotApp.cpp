#include "AutopilotVisualizer.h"

#include <exception>


int main() {
    try {
        AutopilotVisualizer visualizer;
        visualizer.Run();
    }
    catch (const std::exception&) {
        return 1;
    }

    return 0;
}
