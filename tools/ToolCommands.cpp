#include "ToolCommands.h"
#include "Experiments.h"

#include <iostream>
#include <string_view>

int runToolCommand(int argc, char* argv[]) {
    if (argc == 2) {
        const std::string_view command = argv[1];
        if (command == "--verify") {
            return runVerification();
        }
        if (command == "--benchmark") {
            return runBenchmark();
        }
        if (command == "--screenshots" || command == "--capture") {
            return captureDemo(command == "--capture");
        }
    }
    std::cerr << "Usage: PhysicsLab3 [--verify | --benchmark | --screenshots | --capture]\n";
    return 1;
}
