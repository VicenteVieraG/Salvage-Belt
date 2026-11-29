#include "salvage-core/simulation/Simulation.hpp"

#include <config.hpp>
#include <iostream>
#include <string_view>

#if SALVAGE_BUILD_VISUALIZER
#include "salvage-belt/Game.hpp"
#endif

int main(int argc, char** argv) {
    const std::string_view option = argc > 1 ? argv[1] : "";
    if (argc > 2) {
        std::cerr << "Expected at most one argument. Use --help for launch options.\n";
        return 1;
    }
    if (option == "--help" || option == "-h") {
        std::cout << "Salvage Belt " << project_version << "\n"
#if SALVAGE_BUILD_VISUALIZER
                  << "  (no arguments)  Open the main menu\n"
                  << "  --rescue        Start the rescue flight\n"
                  << "  --sandbox       Open the Algorithm Explorer\n"
#endif
                  << "  --summary       Run one simulation tick and print counts\n";
        return 0;
    }
#if SALVAGE_BUILD_VISUALIZER
    using salvage::visual::Screen;
    if (option.empty()) return salvage::visual::runGame(Screen::menu);
    if (option == "--rescue") return salvage::visual::runGame(Screen::rescue);
    if (option == "--sandbox") return salvage::visual::runGame(Screen::sandbox);
#endif
    const bool summary = option == "--summary" || (!SALVAGE_BUILD_VISUALIZER && option.empty());
    if (!summary) {
        std::cerr << "Unknown argument: " << option << ". Use --help for launch options.\n";
        return 1;
    }

    salvage::core::Simulation simulation;
    simulation.step();
    const auto metrics = simulation.metrics();
    std::cout << project_name << ' ' << project_version << '\n'
              << "Step " << metrics.stepIndex << ", " << simulation.world().bodies.size() << " bodies, "
              << metrics.detection.uniqueCandidates << " candidates, " << metrics.detection.contacts << " contacts\n";
}
