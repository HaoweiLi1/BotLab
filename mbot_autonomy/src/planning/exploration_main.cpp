#include <planning/exploration.hpp>
#include <utils/getopt.h>
#include <atomic>
#include <thread>

int main(int argc, char** argv) {
    getopt_t* gopt = getopt_create();
    getopt_add_bool(gopt, 'h', "help", 0, "Show this help");

    if (!getopt_parse(gopt, argc, argv, 1) || getopt_get_bool(gopt, "help")) {
        printf("Usage: %s [options]", argv[0]);
        getopt_do_usage(gopt);
        return 1;
    }

    lcm::LCM lcmInstance(MULTICAST_URL);

    if (!lcmInstance.good()) return 1;

    Exploration exploration(&lcmInstance);

    std::atomic<bool> explorationComplete;

    explorationComplete = false;

    // Keep LCM callbacks on the main thread while the worker plans and waits for goals.
    std::thread exploreThread([&exploration, &explorationComplete]() {
        bool success = exploration.exploreEnvironment();
        explorationComplete = true;

        std::cout << "Exploration thread complete: " << (success ? "SUCCESS!" : "FAILED!") << '\n';
    });

    while (!explorationComplete) {
        lcmInstance.handleTimeout(100);
    }

    exploreThread.join();

    std::cout << "Joined explore thread. Exiting\n";

    return 0;
}
