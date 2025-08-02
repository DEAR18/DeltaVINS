#include "cmdparser.hpp"
#include "framework/slamAPI.h"
#include "utils/log.h"

void configure_parser(cli::Parser& parser) {
    parser.set_optional<std::string>("c", "", "");
}

int main(int argc, char** argv) {
    cli::Parser parser(argc, argv);
    configure_parser(parser);
    parser.run_and_exit_if_error();
    auto configFile = parser.get<std::string>("c");

    if (!InitSlamSystem(configFile.c_str())) {
        LOGE("Initialize system failed !");
        exit(1);
    }
    StartAndJoin();
    StopSystem();
    return 0;
}