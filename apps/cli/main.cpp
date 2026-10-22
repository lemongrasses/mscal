#include <CLI/CLI.hpp>

#include <iostream>

#include "mscal/core/version.hpp"

int main(int argc, char** argv) {
  CLI::App app{"mscal: multi-sensor calibration workbench"};
  app.set_version_flag("--version", std::string("mscal ") + mscal::kVersion);
  app.require_subcommand(0, 1);
  CLI11_PARSE(app, argc, argv);
  if (app.get_subcommands().empty()) std::cout << app.help();
  return 0;
}
