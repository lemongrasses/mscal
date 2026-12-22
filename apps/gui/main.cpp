// mscal-gui entry point.
//
//   mscal-gui [workspace]                         without one: ~/mscal-calibration, created when it does not exist
//   mscal-gui <workspace> --screenshot <prefix>   render every page to <prefix>_simple.png and <prefix>_<n>.png, exit
//                                                 (used for headless visual checks)

#include <QApplication>
#include <QCommandLineParser>
#include <QDir>
#include <QTabWidget>
#include <QTimer>

#include <iostream>
#include <string_view>

#include "build_info.hpp"
#include "gui.hpp"
#include "mscal/core/version.hpp"

int main(int argc, char** argv) {
  // Before Qt starts: it needs a display, and this is asked over ssh too.
  for (int i = 1; i < argc; ++i) {
    if (const std::string_view a = argv[i]; a == "--version" || a == "-v") {
      std::cout << mscal::version_line("mscal-gui") << "\n";
      return 0;
    }
  }
  QApplication app(argc, argv);
  QApplication::setApplicationName("mscal-gui");
  QApplication::setApplicationVersion(mscal::kVersion);
  QCommandLineParser cli;
  cli.setApplicationDescription("mscal multi-sensor calibration workbench");
  cli.addHelpOption();
  cli.addVersionOption();
  cli.addPositionalArgument("workspace", "Workspace folder to open (default: ~/mscal-calibration)");
  QCommandLineOption shot("screenshot", "Render each page to <prefix>_<n>.png and exit.", "prefix");
  cli.addOption(shot);
  cli.process(app);

  mscal::gui::MainWindow w;
  w.show_simple(true);
  w.show();
  const QStringList args = cli.positionalArguments();
  if (!args.isEmpty() && !w.open_workspace(args.front())) return 1;
  if (args.isEmpty()) w.open_or_create(QDir::home().filePath("mscal-calibration"));

  if (cli.isSet(shot)) {
    const QString prefix = cli.value(shot);
    QTimer::singleShot(200, &w, [&, prefix] {
      w.grab().save(prefix + "_simple.png");
      w.show_simple(false);
      for (int i = 0; i < w.tabs()->count(); ++i) {
        w.tabs()->setCurrentIndex(i);
        QApplication::processEvents();
        w.grab().save(QString("%1_%2.png").arg(prefix).arg(i));
      }
      QApplication::quit();
    });
  }
  return QApplication::exec();
}
