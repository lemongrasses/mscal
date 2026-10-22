// mscal-gui entry point.
//
//   mscal-gui [workspace]
//   mscal-gui <workspace> --screenshot <prefix>   render every page to <prefix>_<n>.png and exit
//                                                 (used for headless visual checks)

#include <QApplication>
#include <QCommandLineParser>
#include <QTabWidget>
#include <QTimer>

#include "gui.hpp"
#include "mscal/core/version.hpp"

int main(int argc, char** argv) {
  QApplication app(argc, argv);
  QApplication::setApplicationName("mscal-gui");
  QApplication::setApplicationVersion(mscal::kVersion);
  QCommandLineParser cli;
  cli.setApplicationDescription("mscal multi-sensor calibration workbench");
  cli.addHelpOption();
  cli.addVersionOption();
  cli.addPositionalArgument("workspace", "Workspace folder to open");
  QCommandLineOption shot("screenshot", "Render each page to <prefix>_<n>.png and exit.", "prefix");
  cli.addOption(shot);
  cli.process(app);

  mscal::gui::MainWindow w;
  w.show();
  const QStringList args = cli.positionalArguments();
  if (!args.isEmpty() && !w.open_workspace(args.front())) return 1;

  if (cli.isSet(shot)) {
    const QString prefix = cli.value(shot);
    QTimer::singleShot(200, &w, [&] {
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
