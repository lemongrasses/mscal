// How an AprilGrid is printed (KI-17): what the program decides on a recording, for a run (20 pictures over all of it) and while
// collecting (one picture every 0.5 s, large ones searched at half size), by today's rule and by the one before it, which
// compared the number of tags only. Reads the recording and writes nothing.

#include <atomic>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <random>
#include <thread>

#include <CLI/CLI.hpp>

#include "camera_intrinsics/camera_intrinsics.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/data/pixel_format.hpp"

namespace ci = mscal::algorithms::camera_intrinsics;
namespace targets = mscal::targets;

namespace {

template <typename T>
T need(mscal::Result<T> r) {
  if (!r.ok()) throw std::runtime_error(r.error().to_string());
  return std::move(r).value();
}

std::array<std::size_t, 2> tags(const ci::PrintEvidence& e) {
  std::array<std::size_t, 2> n{};
  for (const auto& [print, k] : e.tags) n[print.second > 0 ? 1 : 0] = std::max(n[print.second > 0 ? 1 : 0], k);
  return n;
}
int by_tags(const ci::PrintEvidence& e) { return tags(e)[1] >= 2 * std::max<std::size_t>(1, tags(e)[0]) ? 1 : 0; }

int run(int argc, char** argv) {
  CLI::App app("How the program decides that an AprilGrid is printed");
  std::string dataset, stream = "cam0", target_file, dump;
  int threads = 6;
  app.add_option("dataset", dataset)->required();
  app.add_option("--stream", stream)->capture_default_str();
  app.add_option("--target", target_file)->required();
  app.add_option("--dump", dump, "Write the fit of every block, collecting, to this text file");
  app.add_option("--threads", threads)->capture_default_str();
  CLI11_PARSE(app, argc, argv);
  const auto frames = need(need(mscal::data::open_reader("auto", dataset))->image_frames(stream));
  auto grid = std::get<targets::AprilGrid>(need(targets::load_kalibr_yaml(target_file)));
  grid.tag_border_bits = 0, grid.separate_corners = -1;

  const auto probe = [&](const std::vector<std::size_t>& picked, bool fast) {
    std::vector<ci::PrintEvidence> each(picked.size());
    std::atomic<std::size_t> next{0};
    std::vector<std::thread> pool;
    for (int t = 0; t < threads; ++t) {
      pool.emplace_back([&] {
        ci::PrintDetectors detectors;
        for (std::size_t k; (k = next++) < picked.size();) {
          const cv::Mat gray = mscal::data::read_gray(frames[picked[k]].path);
          auto e = ci::probe_prints(grid, ci::open_prints(grid), 1, [&](std::size_t) { return gray; }, {}, fast, detectors);
          if (e.ok()) each[k] = std::move(e).value();
        }
      });
    }
    for (auto& t : pool) t.join();
    return each;
  };
  const auto say = [&](const char* what, const ci::PrintEvidence& e, std::size_t pictures) {
    const auto n = tags(e);
    const auto fit = e.typical_fit();
    const auto g = ci::decide_print(grid, e);
    std::printf("  %-34s %3zu pictures, tags %5zu : %5zu, fit %.3f : %.3f px (%zu : %zu blocks%s; found %zu : %zu) -> before %d, now %d, border %d\n", what, pictures, n[0], n[1], fit.px[0],
                fit.px[1], fit.blocks[0], fit.blocks[1], fit.same_blocks ? ", the same" : "", fit.found[0], fit.found[1], by_tags(e), g.separate_corners, g.tag_border_bits);
  };
  std::printf("%s (not separated : separated)\n", dataset.c_str());
  ci::PrintEvidence all;
  const auto spread = ci::spread(frames.size(), 20);
  for (const auto& e : probe(spread, false)) all.add(e);
  say("run", all, spread.size());
  const auto borders = [&](const ci::PrintEvidence& e) {
    std::printf("    by border and separation:");
    for (const auto& [print, n] : e.tags) std::printf(" %d/%d %zu", print.first, print.second, n);
    std::printf("\n");
  };
  borders(all);

  std::vector<std::size_t> half;
  for (std::size_t i = 0; i < frames.size(); ++i) {
    if (half.empty() || frames[i].timestamp_ns - frames[half.back()].timestamp_ns >= 499'000'000) half.push_back(i);
  }
  const cv::Mat first = mscal::data::read_gray(frames.front().path);
  const auto each = probe(half, first.cols >= 1400);
  const int answer = ci::decide_print(grid, all).separate_corners;
  ci::PrintEvidence live;
  std::size_t shown = 0, alone = 0, alone_same = 0, alone_before = 0, last_change = 0;
  int now = -1;
  for (const auto& e : each) {
    const auto n = tags(e);
    if (n[0] + n[1] == 0) continue;
    ++shown;
    live.add(e);
    ++alone, alone_same += ci::decide_print(grid, e).separate_corners == answer, alone_before += by_tags(e) == answer;
    const int g = ci::decide_print(grid, live).separate_corners;
    if (g != now) last_change = shown, now = g;
    if (shown == 8) say("collecting, first 8 with the board", live, shown);
  }
  say("collecting, all", live, shown);
  borders(live);
  std::printf("  the answer stays from picture %zu on; one picture alone says the same as the run in %zu of %zu (before: %zu)\n", last_change, alone_same, alone,
              alone_before);

  if (!dump.empty()) {  // picture, fit of each block
    std::ofstream f(dump);
    for (std::size_t k = 0; k < each.size(); ++k) {
      for (const auto& b : each[k].fit) f << k << " " << b[0] << " " << b[1] << "\n";
    }
  }
  std::mt19937 rng(1);
  std::size_t same = 0, same_before = 0, two = 0;
  constexpr int kDraws = 500;
  for (int d = 0; d < kDraws; ++d) {
    ci::PrintEvidence e;
    for (int k = 0; k < 20; ++k) e.add(each[std::uniform_int_distribution<std::size_t>(0, each.size() - 1)(rng)]);
    const auto g = ci::decide_print(grid, e);
    two += g.tag_border_bits == 2;
    same += g.separate_corners == 1, same_before += by_tags(e) == 1;
  }
  std::printf("  %d draws of 20 of these pictures: separated in %zu (before: %zu), border 2 in %zu\n", kDraws, same, same_before, two);

  std::vector<double> ms;  // the fit alone, on pictures searched already
  for (std::size_t k = 0; k < half.size() && ms.size() < 20; k += std::max<std::size_t>(1, half.size() / 20)) {
    std::map<ci::Print, targets::Detection> found;
    const cv::Mat gray = mscal::data::read_gray(frames[half[k]].path);
    for (int s : {0, 1}) {
      auto g = grid;
      g.tag_border_bits = 2, g.separate_corners = s;
      found[{2, s}] = need(targets::make_detector(targets::TargetConfig{g}))->detect(gray);
    }
    ci::PrintDetectors none;
    const auto t0 = std::chrono::steady_clock::now();
    const auto e = need(ci::probe_prints(grid, {}, 1, [&](std::size_t) { return gray; }, {}, false, none, found));
    if (!e.fit.empty()) ms.push_back(1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
  }
  if (!ms.empty()) std::printf("  the fit alone: %.2f ms a picture\n", ci::median(ms));
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    return run(argc, argv);
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
