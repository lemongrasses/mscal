#include "mscal/engine/page_board.hpp"

#include "mscal/targets/target.hpp"

namespace mscal::engine {

using model::Json;

PageBoard page_board(const store::WorkspaceStore& store) {
  PageBoard b;
  const auto ws = store.workspace();
  if (ws.settings.is_object() && ws.settings.contains("collect") && ws.settings["collect"].is_object()) b.target = ws.settings["collect"].value("target", Json());
  const auto own = store.page_board();
  if (!own.ok()) {
    b.unreadable = own.error().message, b.target = nullptr;
  } else if (own.value()) {
    if (const auto t = targets::from_json(*own.value()); !t.ok()) b.unreadable = "page_board.json: " + t.error().message, b.target = nullptr;
    else if (b.target.is_null()) b.target = *own.value();
    else b.both = {b.target, *own.value()}, b.target = nullptr;
  }
  return b;
}

Status save_page_settings(store::WorkspaceStore& store, Json collect) {
  auto ws = store.workspace();
  if (!ws.settings.is_object()) ws.settings = Json::object();
  Json board = collect.value("target", Json());
  if (model::board_needs_v3(board)) {
    auto t = targets::from_json(board);
    if (!t.ok()) return t.error();
    board = targets::to_json(t.value());  // two equal sizes are one
  }
  const bool own_file = model::board_needs_v3(board);
  collect["target"] = own_file ? Json() : board;
  ws.settings["collect"] = std::move(collect);
  if (own_file) {
    MSCAL_TRY(store.save_page_board(board));
  }
  MSCAL_TRY(store.save_workspace(ws));
  return own_file || board.is_null() ? ok_status() : store.remove_page_board();
}

}  // namespace mscal::engine
