#pragma once

// The simple page's settings, and where its board is kept (ADR-0013). A board that every version can read is in workspace.json, with the other
// settings. One with two square sizes is in a file of its own, page_board.json, and workspace.json then says none: an older program would
// take it for another board. The two files cannot be written in one step. They are written so that a stop in between leaves both boards,
// never none, and an older program can leave both too. Which of them is on the rig only a person can say.

#include <string>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/store/workspace_store.hpp"

namespace mscal::engine {

struct PageBoard {
  model::Json target;              // null: none is set, or it has to be asked for
  std::vector<model::Json> both;   // two boards are stored, that of workspace.json first: ask which one is on the rig
  std::string unreadable;          // page_board.json is there and cannot be read: why. Ask for the board
};

PageBoard page_board(const store::WorkspaceStore& store);

// The page's settings as they go into workspace.json ("collect"), with the board under "target". Of the two places the board is in one
// afterwards; without a board in them, page_board.json is left as it is.
Status save_page_settings(store::WorkspaceStore& store, model::Json collect);

}  // namespace mscal::engine
