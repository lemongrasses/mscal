// M8b: bounded recording queue (reject-newest, counted loss) and lossy
// latest-value preview/advisory slot.

#include "check_macros.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <thread>

#include "mscal/sources/live_common/live_delivery.hpp"

using namespace mscal::sources::live_common;

int main() {
  // --- FIFO order and capacity ------------------------------------------
  {
    BoundedDeliveryQueue<int> q{3};
    MSCAL_CHECK_EQ(q.capacity(), std::size_t{3});
    MSCAL_CHECK(q.try_push(1));
    MSCAL_CHECK(q.try_push(2));
    MSCAL_CHECK(q.try_push(3));
    // Full: newest is rejected; queued history is preserved.
    MSCAL_CHECK(!q.try_push(4));
    MSCAL_CHECK(!q.try_push(5));
    MSCAL_CHECK_EQ(q.size(), std::size_t{3});
    MSCAL_CHECK_EQ(q.pushed_count(), std::uint64_t{3});
    MSCAL_CHECK_EQ(q.overflow_rejected_count(), std::uint64_t{2});
    MSCAL_CHECK_EQ(q.closed_rejected_count(), std::uint64_t{0});

    MSCAL_CHECK_EQ(q.try_pop().value(), 1);  // deterministic FIFO
    MSCAL_CHECK_EQ(q.try_pop().value(), 2);
    MSCAL_CHECK(q.try_push(6));  // room again after consumption
    MSCAL_CHECK_EQ(q.try_pop().value(), 3);
    MSCAL_CHECK_EQ(q.try_pop().value(), 6);
    MSCAL_CHECK(!q.try_pop().has_value());
  }

  // --- zero capacity is clamped to 1 -------------------------------------
  {
    BoundedDeliveryQueue<int> q{0};
    MSCAL_CHECK_EQ(q.capacity(), std::size_t{1});
    MSCAL_CHECK(q.try_push(1));
    MSCAL_CHECK(!q.try_push(2));
  }

  // --- close(): drains remaining items, rejects new ones, counted apart --
  {
    BoundedDeliveryQueue<std::string> q{4};
    MSCAL_CHECK(q.try_push("a"));
    MSCAL_CHECK(q.try_push("b"));
    q.close();
    q.close();  // idempotent
    MSCAL_CHECK(q.closed());
    MSCAL_CHECK(!q.try_push("c"));
    MSCAL_CHECK_EQ(q.closed_rejected_count(), std::uint64_t{1});
    MSCAL_CHECK_EQ(q.overflow_rejected_count(), std::uint64_t{0});

    std::string out;
    MSCAL_CHECK(q.wait_and_pop(out));  // remaining items still delivered
    MSCAL_CHECK(out == "a");
    MSCAL_CHECK(q.wait_and_pop(out));
    MSCAL_CHECK(out == "b");
    MSCAL_CHECK(!q.wait_and_pop(out));  // closed AND drained
  }

  // --- wait_and_pop unblocks on close from another thread ----------------
  {
    BoundedDeliveryQueue<int> q{2};
    std::thread closer([&q] { q.close(); });
    int out = 0;
    const bool got = q.wait_and_pop(out);
    closer.join();
    MSCAL_CHECK(!got);
  }

  // --- LatestValueSlot: replacement is visible, counted loss -------------
  {
    LatestValueSlot<int> slot;
    MSCAL_CHECK(!slot.has_value());
    MSCAL_CHECK(!slot.take().has_value());

    slot.publish(1);
    slot.publish(2);  // replaces 1
    slot.publish(3);  // replaces 2
    MSCAL_CHECK_EQ(slot.published_count(), std::uint64_t{3});
    MSCAL_CHECK_EQ(slot.replaced_count(), std::uint64_t{2});

    const std::optional<int> got = slot.take();
    MSCAL_CHECK_EQ(got.value(), 3);      // only the latest survives
    MSCAL_CHECK(!slot.has_value());      // take() consumes
    MSCAL_CHECK(!slot.take().has_value());

    slot.publish(4);                      // consumed slot → no replacement
    MSCAL_CHECK_EQ(slot.replaced_count(), std::uint64_t{2});
    MSCAL_CHECK_EQ(slot.take().value(), 4);
  }

  MSCAL_TEST_REPORT("unit_live_delivery");
}
