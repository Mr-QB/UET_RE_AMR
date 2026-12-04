/**
 * @file test_sequence.cpp
 * @brief Sequence tracking: loss, duplicates, reordering, rollover and sender restarts.
 */

#include "test_util.hpp"
#include "uet_amr_protocol/uet_amr_protocol.hpp"

void test_sequence_tracking() {
  using uet_amr::SeqEvent;
  {
    uet_amr::SeqTracker t;
    uet_amr::LinkStats s;

    CHECK(t.track(100, &s).event == SeqEvent::kFirst);
    CHECK(t.track(101, &s).event == SeqEvent::kInOrder);

    // Frames 102 and 103 were lost.
    const uet_amr::SeqResult gap = t.track(104, &s);
    CHECK(gap.event == SeqEvent::kGap);
    CHECK_EQ(gap.lost, 2);
    CHECK_EQ(s.seq_lost, 2);
    CHECK_EQ(s.seq_gap_events, 1);

    // The same number twice, then an old one arriving late. The tracker keeps its place.
    CHECK(t.track(104, &s).event == SeqEvent::kDuplicate);
    CHECK(t.track(103, &s).event == SeqEvent::kReordered);
    CHECK(t.track(105, &s).event == SeqEvent::kInOrder);
    CHECK_EQ(s.duplicates, 1);
    CHECK_EQ(s.reordered, 1);
  }
  {  // Rollover 65535 -> 0 is an ordinary step, and a loss across it is counted correctly.
    uet_amr::SeqTracker t;
    uet_amr::LinkStats s;
    t.track(65534, &s);
    CHECK(t.track(65535, &s).event == SeqEvent::kInOrder);
    CHECK(t.track(0, &s).event == SeqEvent::kInOrder);
    const uet_amr::SeqResult gap = t.track(3, &s);
    CHECK(gap.event == SeqEvent::kGap);
    CHECK_EQ(gap.lost, 2);
    CHECK_EQ(s.peer_resets, 0);
  }
  {  // A full lap of the counter with no loss: every step is in order.
    uet_amr::SeqTracker t;
    uet_amr::LinkStats s;
    t.track(0, &s);
    bool all_in_order = true;
    for (std::uint16_t seq = 1; seq != 0; ++seq) {
      if (t.track(seq, &s).event != SeqEvent::kInOrder)
        all_in_order = false;
    }
    CHECK(all_in_order);
    CHECK_EQ(s.seq_lost, 0);
    CHECK_EQ(s.duplicates, 0);
  }
  {  // A restarted sender: the counter jumps far forward or far back.
    uet_amr::SeqTracker t;
    uet_amr::LinkStats s;
    t.track(40000, &s);
    CHECK(t.track(0, &s).event == SeqEvent::kPeerReset);  // +25536 forward
    CHECK(t.track(1, &s).event == SeqEvent::kInOrder);
    t.track(5000, &s);  // 4999 lost: beyond the maximum gap
    CHECK_EQ(s.peer_resets, 2);
    t.track(900, &s);  // far back
    CHECK_EQ(s.peer_resets, 3);
    CHECK(t.track(901, &s).event == SeqEvent::kInOrder);
  }
  // The limits of the loss and reordering windows, written as the literal numbers from the
  // specification (README, "Sequence numbers"), so changing a constant cannot quietly move the test
  // with it.
  CHECK_EQ(uet_amr::kSeqMaxGap, 1000);
  CHECK_EQ(uet_amr::kSeqReorderWindow, 64);
  {
    uet_amr::SeqTracker t;
    t.track(1000);
    const uet_amr::SeqResult edge = t.track(2000);  // +1000: the largest step still counted as loss
    CHECK(edge.event == SeqEvent::kGap);
    CHECK_EQ(edge.lost, 999);
    CHECK(t.track(3001).event == SeqEvent::kPeerReset);  // +1001: a restarted sender
  }
  {
    uet_amr::SeqTracker t;
    t.track(3000);
    CHECK(t.track(2936).event == SeqEvent::kReordered);  // -64: the oldest still counted as late
    CHECK(t.track(2935).event == SeqEvent::kPeerReset);  // -65: a restarted sender
  }
}
