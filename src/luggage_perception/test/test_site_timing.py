from luggage_perception.site_timing import TimingWindow, pair_counts


def test_timing_recovery():
    w = TimingWindow("imu")
    assert w.summary(0)["issues"] == ["missing"]
    for i in range(10):
        w.add(i*5000000, i*5000000+1000000, i*.005)
    assert not w.summary(.1)["issues"]
    assert w.summary(.6)["issues"] == ["stale"]
    w.add(37000000000, 600000000, .6)
    w.add(100000000, 650000000, .65)
    assert set(w.summary(.7)["issues"]) == {"gap", "future", "late", "non_increasing"}
    assert w.summary(4)["issues"] == ["missing"]
    for i in range(10):
        ns = 4_000_000_000 + i * 5_000_000
        w.add(ns, ns + 1_000_000, 4 + i * .005)
    assert w.summary(4.1)["issues"] == ["gap"]
    for i in range(1, 611):
        ns = 4_045_000_000 + i * 5_000_000
        w.add(ns, ns + 1_000_000, ns / 1e9)
    assert not w.summary(7.1)["issues"]


def test_pairs_allow_arrival_skew_but_require_stamp_identity():
    a, b = TimingWindow("color"), TimingWindow("depth")
    for k in (1, 2, 3):
        a.add(k, k, k)
    b.add(1, 1, 1.01)
    b.add(4, 4, 2.01)
    assert pair_counts(a, b, 3.1) == dict(matched=1, unmatched=2)
