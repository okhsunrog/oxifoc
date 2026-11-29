import unittest

import isr_windows as iw


def window(n=14997, avg=2560, mx=4000, motion=None, edges=0, telem=False, short=0):
    """One `diag.windows` entry; `motion` is (n, avg, max)."""
    mn, mavg, mmax = motion or (0, 0, 0)
    return {
        "isr": {"samples": n, "sum_cycles": n * avg, "max_cycles": mx},
        "motion": {"samples": mn, "sum_cycles": mn * mavg, "max_cycles": mmax},
        "overruns": 0,
        "intervals": {"samples": n, "sum_cycles": n * 11200, "min_cycles": 11000,
                      "max_cycles": 11400, "long": 0, "short": short},
        "telemetry": {"pushed": 1000 if telem else 0, "dropped": 0, "read": 1000 if telem else 0},
        "hall": {"state": 3, "edges": edges, "overcaptures": 0},
    }


def run():
    """Debugger halt, idle, streaming, +120 phase, transition, +450 phase, Stop."""
    w = [window(n=14581, avg=2700, mx=9000, short=1)]                     # halted
    w += [window(avg=2557)] * 3                                            # idle
    w += [window(avg=2605, telem=True)] * 3                                # streaming
    w += [window(avg=5747, motion=(13024, 6044, 7051), edges=93, telem=True)]  # start
    w += [window(avg=6160, motion=(14997, 6160, 7100), edges=114, telem=True)] * 2
    w += [window(avg=6162, motion=(14997, 6162, 7200), edges=115, telem=True)] * 3
    w += [window(avg=6160, motion=(14997, 6160, 7700), edges=115, telem=True)]  # +450 lands
    w += [window(avg=6057, motion=(14998, 6057, 7136), edges=300, telem=True)]  # transition
    w += [window(avg=6022, motion=(14997, 6022, 7065), edges=430, telem=True)] * 5
    w += [window(avg=5000, motion=(9000, 6000, 7000), edges=200, telem=True)]   # Stop
    w += [window(avg=2557, edges=12)]                                      # coasting
    w += [window(avg=2557)] * 2
    return w


class WindowTests(unittest.TestCase):
    def test_classes(self):
        s = iw.summarize(run())
        self.assertEqual((s["nominal_n"], s["dropped"]), (14997, 1))
        c = s["classes"]
        self.assertEqual(list(c), ["idle", "stream", "phase 1", "phase 2"])
        self.assertEqual((c["idle"]["avg"], c["idle"]["windows"]), (2557, 3))
        self.assertEqual(c["stream"]["avg"], 2605)
        # First and last full window of a phase are dropped: 4 of 6 remain.
        self.assertEqual(c["phase 1"]["windows"], 4)
        self.assertEqual((c["phase 1"]["avg"], c["phase 1"]["max"]), (6161.5, 7200))
        self.assertEqual(c["phase 1"]["spread"], 2)
        self.assertEqual((c["phase 2"]["avg"], c["phase 2"]["windows"], c["phase 2"]["hall_edges"]), (6022, 3, 430))

    def test_report_without_diag_has_no_windows(self):
        self.assertEqual(iw.summarize([])["classes"], {})


if __name__ == "__main__":
    unittest.main()
