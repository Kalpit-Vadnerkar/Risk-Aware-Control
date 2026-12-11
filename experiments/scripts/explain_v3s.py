#!/usr/bin/env python3
"""explain_v3 with the slip-aware K channel switched on (see explain_v3.SLIP).

v3.1 (2026-12-11): the alarm thresholds are the conformal ones (conformal_floors.apply(), at the end
of this file), for every user of the v3 decision: offline evaluator, supervisor_core, live node.
conformal_floors.restore() switches back to v3's for comparisons. Version log: docs/versions.md.
"""
import explain_v3 as B
B.SLIP = True
channels, detect, explain_for_review, explain, sig, floor_k = (B.channels, B.detect, B.explain_for_review,
                                                               B.explain, B.sig, B.floor_k)

import conformal_floors as _CF  # noqa: E402  (v3.1: conformal alarm thresholds)
_CF.apply()
