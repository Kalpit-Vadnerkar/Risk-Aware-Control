#!/usr/bin/env python3
"""explain_v3 with the slip-aware K channel switched on (see explain_v3.SLIP)."""
import explain_v3 as B
B.SLIP = True
channels, detect, explain_for_review, explain, sig, floor_k = (B.channels, B.detect, B.explain_for_review,
                                                               B.explain, B.sig, B.floor_k)
