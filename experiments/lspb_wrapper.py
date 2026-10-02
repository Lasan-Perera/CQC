"""
Thin wrapper importing the already-verified LSPB trajectory generator
from trajectory.py, so the Experiment 1/2 comparisons use the exact same
LSPB code as the baseline pick-and-place controller rather than a
duplicate.
"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from trajectory import segment_timing, lspb_position, generate_segment_trajectory

# re-exported for the comparison scripts
__all__ = ["segment_timing", "lspb_position", "generate_segment_trajectory"]
