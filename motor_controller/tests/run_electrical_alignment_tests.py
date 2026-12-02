"""Compatibility entry point: alignment now executes through the real FSM."""
from pathlib import Path
import runpy
runpy.run_path(str(Path(__file__).with_name("run_alignment_fsm_tests.py")), run_name="__main__")
