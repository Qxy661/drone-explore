"""Backward-compatible shim — import from drone_explore.nodes."""
from drone_explore.nodes.visualizer_node import VisualizerNode, main

__all__ = ['VisualizerNode', 'main']
