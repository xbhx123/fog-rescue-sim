#!/usr/bin/env python3
"""Render an isometric preview of outputs/assembly.stl with PyVista (headless).

    ~/cad-env/bin/python render_preview.py
"""
import os

import pyvista as pv

PROJECT_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.join(PROJECT_DIR, "outputs")

pv.OFF_SCREEN = True
mesh = pv.read(os.path.join(OUT_DIR, "assembly.stl"))
plotter = pv.Plotter(off_screen=True, window_size=(1600, 1100))
plotter.set_background("#eef1f5")
plotter.add_mesh(mesh, color="#b8c4d0", smooth_shading=False, show_edges=False)
plotter.view_isometric()
plotter.reset_camera()
plotter.camera.zoom(1.25)
plotter.add_axes(color="#333333", viewport=(0.03, 0.03, 0.16, 0.16))
plotter.show(screenshot=os.path.join(OUT_DIR, "model_preview.png"), auto_close=True)
print("saved", os.path.join(OUT_DIR, "model_preview.png"))
