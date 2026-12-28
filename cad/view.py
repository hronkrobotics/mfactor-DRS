"""Small helpers: tessellate build123d shapes and render them off screen."""
import numpy as np
import pyvista as pv

pv.OFF_SCREEN = True
PALETTE = ["#4477AA", "#EE6677", "#228833", "#CCBB44", "#66CCEE", "#AA3377", "#EE8866", "#44BB99", "#BBBBBB"]


def poly(v, t):
    v, t = np.asarray(v, float), np.asarray(t, int)
    return pv.PolyData(v, np.hstack([np.full((len(t), 1), 3), t]).ravel())


def tess(shape, tol=0.3, ang=0.3):
    v, t = shape.tessellate(tol, ang)
    return np.array([(p.X, p.Y, p.Z) for p in v]), np.array(t)


def render(items, path, view, up=(0, 0, 1), focus=None, zoom=1.0, size=(1800, 1100), edges=True, parallel=True, extent=None):
    """items: list of (polydata, colour, opacity)"""
    pl = pv.Plotter(off_screen=True, window_size=size)
    pl.set_background("white")
    for m, c, o in items:
        pl.add_mesh(m, color=c, opacity=o, smooth_shading=False, specular=0.2)
        if edges:
            e = m.extract_feature_edges(35, boundary_edges=False, non_manifold_edges=False, manifold_edges=False)
            if e.n_points:
                pl.add_mesh(e, color="#222222", line_width=1, opacity=min(1, o + 0.2))
    b = np.array([m.bounds for m, _, _ in items])
    c = np.array([(b[:, 0].min() + b[:, 1].max()) / 2, (b[:, 2].min() + b[:, 3].max()) / 2, (b[:, 4].min() + b[:, 5].max()) / 2]) if focus is None else np.array(focus, float)
    d = np.array(view, float); d /= np.linalg.norm(d)
    pl.camera_position = [tuple(c + d * 6000), tuple(c), up]
    if parallel:
        pl.enable_parallel_projection()
    if extent:
        pl.camera.parallel_scale = extent / 2
    else:
        pl.reset_camera(); pl.camera.zoom(zoom)
    pl.screenshot(str(path)); pl.close()
