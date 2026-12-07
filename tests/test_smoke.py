"""Smoke test: the environment has the core dependencies and the package imports."""


def test_imports():
    import cv2  # noqa: F401
    import numpy  # noqa: F401

    import src  # noqa: F401
