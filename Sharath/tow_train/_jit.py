"""Numba when it is installed, plain Python when it is not (same answers, slower)."""
try:
    from numba import njit as _njit

    def jit(f):
        return _njit(cache=True)(f)
except ImportError:  # pragma: no cover
    def jit(f):
        return f
