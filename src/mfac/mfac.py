from functools import wraps
import inspect


def _auto_assign(func):
    """
    Wrap an ``__init__`` so that all of its parameters (including defaults)
    are assigned as attributes of the instance before the body runs.
    """
    signature = inspect.signature(func)

    @wraps(func)
    def wrapper(self, *args, **kwargs):
        bound = signature.bind(self, *args, **kwargs)
        bound.apply_defaults()
        for name, value in list(bound.arguments.items())[1:]:
            setattr(self, name, value)
        func(self, *args, **kwargs)

    return wrapper


class MFACInterface:
    def __init__(self):
        pass

    def run(self):
        pass

    @classmethod
    def initializer(cls, func):
        """
        Automatically assigns the parameters.
        """
        return _auto_assign(func)


class PlantInterface:
    def __init__(self):
        pass

    def reset(self):
        pass

    def step(self, u):
        pass

    def predict(self, u):
        pass

    def render(self, mode):
        pass

    def observe(self, window):
        pass

    @classmethod
    def initializer(cls, func):
        """
        Automatically assigns the parameters.
        """
        return _auto_assign(func)
