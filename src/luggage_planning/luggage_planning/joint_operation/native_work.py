"""Resumable native-call boundaries; budget remains with SearchSchedule."""
from dataclasses import dataclass


@dataclass(frozen=True)
class SearchPause:
    reason: str


@dataclass(frozen=True)
class NativeWork:
    stage: str
    function: object
    args: tuple
    kwargs: dict
    budget_s: float

    def run(self, *, deadline=None, extra_kwargs=None):
        kwargs = self.kwargs
        if deadline is not None:
            kwargs = dict(kwargs, deadline=min(kwargs['deadline'], deadline))
        if extra_kwargs:
            kwargs = dict(kwargs, **extra_kwargs)
        return self.function(*self.args, **kwargs)


def native_work(stage, function, *args, **kwargs):
    owner = getattr(function, '__self__', None)
    budget = getattr(owner, 'max_query_s', getattr(owner, 'max_edge_s', 2.))
    return NativeWork(stage, function, args, kwargs, budget)


def complete_work(iterator):
    """Legacy serial adapter: exactly the original calls, arguments and order."""
    response = None
    try:
        while True:
            request = iterator.send(response)
            response = request.run()
    except StopIteration as result:
        return result.value
    finally:
        iterator.close()
