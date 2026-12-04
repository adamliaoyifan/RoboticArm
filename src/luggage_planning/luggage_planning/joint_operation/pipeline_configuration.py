"""One configuration boundary for repeated-work elimination experiments."""
from dataclasses import dataclass


@dataclass(frozen=True)
class PipelineConfiguration:
    mode: str = 'reference'

    def __post_init__(self):
        if self.mode not in ('reference', 'deduplicated', 'prefetched'):
            raise ValueError('UNKNOWN_OPERATION_PIPELINE_MODE')

    @property
    def reuse(self):
        return self.mode != 'reference'

    @property
    def prefetch(self):
        return self.mode == 'prefetched'
