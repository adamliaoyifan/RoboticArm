"""Deterministic paired release offsets for the N3 physics probe."""

from dataclasses import dataclass
import hashlib
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from .actions import Action


@dataclass(frozen=True)
class Release:
    layout: str
    order: str
    seed: int

    @property
    def key(self) -> str:
        return f'{self.layout}/{self.order}/{self.seed}/1'

    @property
    def offset_mm(self) -> tuple[int, int]:
        x, y = hashlib.sha256(self.key.encode('utf-8')).digest()[:2]
        return x % 11 - 5, y % 11 - 5

    def action(self, actions: tuple['Action', ...]) -> 'Action':
        # For F3 exercise both prescribed first actions. No policy is involved.
        choices = [a for a in actions if a.layout == self.layout]
        index = 1 if self.layout == 'F3' and self.order == 'B' else 0
        dx, dy = self.offset_mm
        return choices[index].shifted(dx/1000, dy/1000)


def schedule(tune: bool) -> list[Release]:
    seeds = range(32, 36) if tune else range(32)
    rows = [Release(layout, order, seed)
            for seed in seeds for order in ('A', 'B') for layout in ('F0', 'F1', 'F2', 'F3')]
    # Each tuning repetition has a full batch even at the largest width.
    return rows * 4 if tune else rows
