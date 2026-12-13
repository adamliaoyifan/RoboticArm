import numpy as np
def _components(mask):
    """4-connected native free-cell components using row-run union, no scipy."""
    parent, sizes, previous = [], [], []
    def root(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index
    for row in mask:
        changes = np.diff(np.r_[False, row, False].astype(np.int8))
        runs = []
        for first, stop in zip(np.flatnonzero(changes == 1), np.flatnonzero(changes == -1)):
            index = len(parent); parent.append(index); sizes.append(int(stop-first))
            for pfirst, pstop, other in previous:
                if pfirst >= stop: break
                if pstop <= first: continue
                a, b = root(index), root(other)
                if a != b: parent[b] = a; sizes[a] += sizes[b]
            runs.append((first, stop, index))
        previous = runs
    components = [sizes[i] for i in range(len(parent)) if root(i) == i]
    return max(components, default=0), len(components)
