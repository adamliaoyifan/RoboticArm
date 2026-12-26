"""V2 frozen known box sizes, with independent directed and automatic requests."""
import csv
from hashlib import sha256
from pathlib import Path


INNER = (1.2, 1.2, 1.58)
DIRECTIONS = tuple((face, yaw) for face, first in (
    ('WDH', 0), ('DWH', 90), ('WHD', 0), ('HWD', 90)) for yaw in (first, first+180))
AUTO = ('auto', None)
CASES_SHA256 = '09526e431107d05f3a358cb4f1aa679466bf4033eb0fed8d7689ab6fd2b7c43e'


def sizes():
    path = Path(__file__).with_name('CASES.csv')
    if sha256(path.read_bytes()).hexdigest() != CASES_SHA256:
        raise ValueError('SIZE_MANIFEST_CHANGED')
    with path.open() as stream:
        return {name: tuple(int(mm)/1000 for mm in xyz)
                for name, *xyz in list(csv.reader(stream))[1:]}
