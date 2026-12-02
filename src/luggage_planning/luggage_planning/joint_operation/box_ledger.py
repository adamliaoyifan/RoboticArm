"""Arrival identity and terminal loading receipts; independent of scene ownership.

A release alone is not LOADED. A removal request alone is not SKIPPED.
Measured dimensions are diagnostic; scoring-side artifact dimensions never
enter this online ledger or its consumers.
"""
from dataclasses import asdict, dataclass
from enum import Enum
import math


class BoxDisposition(str, Enum):
    LOADED = 'LOADED'
    SKIPPED = 'SKIPPED'
    FAULT = 'FAULT'


@dataclass(frozen=True)
class BoxReceipt:
    arrival_id: str
    index: int
    disposition: BoxDisposition
    receipt_id: str
    reason: str
    physical_placed: bool = False
    withdrawal_confirmed: bool = False
    observation_confirmed: bool = False
    motion_terminal: bool = False
    empty_confirmed: bool = False
    pickup_clear_confirmed: bool = False
    removal_receipt: str = ''
    recovery_receipt: str = ''
    measured_dimensions: tuple = ()

    def __post_init__(self):
        object.__setattr__(self,'disposition',BoxDisposition(self.disposition))
        object.__setattr__(self,'measured_dimensions',tuple(self.measured_dimensions))
        if (not all(isinstance(v,str) and v.strip() for v in
                    (self.arrival_id,self.receipt_id,self.reason))
                or type(self.index) is not int or self.index < 1):
            raise ValueError('EXPLICIT_BOX_RECEIPT_IDENTITY_REQUIRED')
        for name in ('physical_placed','withdrawal_confirmed','observation_confirmed',
                     'motion_terminal','empty_confirmed','pickup_clear_confirmed'):
            if type(getattr(self,name)) is not bool:
                raise ValueError('BOOLEAN_BOX_RECEIPT_EVIDENCE_REQUIRED')
        if self.measured_dimensions and (len(self.measured_dimensions)!=3 or any(
                type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in self.measured_dimensions)):
            raise ValueError('VALID_MEASURED_DIMENSIONS_REQUIRED')
        if self.disposition is BoxDisposition.LOADED and not all((self.physical_placed,
                self.withdrawal_confirmed,self.observation_confirmed,self.motion_terminal,self.empty_confirmed)):
            raise ValueError('LOADED_REQUIRES_COMPLETE_PLACEMENT_WITHDRAWAL_CONFIRMATION')
        if self.disposition is BoxDisposition.SKIPPED and (self.physical_placed or not all((
                self.motion_terminal,self.empty_confirmed,self.pickup_clear_confirmed,self.removal_receipt))):
            raise ValueError('SKIPPED_REQUIRES_EMPTY_TERMINAL_AND_CONFIRMED_REMOVAL')


class BoxLedger:
    def __init__(self):
        self.presented, self.receipts = {}, {}

    def present(self,arrival_id,index):
        if not isinstance(arrival_id,str) or not arrival_id or type(index) is not int or index<1:
            raise ValueError('ARRIVAL_IDENTITY_REQUIRED')
        if arrival_id in self.presented:
            if self.presented[arrival_id]!=index:raise ValueError('ARRIVAL_IDENTITY_REBOUND')
            return False
        if index in self.presented.values():raise ValueError('DUPLICATE_ARRIVAL_INDEX')
        self.presented[arrival_id]=index
        return True

    def record(self,receipt):
        if type(receipt) is not BoxReceipt or self.presented.get(receipt.arrival_id)!=receipt.index:
            raise ValueError('RECEIPT_REQUIRES_PRESENTED_ARRIVAL')
        previous=self.receipts.get(receipt.arrival_id)
        if previous is not None:
            if previous!=receipt:raise ValueError('CONFLICTING_TERMINAL_BOX_RECEIPT')
            return False
        if any(row.receipt_id==receipt.receipt_id for row in self.receipts.values()):
            raise ValueError('RECEIPT_ID_REUSED_FOR_DIFFERENT_ARRIVAL')
        self.receipts[receipt.arrival_id]=receipt
        return True

    def report(self):
        rows=sorted(self.receipts.values(),key=lambda row:row.index)
        loaded=[row for row in rows if row.disposition is BoxDisposition.LOADED]
        return dict(schema='arrival-box-ledger-v1',presented=len(self.presented),processed=len(rows),
            loaded=len(loaded),skipped=sum(row.disposition is BoxDisposition.SKIPPED for row in rows),
            fault=sum(row.disposition is BoxDisposition.FAULT for row in rows),
            loaded_indices=[row.index for row in loaded],
            physical_placed_incomplete=sum(row.physical_placed and row.disposition is not BoxDisposition.LOADED
                                           for row in rows),
            measured_loaded_volume_m3=(sum(math.prod(row.measured_dimensions) for row in loaded)
                if all(row.measured_dimensions for row in loaded) else None),
            arrivals=[dict(arrival_id=name,index=index) for name,index in
                      sorted(self.presented.items(),key=lambda pair:pair[1])],
            receipts=[asdict(row) for row in rows])
