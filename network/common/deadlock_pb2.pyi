from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from typing import ClassVar as _ClassVar, Optional as _Optional

DESCRIPTOR: _descriptor.FileDescriptor

class agentPair(_message.Message):
    __slots__ = ("agentA", "agentB", "subTaskA", "subTaskB")
    AGENTA_FIELD_NUMBER: _ClassVar[int]
    AGENTB_FIELD_NUMBER: _ClassVar[int]
    SUBTASKA_FIELD_NUMBER: _ClassVar[int]
    SUBTASKB_FIELD_NUMBER: _ClassVar[int]
    agentA: int
    agentB: int
    subTaskA: str
    subTaskB: str
    def __init__(self, agentA: _Optional[int] = ..., agentB: _Optional[int] = ..., subTaskA: _Optional[str] = ..., subTaskB: _Optional[str] = ...) -> None: ...
