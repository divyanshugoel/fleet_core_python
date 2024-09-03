from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from typing import ClassVar as _ClassVar, Optional as _Optional

DESCRIPTOR: _descriptor.FileDescriptor

class taskInfo(_message.Message):
    __slots__ = ("id", "source", "destination", "status")
    ID_FIELD_NUMBER: _ClassVar[int]
    SOURCE_FIELD_NUMBER: _ClassVar[int]
    DESTINATION_FIELD_NUMBER: _ClassVar[int]
    STATUS_FIELD_NUMBER: _ClassVar[int]
    id: int
    source: str
    destination: str
    status: int
    def __init__(self, id: _Optional[int] = ..., source: _Optional[str] = ..., destination: _Optional[str] = ..., status: _Optional[int] = ...) -> None: ...
