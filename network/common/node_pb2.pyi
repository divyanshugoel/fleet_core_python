from google.protobuf.internal import containers as _containers
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from typing import ClassVar as _ClassVar, Iterable as _Iterable, Optional as _Optional

DESCRIPTOR: _descriptor.FileDescriptor

class orientation(_message.Message):
    __slots__ = ("yaw",)
    YAW_FIELD_NUMBER: _ClassVar[int]
    yaw: _containers.RepeatedScalarFieldContainer[str]
    def __init__(self, yaw: _Optional[_Iterable[str]] = ...) -> None: ...
