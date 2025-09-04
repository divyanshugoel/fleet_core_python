from common import node_pb2 as _node_pb2
from google.protobuf.internal import containers as _containers
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from typing import ClassVar as _ClassVar, Iterable as _Iterable, Mapping as _Mapping, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class nodeNames(_message.Message):
    __slots__ = ("name",)
    NAME_FIELD_NUMBER: _ClassVar[int]
    name: _containers.RepeatedScalarFieldContainer[str]
    def __init__(self, name: _Optional[_Iterable[str]] = ...) -> None: ...

class orientationGlobalPath(_message.Message):
    __slots__ = ("nodeYaws",)
    NODEYAWS_FIELD_NUMBER: _ClassVar[int]
    nodeYaws: _containers.RepeatedCompositeFieldContainer[_node_pb2.orientation]
    def __init__(self, nodeYaws: _Optional[_Iterable[_Union[_node_pb2.orientation, _Mapping]]] = ...) -> None: ...
