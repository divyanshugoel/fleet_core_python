from common import path_pb2 as _path_pb2
from common import deadlock_pb2 as _deadlock_pb2
from google.protobuf.internal import containers as _containers
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from typing import ClassVar as _ClassVar, Iterable as _Iterable, Mapping as _Mapping, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class shortestPaths(_message.Message):
    __slots__ = ("agentPaths", "numReservation", "maxReservation", "id", "replanned", "currentYaw", "agentOrientations")
    AGENTPATHS_FIELD_NUMBER: _ClassVar[int]
    NUMRESERVATION_FIELD_NUMBER: _ClassVar[int]
    MAXRESERVATION_FIELD_NUMBER: _ClassVar[int]
    ID_FIELD_NUMBER: _ClassVar[int]
    REPLANNED_FIELD_NUMBER: _ClassVar[int]
    CURRENTYAW_FIELD_NUMBER: _ClassVar[int]
    AGENTORIENTATIONS_FIELD_NUMBER: _ClassVar[int]
    agentPaths: _containers.RepeatedCompositeFieldContainer[_path_pb2.nodeNames]
    numReservation: _containers.RepeatedScalarFieldContainer[int]
    maxReservation: _containers.RepeatedScalarFieldContainer[int]
    id: _containers.RepeatedScalarFieldContainer[int]
    replanned: _containers.RepeatedScalarFieldContainer[bool]
    currentYaw: _containers.RepeatedScalarFieldContainer[int]
    agentOrientations: _containers.RepeatedCompositeFieldContainer[_path_pb2.orientationPath]
    def __init__(self, agentPaths: _Optional[_Iterable[_Union[_path_pb2.nodeNames, _Mapping]]] = ..., numReservation: _Optional[_Iterable[int]] = ..., maxReservation: _Optional[_Iterable[int]] = ..., id: _Optional[_Iterable[int]] = ..., replanned: _Optional[_Iterable[bool]] = ..., currentYaw: _Optional[_Iterable[int]] = ..., agentOrientations: _Optional[_Iterable[_Union[_path_pb2.orientationPath, _Mapping]]] = ...) -> None: ...

class numReservedNodes(_message.Message):
    __slots__ = ("numReservation", "id", "deadlockPairs")
    NUMRESERVATION_FIELD_NUMBER: _ClassVar[int]
    ID_FIELD_NUMBER: _ClassVar[int]
    DEADLOCKPAIRS_FIELD_NUMBER: _ClassVar[int]
    numReservation: _containers.RepeatedScalarFieldContainer[int]
    id: _containers.RepeatedScalarFieldContainer[int]
    deadlockPairs: _containers.RepeatedCompositeFieldContainer[_deadlock_pb2.agentPair]
    def __init__(self, numReservation: _Optional[_Iterable[int]] = ..., id: _Optional[_Iterable[int]] = ..., deadlockPairs: _Optional[_Iterable[_Union[_deadlock_pb2.agentPair, _Mapping]]] = ...) -> None: ...
