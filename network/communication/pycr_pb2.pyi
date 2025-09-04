from common import path_pb2 as _path_pb2
from common import globalpath_pb2 as _globalpath_pb2
from common import deadlock_pb2 as _deadlock_pb2
from google.protobuf.internal import containers as _containers
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from typing import ClassVar as _ClassVar, Iterable as _Iterable, Mapping as _Mapping, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class reservationInfo(_message.Message):
    __slots__ = ("agentPaths", "minReservation", "maxReservation", "id", "currentYaw", "agentOrientations", "agentType", "useExtendedSafetyAtEnd", "agentGlobalPaths", "agentGlobalOrientations", "agentPickedStatus")
    AGENTPATHS_FIELD_NUMBER: _ClassVar[int]
    MINRESERVATION_FIELD_NUMBER: _ClassVar[int]
    MAXRESERVATION_FIELD_NUMBER: _ClassVar[int]
    ID_FIELD_NUMBER: _ClassVar[int]
    CURRENTYAW_FIELD_NUMBER: _ClassVar[int]
    AGENTORIENTATIONS_FIELD_NUMBER: _ClassVar[int]
    AGENTTYPE_FIELD_NUMBER: _ClassVar[int]
    USEEXTENDEDSAFETYATEND_FIELD_NUMBER: _ClassVar[int]
    AGENTGLOBALPATHS_FIELD_NUMBER: _ClassVar[int]
    AGENTGLOBALORIENTATIONS_FIELD_NUMBER: _ClassVar[int]
    AGENTPICKEDSTATUS_FIELD_NUMBER: _ClassVar[int]
    agentPaths: _containers.RepeatedCompositeFieldContainer[_path_pb2.nodeNames]
    minReservation: _containers.RepeatedScalarFieldContainer[int]
    maxReservation: _containers.RepeatedScalarFieldContainer[int]
    id: _containers.RepeatedScalarFieldContainer[int]
    currentYaw: _containers.RepeatedScalarFieldContainer[float]
    agentOrientations: _containers.RepeatedCompositeFieldContainer[_path_pb2.orientationPath]
    agentType: _containers.RepeatedScalarFieldContainer[str]
    useExtendedSafetyAtEnd: _containers.RepeatedScalarFieldContainer[bool]
    agentGlobalPaths: _containers.RepeatedCompositeFieldContainer[_globalpath_pb2.nodeNames]
    agentGlobalOrientations: _containers.RepeatedCompositeFieldContainer[_globalpath_pb2.orientationGlobalPath]
    agentPickedStatus: _containers.RepeatedScalarFieldContainer[bool]
    def __init__(self, agentPaths: _Optional[_Iterable[_Union[_path_pb2.nodeNames, _Mapping]]] = ..., minReservation: _Optional[_Iterable[int]] = ..., maxReservation: _Optional[_Iterable[int]] = ..., id: _Optional[_Iterable[int]] = ..., currentYaw: _Optional[_Iterable[float]] = ..., agentOrientations: _Optional[_Iterable[_Union[_path_pb2.orientationPath, _Mapping]]] = ..., agentType: _Optional[_Iterable[str]] = ..., useExtendedSafetyAtEnd: _Optional[_Iterable[bool]] = ..., agentGlobalPaths: _Optional[_Iterable[_Union[_globalpath_pb2.nodeNames, _Mapping]]] = ..., agentGlobalOrientations: _Optional[_Iterable[_Union[_globalpath_pb2.orientationGlobalPath, _Mapping]]] = ..., agentPickedStatus: _Optional[_Iterable[bool]] = ...) -> None: ...

class numReservedNodes(_message.Message):
    __slots__ = ("numReservation", "startNodeNames", "id", "deadlocks")
    NUMRESERVATION_FIELD_NUMBER: _ClassVar[int]
    STARTNODENAMES_FIELD_NUMBER: _ClassVar[int]
    ID_FIELD_NUMBER: _ClassVar[int]
    DEADLOCKS_FIELD_NUMBER: _ClassVar[int]
    numReservation: _containers.RepeatedScalarFieldContainer[int]
    startNodeNames: _containers.RepeatedScalarFieldContainer[str]
    id: _containers.RepeatedScalarFieldContainer[int]
    deadlocks: _containers.RepeatedCompositeFieldContainer[_deadlock_pb2.agentsInDeadlock]
    def __init__(self, numReservation: _Optional[_Iterable[int]] = ..., startNodeNames: _Optional[_Iterable[str]] = ..., id: _Optional[_Iterable[int]] = ..., deadlocks: _Optional[_Iterable[_Union[_deadlock_pb2.agentsInDeadlock, _Mapping]]] = ...) -> None: ...
