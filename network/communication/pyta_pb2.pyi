from task import task_pb2 as _task_pb2
from google.protobuf.internal import containers as _containers
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from typing import ClassVar as _ClassVar, Iterable as _Iterable, Mapping as _Mapping, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class taskList(_message.Message):
    __slots__ = ("taskRequestList", "pendingTaskList", "currentTaskList")
    TASKREQUESTLIST_FIELD_NUMBER: _ClassVar[int]
    PENDINGTASKLIST_FIELD_NUMBER: _ClassVar[int]
    CURRENTTASKLIST_FIELD_NUMBER: _ClassVar[int]
    taskRequestList: _containers.RepeatedCompositeFieldContainer[_task_pb2.taskInfo]
    pendingTaskList: _containers.RepeatedCompositeFieldContainer[_task_pb2.taskInfo]
    currentTaskList: _containers.RepeatedCompositeFieldContainer[_task_pb2.taskInfo]
    def __init__(self, taskRequestList: _Optional[_Iterable[_Union[_task_pb2.taskInfo, _Mapping]]] = ..., pendingTaskList: _Optional[_Iterable[_Union[_task_pb2.taskInfo, _Mapping]]] = ..., currentTaskList: _Optional[_Iterable[_Union[_task_pb2.taskInfo, _Mapping]]] = ...) -> None: ...

class allocatorResponse(_message.Message):
    __slots__ = ("requestResponseAvailable", "correspondingTaskStatus", "correspondingTaskIndex", "statusReason", "currentTaskAction")
    REQUESTRESPONSEAVAILABLE_FIELD_NUMBER: _ClassVar[int]
    CORRESPONDINGTASKSTATUS_FIELD_NUMBER: _ClassVar[int]
    CORRESPONDINGTASKINDEX_FIELD_NUMBER: _ClassVar[int]
    STATUSREASON_FIELD_NUMBER: _ClassVar[int]
    CURRENTTASKACTION_FIELD_NUMBER: _ClassVar[int]
    requestResponseAvailable: _containers.RepeatedScalarFieldContainer[bool]
    correspondingTaskStatus: _containers.RepeatedScalarFieldContainer[int]
    correspondingTaskIndex: _containers.RepeatedScalarFieldContainer[int]
    statusReason: _containers.RepeatedScalarFieldContainer[str]
    currentTaskAction: _containers.RepeatedScalarFieldContainer[int]
    def __init__(self, requestResponseAvailable: _Optional[_Iterable[bool]] = ..., correspondingTaskStatus: _Optional[_Iterable[int]] = ..., correspondingTaskIndex: _Optional[_Iterable[int]] = ..., statusReason: _Optional[_Iterable[str]] = ..., currentTaskAction: _Optional[_Iterable[int]] = ...) -> None: ...
