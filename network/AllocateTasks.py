# Copyright 2024 Addverb Technologies.
from typing import TYPE_CHECKING
from enum import IntEnum
from .communication import pyta_pb2
if TYPE_CHECKING:
    from network.PyServices import nwPyServicer

def allocateTasks(self: 'nwPyServicer', cppRequest, context):

    self.mPendingTaskList = cppRequest.pendingTaskList
    self.mTaskRequestList = cppRequest.taskRequestList
    self.mCurrentTaskList = cppRequest.currentTaskList
    
    destinationOccupiedDict = {}
    for currentTask in self.mCurrentTaskList:
        destinationOccupiedDict[currentTask.destination] = currentTask.id
    if self.mUseAgentPresentDictInTA:
        destinationOccupiedDict.update(self.mAgentPresentDict)

    reply = pyta_pb2.allocatorResponse()
    for pendingTask in self.mTaskRequestList:
        reply.requestResponseAvailable.append(False)
        reply.correspondingTaskStatus.append(nwTaskStatus.NONE)
        reply.correspondingTaskIndex.append(-100)
        reply.statusReason.append("")

    for indexR, taskRequest in enumerate(self.mTaskRequestList):
        for indexP, pendingTask in enumerate(self.mPendingTaskList):
            
            if taskRequest.id != pendingTask.id:
                continue
    
            if pendingTask.source == "":           
                self.nwPrint("Task is rejected as source location not found")         
                reply.requestResponseAvailable[indexR] = True
                reply.correspondingTaskStatus[indexR] = nwTaskStatus.REJECT
                reply.correspondingTaskIndex[indexR] = indexP
                reply.statusReason[indexR] = "Source_Location_Not_Found"
                continue

            if pendingTask.source != taskRequest.source:
                self.nwPrint("Task is rejected as source location not matching")
                reply.requestResponseAvailable[indexR] = True
                reply.correspondingTaskStatus[indexR] = nwTaskStatus.REJECT
                reply.correspondingTaskIndex[indexR] = indexP
                reply.statusReason[indexR] = "Source_Location_Mismatch_Robot"
                continue

            if pendingTask.destination == "":
                self.nwPrint("Task is rejected as destination location not found")
                reply.requestResponseAvailable[indexR] = True
                reply.correspondingTaskStatus[indexR] = nwTaskStatus.REJECT
                reply.correspondingTaskIndex[indexR] = indexP
                reply.statusReason[indexR] = "Destination_Location_Not_Found"
                continue

            if pendingTask.source == taskRequest.source:
                reply.requestResponseAvailable[indexR] = True
                reply.correspondingTaskIndex[indexR] = indexP

                if pendingTask.destination in destinationOccupiedDict and taskRequest.id != self.mAgentPresentDict.get(pendingTask.destination): 
                    self.nwPrint(f"Task is rejected as destination location is busy {pendingTask.destination}")
                    reply.correspondingTaskStatus[indexR] = nwTaskStatus.NOT_ASSIGNED
                    reply.statusReason[indexR] = f"Destination_Location_Is_Busy: {pendingTask.destination}"
                    break

                self.nwPrint("Task is allocated successfully")
                reply.correspondingTaskStatus[indexR] = nwTaskStatus.ASSIGNED
                reply.statusReason[indexR] = "Task_Allocated_Successfully"
                destinationOccupiedDict[pendingTask.destination] = taskRequest.id
                break

    self.mAgentPresentDict = {}
    self.mAgentPresentDictCleared = True and self.mUseAgentPresentDictInTA
    self.nwPrint("gRPC request processed")
    return reply

class nwTaskStatus(IntEnum):
    NOT_ASSIGNED = 0,
    ACCEPTED = 1,
    ASSIGNED = 2,
    PICKED = 3,
    COMPLETED = 4,
    CANCELLED = 5,
    FAILED = 6,
    ON_HOLD = 7,
    REJECT = 8,
    MID_LOCATION_UPDATE = 9,
    TASK_QUEUED = 10,
    LOADING_FAILURE = 11,
    DROPPED_WITH_MODIFIED_DEST = 12,
    UNLOADING_FAILURE_ERROR = 13,
    MANUALLY_CONFIRMED = 14,
    NONE = 15

