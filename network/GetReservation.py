# Copyright 2024 Addverb Technologies.
from typing import TYPE_CHECKING
import numpy as np
import datetime
import asyncio
import grpc
import time
import math

from copy import deepcopy
from mathTools.ConflictResolver import mtConflictResolver
from .common import deadlock_pb2
from .communication import pycr_pb2
if TYPE_CHECKING:
    from network.PyServices import nwPyServicer

def getReservation(self: 'nwPyServicer', cppRequest, context):

    sceneReady = self.nwSyncScene()

    def isSubList(partialList, fullList):
        m = len(partialList)
        n = len(fullList)
        if m == 0:
            return False
        for i in range(n-m+1):
            if fullList[i:i+m] == partialList:
                return True
        return False

    startTime = time.time()
    self.mRequestTimeStamp = datetime.datetime.now().isoformat(timespec='milliseconds').replace('T', ' ').replace(':', '_')

    for i, gPath in enumerate(self.mGlobalPathNames):
        self.mPrevGlobalPathNames[self.mListOfAgentIds[i]] = deepcopy(gPath)

    self.nwResetVariables()
    self.nwPrint(">>>>> Received Reservation request", self.mRequestTimeStamp)

    # Process the received data and return reply early if not valid
    invalidInput = self.nwProcessReceivedData(cppRequest)
    self.nwPrint("Data processing complete!", self.mRequestTimeStamp)

    self.mPrevGlobalPathChanged = {agentId : False for agentId in self.mListOfAgentIds}

    for id, prevGlobalPath in self.mPrevGlobalPathNames.items():
            listOfAgentIds = list(self.mListOfAgentIds)
            if id in listOfAgentIds:
                agentIdx = int(listOfAgentIds.index(id))
                currGlobalPath = self.mGlobalPathNames[agentIdx]
                if prevGlobalPath != currGlobalPath:
                    self.mPrevGlobalPathChanged[id] = True
                if isSubList(currGlobalPath, prevGlobalPath) or isSubList(prevGlobalPath, currGlobalPath):
                    self.mPrevGlobalPathChanged[id] = False

    shouldCompute = not invalidInput and sceneReady
    if shouldCompute:
        # Create conflict resolver instance
        self.mConflictResolver = mtConflictResolver(params=self.mParams,
                                                    shortestPaths=self.mShortestPathNames,
                                                    globalPaths=self.mGlobalPathNames,
                                                    pathHistoryLower=self.mPathHistoryLower,
                                                    pathHistoryUpper=self.mPathHistoryUpper,
                                                    agentIds=self.mListOfAgentIds,
                                                    agentTypes=self.mListOfAgentTypes,
                                                    footPrintViolatedDict=self.mFootPrintViolatedLib,
                                                    forcedFootPrintNodesSet=self.mForcedFootPrintNodesSet,
                                                    forcedZonesSet=self.mForcedZonesSet,
                                                    forcedPathsList=self.mForcedPathsList,
                                                    agentOrientation=self.mShortestPathOrientationInfo,
                                                    useExtendedSafety=self.mUseExtendedSafetyAtEnd,
                                                    zoneDict=self.mScene.mGraph.mZoneDict,
                                                    agentPickedStatus=self.mAgentPickedStatus,
                                                    prevGlobalPathChanged=self.mPrevGlobalPathChanged,
                                                    conflictingPathDict=self.mConflictingPathsDict,
                                                    agentGlobalPathOrientation=self.mGlobalPathOrientationInfo,
                                                    graph=self.mScene.mGraph)
        # Call conflict resolver
        self.mReservedPathIndices, self.mDeadlocks, self.mNRDReasons, self.mZoneSolutionDict, self.mConflictingPathsDict, self.mLogDataPrint = self.mConflictResolver.mtBuildAndSolveProblem()

    # Build cpp reply
    reply = self.nwBuildReply(not shouldCompute)

    for reason in self.mNRDReasons:
        self.nwPrint(reason, "", False, False, True)

    for print in self.mLogDataPrint:
        self.nwPrint(print, "", False, False, False, True)

    for deadlock in self.mDeadlocks:
        deadlockStr = ' '.join([str(x) for x in deadlock])
        self.nwPrint(f"Deadlock involving agents: {deadlockStr}", "", False, True)

    if not sceneReady:
        self.nwPrint("Scene has changed, waiting for footPrintLib to be re-computed", self.mRequestTimeStamp, False, True)

    # Print total Constraints computational time for each request
    self.nwPrint(f"Total Constraints computational time for each request (ms): {self.mConflictResolver.mTotalComputationalTime}", self.mRequestTimeStamp)

    self.mTotalTimeArr.append(int(1000*(time.time()-startTime)))
    if len(self.mTotalTimeArr) > 1000:
        self.mTotalTimeArr.pop(0)

    # Return nothing if context is inactive
    if not context.is_active():
        self.nwPrint("Context is inactive. Returned None.", self.mRequestTimeStamp, True, True)
        context.abort(grpc.StatusCode.DEADLINE_EXCEEDED, "Deadline exceeded. Aborting.")
        return

    # Print optimization stat
    self.nwPrint("Total cpp request process time (ms): " + str(round(int(1000*(time.time()-startTime)), 2)), self.mRequestTimeStamp)

    # Log request and reply
    if self.mLogData:
        asyncio.run(self.nwAsyncLogRequestReply(cppRequest, reply))
    self.nwPrint("<<<<< Reservation request processed and logging reply.", self.mRequestTimeStamp)
    return reply

def nwProcessReceivedData(self: 'nwPyServicer', cppRequest):

    self.mListOfAgentIds = cppRequest.id
    self.mListOfRobotYaw = cppRequest.currentYaw
    self.mShortestPathNames = [agentPath.name for agentPath in cppRequest.agentPaths]
    self.mShortestPathOrientationInfo = [[[str(int(math.floor(value))) if value != -100 else 'Rotation' for value in nodeYaw.value] for nodeYaw in orientationPath.nodeYaws] for orientationPath in cppRequest.agentOrientations]
    self.mGlobalPathNames = [agentPath.name for agentPath in cppRequest.agentGlobalPaths]
    self.mGlobalPathOrientationInfo = [[[str(int(math.floor(value))) if value != -100 else 'Rotation' for value in nodeYaw.value] for nodeYaw in orientationGlobalPath.nodeYaws] for orientationGlobalPath in cppRequest.agentGlobalOrientations]
    self.mPathHistoryUpper = [min(maxReservation, len(agentPath.name)) for maxReservation, agentPath in zip(cppRequest.maxReservation, cppRequest.agentPaths)]
    self.mPathHistoryLower = [min(minReservation, len(agentPath.name)) for minReservation, agentPath in zip(cppRequest.minReservation, cppRequest.agentPaths)]
    self.mListOfAgentTypes = cppRequest.agentType
    self.mUseExtendedSafetyAtEnd = cppRequest.useExtendedSafetyAtEnd
    self.mAgentPickedStatus = cppRequest.agentPickedStatus

    for receivedType in set(self.mListOfAgentTypes):
        if receivedType not in self.mKnownRobotTypes:
            self.nwPrint(f'Unknown agent/robot type {receivedType} sent!!', self.mRequestTimeStamp, False, True)
            return True

    tempSet = set()
    tempSet.add(len(self.mListOfAgentIds))
    tempSet.add(len(self.mListOfRobotYaw))
    tempSet.add(len(self.mListOfAgentTypes))
    tempSet.add(len(self.mUseExtendedSafetyAtEnd))
    if len(tempSet) > 1:
        self.nwPrint("Dimension mismatch. Check agent ids, type, yaws, use extended safety ", True, True)
        return True
    if list(tempSet)[0] == 0:
        self.nwPrint("Empty. Check agent ids, type, yaws, use extended safety ", True, True)
        return True

    i = 0
    for path, orientationPath in zip(self.mShortestPathNames, self.mShortestPathOrientationInfo):
        if len(path) != len(orientationPath):
            self.nwPrint("Dimension mismatch agent path and orientation path " + str(self.mListOfAgentIds[i]), self.mRequestTimeStamp, True, True)
            return True
        if len(path) == 0 or len(orientationPath) == 0:
            self.nwPrint("Path length zero: Agent " + str(self.mListOfAgentIds[i]), self.mRequestTimeStamp, True, True)
            return True
        if len(path) != len(set(path)):
            self.nwPrint("Duplicate elements in path: Agent " + str(self.mListOfAgentIds[i]), self.mRequestTimeStamp, True, True)
            return True
        i += 1

    for id, agentPath in zip(cppRequest.id, cppRequest.agentPaths):
        # Check if the start node is in mAgentStartDict and print a warning if necessary
        if agentPath.name[0] in self.mAgentStartDict:
            if len(self.mAgentStartDict[agentPath.name[0]]) > 1:
                self.nwPrint("Multiple agents have the same start node. Here are the ids: " + str(self.mAgentStartDict[agentPath.name[0]]),
                             self.mRequestTimeStamp, True, True)
                return True

        # Append the id to the mAgentStartDict
        self.mAgentStartDict.setdefault(agentPath.name[0], []).append(id)

        # Update mAgentPresentDict if cleared
        if self.mAgentPresentDictCleared:
            self.mAgentPresentDict[agentPath.name[0]] = id
            self.mAgentPresentDict[agentPath.name[-1]] = id

    self.mPathHistoryLower = np.asarray(self.mPathHistoryLower).reshape(-1, 1)
    self.mPathHistoryUpper = np.asarray(self.mPathHistoryUpper).reshape(-1, 1)
    return False

def nwBuildReply(self: 'nwPyServicer', returnPreviousSolution=False):
    # Append optimization time of conflict resolver
    if self.mConflictResolver.mSolutionFeasible != "infeasible" and returnPreviousSolution is False:
        self.nwPrint("Solving the optimization problem successful!", self.mRequestTimeStamp)
    else:
        self.nwPrint("Problem infeasible or invalid input", self.mRequestTimeStamp, True, True)
        self.mReservedPathIndices = self.mPathHistoryLower

    # Reply to request
    reply = pycr_pb2.numReservedNodes()
    for id, sol, agentPath in zip(self.mListOfAgentIds, self.mReservedPathIndices, self.mShortestPathNames):
        reply.numReservation.append(int(sol))
        reply.id.append(id)
        reply.startNodeNames.append(agentPath[0])

    for dl in self.mDeadlocks:
        deadlock = deadlock_pb2.agentsInDeadlock()
        for x in dl:
            deadlock.agents.append(x)
        reply.deadlocks.append(deadlock)

    return reply
