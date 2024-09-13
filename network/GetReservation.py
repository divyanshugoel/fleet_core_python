# Copyright 2024 Addverb Technologies.
from typing import TYPE_CHECKING
import numpy as np
import os
import asyncio
from time import time
from mathTools.ConflictResolver import mtConflictResolver
from .common import deadlock_pb2 
from .communication import pycr_pb2
if TYPE_CHECKING:
    from network.PyServices import nwPyServicer

def getReservation(self: 'nwPyServicer', cppRequest, context):
    termSize = os.get_terminal_size()
    print('_' * termSize.columns)
    startTime = time()
    self.nwResetVariables()
    self.nwPrint("Received Reservation request")
    
    # Process the received data and return reply early if not valid
    self.nwProcessReceivedData(cppRequest)
    self.nwPrint("Data processing and logging successful!")

    # Create conflict resolver instance
    self.mConflictResolver = mtConflictResolver(params=self.mParams,
                                            shortestPaths=self.mGlobalShortestPathNames, 
                                            pathHistoryLower=self.mPathHistoryLower,
                                            pathHistoryUpper=self.mPathHistoryUpper, 
                                            agentIds = self.mListOfAgentIds,
                                            agentTypes=self.mListOfAgentTypes,
                                            footPrintViolatedDict = self.mFootPrintViolatedLib,
                                            agentOrientation=self.mGlobalOrientationPathInfo)
    # Call conflict resolver
    self.mReservedPathIndices, self.mDeadlockPairs = self.mConflictResolver.mtBuildAndSolveProblem()
    
    # Build cpp reply
    reply = self.nwBuildReply()

    self.mTotalTimeArr.append(int(1000*(time()-startTime)))
    if len(self.mTotalTimeArr) > 1000:
        self.mTotalTimeArr.pop(0)
        
    # Print optimization stat
    if self.mVerbose == 2:
        self.nwPrint("Total cpp request process time (ms): " +
                str(round(sum(self.mTotalTimeArr)/len(self.mTotalTimeArr), 2)))
    self.nwPrint("Reservation request processed and logging reply.")
    return reply

def nwProcessReceivedData(self: 'nwPyServicer', cppRequest):

    self.mListOfAgentIds = cppRequest.id
    self.mListOfRobotYaw = cppRequest.currentYaw
    self.mGlobalShortestPathNames = [agentPath.name for agentPath in cppRequest.agentPaths]
    self.mGlobalOrientationPathInfo = [[[str(int(value)) if value != -100 else 'Rotation' for value in nodeYaw.value] for nodeYaw in orientationPath.nodeYaws] for orientationPath in cppRequest.agentOrientations]
    self.mPathHistoryUpper = [min(maxReservation, len(agentPath.name)) for maxReservation, agentPath in zip(cppRequest.maxReservation, cppRequest.agentPaths)]
    self.mPathHistoryLower = [min(minReservation, len(agentPath.name)) for minReservation, agentPath in zip(cppRequest.minReservation, cppRequest.agentPaths)]
    self.mListOfAgentTypes = cppRequest.agentType

    for receivedTypes in set(self.mListOfAgentTypes):
        if receivedTypes not in self.mKnownRobotTypes:
            self.nwPrint("Unknown agent/robot type sent!!", True)
            return self.nwBuildReply(True)
    
    i = 0
    for path, orientationPath in zip(self.mGlobalShortestPathNames, self.mGlobalOrientationPathInfo):
        if len(path) != len(orientationPath):
            self.nwPrint("Dimension mismatch agent path and orientation path " + str(self.mListOfAgentIds[i]), True)
            return self.nwBuildReply(True)
        if len(path) == 0 or len(orientationPath) == 0:
            self.nwPrint("Path length zero: Agent " + str(self.mListOfAgentIds[i]), True)
            return self.nwBuildReply(True)
        i += 1
    

    for id, agentPath in zip(cppRequest.id, cppRequest.agentPaths):
        # Check if the start node is in mAgentStartDict and print a warning if necessary
        if agentPath.name[0] in self.mAgentStartDict:
            if len(self.mAgentStartDict[agentPath.name[0]]) > 1:
                self.nwPrint("Multiple agents have the same start node. Here are the ids: " + str(self.mAgentStartDict[agentPath.name[0]]))

        # Append the id to the mAgentStartDict
        self.mAgentStartDict.setdefault(agentPath.name[0], []).append(id)

        # Update mAgentPresentDict if cleared
        if self.mAgentPresentDictCleared:
            self.mAgentPresentDict[agentPath.name[0]] = id
            self.mAgentPresentDict[agentPath.name[-1]] = id
        

    self.mPathHistoryLower = np.asarray(self.mPathHistoryLower).reshape(-1, 1)
    self.mPathHistoryUpper = np.asarray(self.mPathHistoryUpper).reshape(-1, 1)
    asyncio.run(self.nwAsyncLogRequest(cppRequest))

def nwBuildReply(self: 'nwPyServicer', returnPreviousSolution=False):
    # Append optimization time of conflict resolver
    if self.mConflictResolver.mSolutionFeasible != "infeasible" and returnPreviousSolution is False:
        self.nwPrint("Solving the optimization problem successful!")
    else:
        self.nwPrint("Problem infeasible")
        self.mReservedPathIndices = self.mPathHistoryLower
        
    # Rely to request
    reply = pycr_pb2.numReservedNodes()  
    for id, sol in zip(self.mListOfAgentIds, self.mReservedPathIndices):
        reply.numReservation.append(int(sol))
        reply.id.append(id)
    
    # Give alternative goals for deadlock resolution
    for pair, pathList in self.mDeadlockPairs.items():
        deadlockPair = deadlock_pb2.agentPair()
        deadlockPair.agentA = pair[0]
        deadlockPair.agentB = pair[1]
        deadlockPair.subTaskA, deadlockPair.subTaskB = self.reassignGoal(pair, pathList[0], pathList[1])
        reply.deadlockPairs.append(deadlockPair)

    asyncio.run(self.nwAsyncLogReply(reply))
    return reply
