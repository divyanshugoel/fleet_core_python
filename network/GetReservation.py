# Copyright 2024 Addverb Technologies.
from typing import TYPE_CHECKING
import numpy as np
from time import time
from mathTools.ConflictResolver import mtConflictResolver
from .common import deadlock_pb2 
from .communication import pycr_pb2
if TYPE_CHECKING:
    from network.PyServices import nwPyServicer

def getReservation(self: 'nwPyServicer', cppRequest, context):
    
    startTime = time()
    self.nwResetVariables()
    self.nwPrint("Received Reservation request")

    self.mListOfAgentIds = cppRequest.id
    self.mListOfRobotYaw = cppRequest.currentYaw
    self.mGlobalShortestPathNames = [agentPath.name for agentPath in cppRequest.agentPaths]
    self.mGlobalOrientationPathInfo = [[nodeYaw.yaw for nodeYaw in orientationPath.nodeYaws] for orientationPath in cppRequest.agentOrientations]
    self.mPathHistoryUpper = [min(maxReservation + 1, len(agentPath.name)) for maxReservation, agentPath in zip(cppRequest.maxReservation, cppRequest.agentPaths)]
    self.mPathHistoryLower = [min(numPrevReservation + 1, len(agentPath.name)) for numPrevReservation, agentPath in zip(cppRequest.numReservation, cppRequest.agentPaths)]
    
    i = 0
    for path, orientationPath in zip(self.mGlobalShortestPathNames, self.mGlobalOrientationPathInfo):
        if len(path) != len(orientationPath):
            self.nwPrint("Dimension mismtach agent path and orientation path " + str(self.mListOfAgentIds[i]), True)
        # if self.mListOfAgentIds[i] == 10:
        #     print(orientationPath, self.mListOfAgentIds[i], self.mListOfRobotYaw[i])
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
    self.nwPrint("Received data processing time (ms): " + str(round(1000*(time() - startTime), 2)))

    # Sync scene with fms server
    self.nwSceneSync()

    # Create conflict resolver instance
    self.mConflictResolver = mtConflictResolver(verbose=self.mVerbose, 
                                            decayWeight=self.mParams["decayWeight"],
                                            useMergeConstraints=self.mParams["useMergeConstraints"],
                                            useBidirectionalConstraints=self.mParams["useBidirectionalConstraints"],
                                            useFootPrintConstraints=self.mParams["useFootPrintConstraints"],
                                            useReserveNextAtRotation=self.mParams["useReserveNextAtRotation"],
                                            bufferMergeNode=self.mParams["bufferMergeNode"],
                                            footPrintLookAhead=self.mParams["footPrintLookAhead"],
                                            useBlockBeforeGoal=self.mParams["useBlockBeforeGoal"],
                                            goalReassigner=self.mParams["useGoalReassigner"],
                                            shortestPaths=self.mGlobalShortestPathNames, 
                                            pathHistoryLower=self.mPathHistoryLower,
                                            pathHistoryUpper=self.mPathHistoryUpper, 
                                            agentIds = self.mListOfAgentIds,
                                            footPrintViolatedDict = self.mFootPrintViolatedLib,
                                            agentOrientation=self.mGlobalOrientationPathInfo)
  
    # Call conflict resolver
    self.mReservedPathIndices, self.mDeadlockPairs = self.mConflictResolver.mtBuildAndSolveProblem()

    # Append optimization time of conflict resolver
    if self.mConflictResolver.mSolutionFeasible != "infeasible":
        # self.nwPrint("Reservation problem solved")
        self.mOptimizationTime.append(int(1000*(time()-startTime)))
        if len(self.mOptimizationTime) > 1000:
            self.mOptimizationTime.pop(0)
    else:
        self.nwPrint("Problem infeasible")
        self.mReservedPathIndices = self.mPathHistoryLower
    
    # Print optimization stat
    if self.mVerbose == 2:
        self.nwPrint("Average build and solve time (ms): " +
                str(round(sum(self.mOptimizationTime)/len(self.mOptimizationTime), 2)))
    
    # Rely to request
    reply = pycr_pb2.numReservedNodes() 
    for id, sol in zip(self.mListOfAgentIds, self.mReservedPathIndices):
        reply.numReservation.append(int(sol)-1)
        reply.id.append(id)
    
    # Give alternative goals for deadlock resolution
    for pair, pathList in self.mDeadlockPairs.items():
        deadlockPair = deadlock_pb2.agentPair()
        deadlockPair.agentA = pair[0]
        deadlockPair.agentB = pair[1]
        deadlockPair.subTaskA, deadlockPair.subTaskB = self.reassignGoal(pair, pathList[0], pathList[1])
        reply.deadlockPairs.append(deadlockPair)
    
    self.nwPrint("Reservation request processed.")
    return reply
