# Copyright 2024 Addverb Technologies.
from typing import TYPE_CHECKING
import numpy as np
from mathTools.ConflictResolver import mtConflictResolver
from .common import deadlock_pb2 
from .communication import pycr_pb2
if TYPE_CHECKING:
    from network.PyServices import nwPyServicer
from fleetFunctionalities.fleetLib.Utils import removeFromDict

def getReservation(self: 'nwPyServicer', cppRequest, context):
    
    self.nwPrint("Received Reservation request")

    self.mPathHistoryLower = []
    self.mPathHistoryUpper = []
    self.mListOfAgentIds = []
    self.mGlobalShortestPathNames = []
    self.mGlobalOrientationPathInfo = []
    self.mDeadlockPairs = {}
    self.mReassignedGoalDict = {}
    self.mListOfRobotYaw = []
    self.mAgentStartDict = {}
    
    for id, numPrevReservation, maxReservation, agentPath, replanned, robotYaw in zip(cppRequest.id, cppRequest.numReservation,
                                                                            cppRequest.maxReservation, 
                                                                            cppRequest.agentPaths, cppRequest.replanned,
                                                                            cppRequest.currentYaw):
        
        self.mListOfAgentIds.append(id)
        self.mGlobalShortestPathNames.append(agentPath.name)
        self.mPathHistoryUpper.append(min(maxReservation+1, len(agentPath.name)))
        self.mPathHistoryLower.append(min(numPrevReservation+1, len(agentPath.name)))
        self.mListOfRobotYaw.append(robotYaw)
        
        if agentPath.name[0] in self.mAgentStartDict:
            if len(self.mAgentStartDict[agentPath.name[0]]) > 1:
                self.nwPrint("Multiple agents have same start node. Here are the ids: " + str(self.mAgentStartDict[agentPath.name[0]]))

        self.mAgentStartDict.setdefault(agentPath.name[0], []).append(id)

        if self.mAgentPresentDictCleared:
            self.mAgentPresentDict[agentPath.name[0]] = id
            self.mAgentPresentDict[agentPath.name[-1]] = id

    self.mPathHistoryLower = np.asarray(self.mPathHistoryLower).reshape(-1, 1)
    self.mPathHistoryUpper = np.asarray(self.mPathHistoryUpper).reshape(-1, 1)
    
    for pathIdx, pathNames in enumerate(self.mGlobalShortestPathNames):
        shortestPath = []
        for nodeName in pathNames:
            nodeIdx = self.mScene.mGraph.mNodeExistDict[nodeName]
            shortestPath.append(self.mScene.mGraph.mNodeObjectList[nodeIdx])
            orientationPath = self.mPathFunctionality.mtGetOrientationPath(self.mListOfRobotYaw[pathIdx], shortestPath)
        self.mGlobalOrientationPathInfo.append(orientationPath)

    # Create conflict resolver instance
    self.mConflictResolver = mtConflictResolver(verbose=self.mVerbose, 
                                            decayWeight=self.mParams["decayWeight"],
                                            useMergeConstraints=self.mParams["useMergeConstraints"],
                                            useBidirectionalConstraints=self.mParams["useBidirectionalConstraints"],
                                            useFootPrintConstraints=self.mParams["useFootPrintConstraints"],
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
        self.mOptimizationTime.append(int(1000*self.mConflictResolver.mOptimizationTime))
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