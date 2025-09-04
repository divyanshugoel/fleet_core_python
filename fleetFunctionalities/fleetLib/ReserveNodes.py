# Copyright 2022 Addverb Technologies.
import copy
from typing import TYPE_CHECKING
import numpy as np
from mathTools.ConflictResolver import mtConflictResolver 
if TYPE_CHECKING:
    from fleetFunctionalities.Fleet import ffFleet

def ffReserveNodes(self: 'ffFleet'):
    """Call conflict resolver and update reserved path
    """
    
    # Update flag
    self.mCallConflictResolver = False
    
    # Get reserved path left to traverse
    self.mPathHistoryLower = np.zeros([self.mNumAgentsInScenario, 1])
    self.mPathHistoryUpper = np.ones([self.mNumAgentsInScenario, 1]) * self.mMaxNumPathHistory
    
    useExtendedSafety = []
    agentPicked = []
    for agent in self.mAgentsInScenario:
        self.mPathHistoryLower[agent.mId] = max(1, self.mReservedPathIndices[agent.mId])    
        useExtendedSafety.append(self.mParams["useExtendedSafetyAtEnd"])
        agentPicked.append(agent.mPicked)

    for id, prevGlobalPath in self.mPrevGlobalPaths.items():
        if id in self.mListOfAgentIds:
            currGlobalPath = self.mGlobalShortestPathInfo[self.mListOfAgentIds.index(id)]
            if prevGlobalPath != currGlobalPath:
                self.mPrevGlobalPathChanged[id] = True

    # Create conflict resolver instance
    self.mConflictResolver = mtConflictResolver(params=self.mParams,
                                                shortestPaths=self.mShortestPathsInfo,
                                                globalPaths=self.mGlobalShortestPathInfo,
                                                pathHistoryLower=self.mPathHistoryLower,
                                                pathHistoryUpper=self.mPathHistoryUpper,
                                                agentIds=self.mListOfAgentIds,
                                                agentTypes=self.mListOfAgentTypes,
                                                footPrintViolatedDict=self.mFootPrintViolatedLib,
                                                forcedFootPrintNodesSet=self.mForceFootPrintNodesSet,
                                                forcedZonesSet=self.mForcedZonesSet,
                                                forcedPathsList=self.mForcedPathsList,
                                                agentOrientation=self.mShortestPathsOrientationInfo,
                                                useExtendedSafety=useExtendedSafety,
                                                zoneDict=self.mScene.mGraph.mZoneDict,
                                                agentPickedStatus=agentPicked,
                                                prevGlobalPathChanged=self.mPrevGlobalPathChanged,
                                                conflictingPathDict=self.mConflictingPathsDict,
                                                agentGlobalPathOrientation=self.mGlobalOrientationPathInfo,
                                                graph=self.mScene.mGraph)
    
    # Call conflict resolver
    tempReservedPathIndices, self.mDeadlockPairs, self.mNRDReasons, self.mZoneSolutionDict, self.mConflictingPathsDict, logDataPrint = self.mConflictResolver.mtBuildAndSolveProblem()

    # Append optimization time of conflict resolver
    if self.mConflictResolver.mSolutionFeasible != "infeasible":
        self.mReservedPathIndices = tempReservedPathIndices
        self.mOptimizationTime.append(int(1000*self.mConflictResolver.mOptimizationTime))
    else:
        self.mOptimizationTime.append(0)

    # Print optimization stats
    if self.mVerbose == 3:
        self.ffPrint("Average build and solve time (ms): " +
                str(round(sum(self.mOptimizationTime)/len(self.mOptimizationTime), 2)) + 
            " Standard deviation: " + str(round(np.std(self.mOptimizationTime), 4)) +
            " Status: " + str(self.mConflictResolver.mSolutionFeasible) +
            " NDecision variables: " + str(self.mConflictResolver.mNumDecisionVariables))

        for prt in logDataPrint:
            self.ffPrint(prt)
    
    # Update reserved path
    for agent, robot in zip(self.mAgentsInScenario, self.mRobotsInField):
        
        robot.mShortestPath = \
            copy.deepcopy(agent.mShortestPath[:int(self.mReservedPathIndices[agent.mId])]) 
        # Update the goal if robot is finished traversing the previous goal
        if not robot.mRobotHasLeftNode:
            overrideGoalTheta = None
            if len(robot.mShortestPath) > 1:
                goalNode = robot.mShortestPath[1]  
            else:
                goalNode = robot.mStartNode
                if len(agent.mShortestPath) > 1:
                    nextNode = agent.mShortestPath[1]
                    overrideGoalTheta = np.arctan2(nextNode.mY - goalNode.mY, nextNode.mX - goalNode.mX)
                    
            robot.ruInitializeGoal(goalNode, overrideGoalTheta)

    