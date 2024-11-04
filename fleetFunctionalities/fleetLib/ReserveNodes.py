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
    
    useExtendedSafetyAtEnd = []
    for agent in self.mAgentsInScenario:
        self.mPathHistoryLower[agent.mId] = max(1, self.mReservedPathIndices[agent.mId])    
        useExtendedSafetyAtEnd.append(self.mParams["useExtendedSafetyAtEnd"])

    # Create conflict resolver instance
    self.mConflictResolver = mtConflictResolver(params=self.mParams,
                                                shortestPaths=self.mGlobalShortestPathInfo, 
                                                pathHistoryLower=self.mPathHistoryLower,
                                                pathHistoryUpper=self.mPathHistoryUpper, 
                                                agentIds=self.mListOfAgentIds,
                                                agentTypes=self.mListOfAgentTypes,
                                                footPrintViolatedDict = self.mFootPrintViolatedLib,
                                                footPrintViolatedDictNew  = self.mFootPrintViolatedLibNew,                                                
                                                forceFootPrintNodesSet = self.mForceFootPrintNodesSet,
                                                agentOrientation=self.mGlobalOrientationPathInfo,
                                                useExtendedSafetyAtEnd=useExtendedSafetyAtEnd,
                                                zoneDict=self.mScene.mGraph.mZoneDict)
    
    # Call conflict resolver
    tempReservedPathIndices, self.mDeadlockPairs, self.mZoneSolutionDict = self.mConflictResolver.mtBuildAndSolveProblem()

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

    